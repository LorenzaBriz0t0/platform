"""Assemble AVL cases and manage their on-disk solver files."""

import os
import shutil
from functools import partial
from pathlib import Path

from aircraft_platform.domain.entities import WingSectionType, WingType
from aircraft_platform.geometry.factories import surface_dimensions
from aircraft_platform.repositories.flight_cases import FlightCaseRepository
from aircraft_platform.repositories.geometry import GeometryRepository
from aircraft_platform.repositories.mass import MassRepository
from aircraft_platform.solvers.avl.export import (
    EvaluationInput, ReferenceDimensions, _GeometrySettings, render_geometry, render_mass, render_run,
)
from aircraft_platform.solvers.avl.reports import (
    ApparentMassProperties, AvlError, CandidateEvaluation, StabilityDerivatives, TotalForces,
    parse_apparent_mass, parse_total_forces, read_eigenvalues, report_value,
)


_TRIM_FIELDS = {"CL": "cl", "Cl": "roll", "Cm": "pitch", "Cn": "yaw"}
_NATIVE_FILES = ("bd.avl", "bd.mass", "bd.run", "fuseBD.dat", "ag35.dat", "ag36.dat", "ag37.dat")


def bundled_samples() -> Path:
    path = os.environ.get("AVL_SAMPLE_DIR")
    if not path:
        raise AvlError("AVL_SAMPLE_DIR is unset; run this command inside the Compose AVL service")
    return Path(path)


class AvlCaseRepository:
    def load(self, path: Path) -> EvaluationInput:
        flight = FlightCaseRepository().load(path)
        geometry_path = path.parent / flight.geometry_file
        geometries = GeometryRepository()
        geometry_text = geometries.read(geometry_path)
        settings = _GeometrySettings.model_validate_json(geometry_text)
        mass_file = MassRepository().load(path.parent / flight.mass_file)
        if flight.aircraft_id != settings.aircraft_id or flight.aircraft_id != mass_file.aircraft_id:
            raise ValueError("aircraft_id must match in the flight case, geometry, and mass files")

        expected = {"alpha": "CL", "beta": "Cl", "elevator": "Cm", "rudder": "Cn"}
        constraints = {constraint.variable: constraint.target_coefficient for constraint in flight.trim_constraints}
        if constraints != expected or len(flight.trim_constraints) != len(expected):
            raise ValueError(
                "this trim implementation requires exactly these variable-to-target pairs: "
                "alpha -> CL, beta -> Cl, elevator -> Cm, rudder -> Cn"
            )
        if flight.targets["CL"] <= 0:
            raise ValueError("trim target CL must be positive")

        aircraft = geometries.reconstruct(geometry_text)
        if not {"elevator", "rudder"} <= {control.kind for control in aircraft.control_surfaces}:
            raise ValueError("this trim implementation requires elevator and rudder controls")
        aircraft.mass_properties = mass_file.to_mass_properties()
        geometry = surface_dimensions(aircraft.wing)
        reference = settings.published_avl_reference or ReferenceDimensions(
            area_m2=geometry.area_m2,
            chord_m=geometry.mean_aerodynamic_chord_m,
            span_m=geometry.projected_extent_m,
        )
        return EvaluationInput(
            aircraft=aircraft, flight=flight, geometry_path=geometry_path, settings=settings, reference=reference
        )


class AvlRunRepository:
    def __init__(self, directory: Path):
        self.directory = directory

    def stage_native_case(self) -> None:
        samples = bundled_samples()
        self.directory.mkdir(parents=True)
        for filename in _NATIVE_FILES:
            shutil.copyfile(samples / filename, self.directory / filename)

    def write_inputs(self, inputs: EvaluationInput) -> None:
        mass = inputs.aircraft.mass_properties
        if mass is None:
            raise ValueError("AVL evaluation requires mass properties")
        self.directory.mkdir(parents=True)
        profile = partial(self._stage_profile, source=inputs.geometry_path.parent)
        (self.directory / "aircraft.avl").write_text(render_geometry(inputs, mass, profile))
        (self.directory / "aircraft.mass").write_text(render_mass(inputs, mass))
        self.write_run(inputs, inputs.flight.targets["CL"])

    def write_run(self, inputs: EvaluationInput, lift_target: float, pitch_deg: float = 0.0) -> None:
        (self.directory / "aircraft.run").write_text(render_run(inputs, lift_target, pitch_deg))

    def load_wing_geometry(self) -> WingType:
        """Recover wing geometry from platform exports saved before geometry snapshots."""
        unit = report_value(self._read_text("aircraft.mass"), "Lunit")
        lines = [line.strip() for line in self._read_text("aircraft.avl").splitlines()]
        surface = None
        root_angle = 0.0
        sections = []
        for index, line in enumerate(lines):
            if line == "SURFACE":
                surface = lines[index + 1]
            if surface != "wing":
                continue
            if line == "ANGLE":
                root_angle = float(lines[index + 1])
            if line == "SECTION":
                x, y, z, chord, angle, *_ = map(float, lines[index + 1].split())
                sections.append(WingSectionType.from_projected_chord(
                    (x * unit, y * unit, z * unit), chord * unit, angle + root_angle,
                ))
        return WingType.from_sections(sections)

    def load_forces(self, filename: str = "forces.ft") -> TotalForces:
        return parse_total_forces(self._read_text(filename))

    def load_apparent_mass(self) -> ApparentMassProperties:
        return parse_apparent_mass(self._read_text("avl.stdout"))

    def load_platform_case(self) -> tuple[str, str, str, str] | None:
        """Read the force, stability, run, and mass texts of an exported case."""
        if not (self.directory / "aircraft.mass").is_file():
            return None
        return (
            self._read_text("forces.ft"), self._read_text("stability.st"),
            self._read_text("aircraft.run"), self._read_text("aircraft.mass"),
        )

    def load_evaluation(
        self, targets: dict[str, float], case_index: int = 1, *, compute_modes: bool = True
    ) -> CandidateEvaluation:
        try:
            st = self._read_text("stability.st")
            forces = self.load_forces()
            residuals = {
                name: getattr(forces, _TRIM_FIELDS[name]) - target for name, target in targets.items()
            }
            if any(abs(residual) > 1e-4 for residual in residuals.values()):
                raise AvlError(f"AVL trim failed (coefficient residuals: {residuals})")

            return CandidateEvaluation(
                forces=forces,
                derivatives=StabilityDerivatives(
                    cm_alpha=report_value(st, "Cma"),
                    cl_beta=report_value(st, "Clb"),
                    cn_beta=report_value(st, "Cnb"),
                ),
                eigenvalues=read_eigenvalues(self._read_text("modes.eig"), case_index) if compute_modes else [],
                trim_residuals=residuals,
            )
        except (OSError, ValueError) as error:
            raise AvlError(f"could not read AVL results in {self.directory}: {error}") from error

    def _read_text(self, filename: str) -> str:
        return (self.directory / filename).read_text()

    def _stage_profile(self, filename: str, source: Path) -> str:
        path = source / filename
        samples = os.environ.get("AVL_SAMPLE_DIR")
        if not path.is_file() and samples:
            path = Path(samples) / filename
        if not path.is_file():
            raise ValueError(f"profile file {filename!r} was not found beside the geometry or in the AVL sample bundle")

        # Keep profile names from colliding with top-level AVL input files.
        target = self.directory / "profiles" / Path(filename).name
        target.parent.mkdir(exist_ok=True)
        if target.exists() and target.read_bytes() != path.read_bytes():
            raise ValueError(f"more than one profile has the filename {target.name!r}")
        if not target.exists():
            shutil.copyfile(path, target)
        return f'"profiles/{target.name}"'
