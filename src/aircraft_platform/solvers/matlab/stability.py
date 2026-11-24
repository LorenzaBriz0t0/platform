"""Check exported AVL cases with the host Aerospace Toolbox."""

import json
import os
import sys
from importlib import import_module
from math import isclose
from pathlib import Path

from pydantic import BaseModel, Field, FiniteFloat, computed_field

from aircraft_platform.domain.entities import Coordinates, PositiveFiniteFloat
from aircraft_platform.pipeline.study import StudyResult
from aircraft_platform.solvers.avl.reports import (
    CandidateEvaluation,
    Eigenvalue,
    StabilityDerivatives,
    report_value,
)


class MatlabError(RuntimeError):
    pass


class ToolboxStability(BaseModel):
    matlab_release: str
    trim_airspeed_m_s: PositiveFiniteFloat
    glide_angle_deg: FiniteFloat
    force_residual_n: Coordinates
    moment_residual_nm: Coordinates
    trim_passed: bool
    derivatives: StabilityDerivatives
    a_matrix: list[list[FiniteFloat]]
    state_order: list[str] = Field(min_length=8, max_length=8)
    eigenvalues: list[Eigenvalue] = Field(min_length=8, max_length=8)

    @computed_field
    @property
    def static_stability_passed(self) -> bool:
        derivatives = self.derivatives
        return derivatives.cm_alpha < 0 and derivatives.cl_beta < 0 and derivatives.cn_beta > 0

    @computed_field
    @property
    def largest_real_eigenvalue(self) -> float:
        return max(eigenvalue.real for eigenvalue in self.eigenvalues)

    @computed_field
    @property
    def dynamic_stability_passed(self) -> bool:
        return self.trim_passed and self.largest_real_eigenvalue < 0


class StabilityCheck(BaseModel):
    candidate: str
    directory: Path
    avl_airspeed_m_s: PositiveFiniteFloat
    avl_largest_real_eigenvalue: FiniteFloat
    toolbox: ToolboxStability


def read_toolbox_input(directory: Path) -> dict:
    """Recover a symmetric glide's operating point from the generated AVL case."""
    if not (directory / "aircraft.mass").is_file():
        raise MatlabError(f"{directory}: run 'evaluate' or 'optimize' to generate the platform AVL inputs")

    ft = (directory / "forces.ft").read_text()
    st = (directory / "stability.st").read_text()
    run = (directory / "aircraft.run").read_text()
    mass = (directory / "aircraft.mass").read_text().strip()
    if "X fwd, Z down" not in ft:
        raise MatlabError("the MATLAB stability check requires AVL's standard force and moment axes")
    if any(abs(report_value(ft, field)) > 1e-4 for field in ("Beta", "pb/2V", "qc/2V", "rb/2V", "CYtot")):
        raise MatlabError("the MATLAB stability check requires straight symmetric flight")

    unit = report_value(mass, "Lunit")
    mass_unit = report_value(mass, "Munit")
    total_mass, x, y, z, *inertia = map(float, mass.splitlines()[-1].split())
    if len(inertia) != 6:
        raise MatlabError("expected one aggregate mass and inertia row from the platform exporter")
    if not all(
        isclose(coordinate, report_value(ft, field), rel_tol=1e-4, abs_tol=1e-8)
        for coordinate, field in zip((x, y, z), ("Xref", "Yref", "Zref"))
    ):
        raise MatlabError("AVL aerodynamic moments must be reported about the center of gravity")

    coefficients = ("CD", "CY", "CL", "Cl", "Cm", "Cn")
    totals = ("CDtot", "CYtot", "CLtot", "Cl'tot", "Cmtot", "Cn'tot")
    return {
        "area_m2": report_value(ft, "Sref") * unit**2,
        "chord_m": report_value(ft, "Cref") * unit,
        "span_m": report_value(ft, "Bref") * unit,
        "mass_kg": total_mass * mass_unit,
        "center_of_gravity_m": [coordinate * unit for coordinate in (x, y, z)],
        "inertia_diagonal_kg_m2": [value * mass_unit * unit**2 for value in inertia[:3]],
        "products_of_inertia_kg_m2": [value * mass_unit * unit**2 for value in inertia[3:]],
        "density_kg_m3": report_value(run, "density"),
        "gravity_m_s2": report_value(run, "grav.acc."),
        "avl_airspeed_m_s": report_value(run, "velocity"),
        "alpha_deg": report_value(ft, "Alpha"),
        "coefficients": [report_value(ft, field) for field in totals],
        "angle_derivatives": [[report_value(st, coefficient + axis) for axis in "ab"] for coefficient in coefficients],
        "rate_derivatives": [[report_value(st, coefficient + axis) for axis in "pqr"] for coefficient in coefficients],
    }


def _engine_module(matlab_root: Path | None):
    root = matlab_root or os.environ.get("MATLAB_ROOT")
    if root is None:
        installations = sorted(Path("/Applications").glob("MATLAB_R*.app"), reverse=True)
        root = next(iter(installations), None)
    if root is not None:
        bundle = Path(root) / "extern" / "engines" / "python" / "dist"
        if bundle.is_dir() and str(bundle) not in sys.path:
            sys.path.insert(0, str(bundle))
    try:
        return import_module("matlab.engine")
    except ImportError as error:
        raise MatlabError("MATLAB Engine is unavailable; run this command on the host with --matlab-root") from error


def _candidates(directory: Path) -> list[tuple[str, Path]]:
    comparison = directory / "comparison.json"
    if not comparison.is_file():
        return [("candidate", directory)]
    study = StudyResult.model_validate_json(comparison.read_text())
    candidates = [("stock", directory / study.baseline.directory.name)]
    if study.best is not None and study.best.directory != study.baseline.directory:
        candidates.append(("best", directory / study.best.directory.name))
    return candidates


def check_candidates(directory: Path, matlab_root: Path | None = None) -> list[StabilityCheck]:
    candidates = []
    for name, path in _candidates(directory):
        data = read_toolbox_input(path)
        avl = CandidateEvaluation.model_validate_json((path / "evaluation.json").read_text())
        candidates.append((name, path, data, avl))

    engine = _engine_module(matlab_root)
    try:
        session = engine.start_matlab("-nodesktop -nosplash")
        try:
            session.addpath(str(Path(__file__).resolve().parent), nargout=0)
            checks = [
                StabilityCheck(
                    candidate=name,
                    directory=path,
                    avl_airspeed_m_s=data["avl_airspeed_m_s"],
                    avl_largest_real_eigenvalue=avl.largest_real_eigenvalue,
                    toolbox=ToolboxStability.model_validate_json(session.check_stability(json.dumps(data))),
                )
                for name, path, data, avl in candidates
            ]
        finally:
            session.quit()
    except (engine.EngineError, engine.MatlabExecutionError) as error:
        raise MatlabError(f"MATLAB stability check failed: {error}") from error

    report = [check.model_dump(mode="json") for check in checks]
    (directory / "matlab-stability.json").write_text(json.dumps(report, indent=2) + "\n")
    return checks
