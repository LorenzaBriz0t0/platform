"""Translate platform geometry and flight cases into AVL input files."""

import os
import shutil
from pathlib import Path
from typing import Literal

from pydantic import BaseModel, Field, FiniteFloat, PositiveInt

from aircraft_platform.domain.entities import (
    Aircraft,
    Coordinates,
    FuselageProfileType,
    MassProperties,
    NonnegativeFiniteFloat,
    PositiveFiniteFloat,
)
from aircraft_platform.geometry.factories import LiftingSurface, SurfaceName, surface_dimensions
from aircraft_platform.geometry.validate_geometry_repository import load_aircraft


class RotationRates(BaseModel):
    roll: FiniteFloat
    pitch: FiniteFloat
    yaw: FiniteFloat


class TrimConstraint(BaseModel):
    variable: Literal["alpha", "beta", "elevator", "rudder"]
    target_coefficient: Literal["CL", "Cl", "Cm", "Cn"]
    target_value: FiniteFloat


class FlightCase(BaseModel):
    aircraft_id: str
    case_id: str
    geometry_file: Path
    mass_file: Path
    bank_deg: Literal[0]
    speed_m_s: PositiveFiniteFloat
    mach: NonnegativeFiniteFloat
    air_density_kg_m3: PositiveFiniteFloat
    gravity_m_s2: PositiveFiniteFloat
    profile_drag_coefficient: NonnegativeFiniteFloat
    angular_rates_rad_s: RotationRates
    trim_constraints: list[TrimConstraint]

    @property
    def targets(self) -> dict[str, float]:
        return {constraint.target_coefficient: constraint.target_value for constraint in self.trim_constraints}


class _MassFile(BaseModel):
    aircraft_id: str
    mass_kg: PositiveFiniteFloat
    center_of_gravity_xyz_m: Coordinates
    avl_moments_and_products_of_inertia_kg_m2: dict[str, FiniteFloat]


class ReferenceDimensions(BaseModel):
    area_m2: PositiveFiniteFloat
    chord_m: PositiveFiniteFloat
    span_m: PositiveFiniteFloat


class _SurfaceMesh(BaseModel):
    chord_panels: PositiveInt = 6
    chord_spacing: FiniteFloat = 1.0
    span_panels: PositiveInt | None = None
    span_spacing: FiniteFloat = 1.0
    section_spacing: list[tuple[PositiveInt, FiniteFloat]] = Field(default_factory=list)


class _AvlSettings(BaseModel):
    length_unit_m: PositiveFiniteFloat = 1.0
    body_panels: PositiveInt = 12
    surface_mesh: dict[SurfaceName, _SurfaceMesh] = Field(default_factory=dict)


class _GeometrySettings(BaseModel):
    aircraft_id: str
    name: str
    published_avl_reference: ReferenceDimensions | None = None
    avl: _AvlSettings = Field(default_factory=_AvlSettings)


class EvaluationInput(BaseModel):
    aircraft: Aircraft
    flight: FlightCase
    geometry_path: Path
    settings: _GeometrySettings
    reference: ReferenceDimensions


def load_case(path: Path) -> EvaluationInput:
    flight = FlightCase.model_validate_json(path.read_text())
    geometry_path = path.parent / flight.geometry_file
    settings = _GeometrySettings.model_validate_json(geometry_path.read_text())
    mass_file = _MassFile.model_validate_json((path.parent / flight.mass_file).read_text())
    if flight.aircraft_id != settings.aircraft_id or flight.aircraft_id != mass_file.aircraft_id:
        raise ValueError("aircraft_id must match in the flight case, geometry, and mass files")

    expected = {"alpha": "CL", "beta": "Cl", "elevator": "Cm", "rudder": "Cn"}
    constraints = {constraint.variable: constraint.target_coefficient for constraint in flight.trim_constraints}
    if constraints != expected or len(flight.trim_constraints) != len(expected):
        raise ValueError("the zero-bank case requires one trim target each for CL, Cl, Cm, and Cn")
    if flight.targets["CL"] <= 0:
        raise ValueError("trim target CL must be positive")

    aircraft = load_aircraft(geometry_path)
    if not {"elevator", "rudder"} <= {control.kind for control in aircraft.control_surfaces}:
        raise ValueError("the zero-bank trim case requires an elevator and rudder")
    inertia = mass_file.avl_moments_and_products_of_inertia_kg_m2
    aircraft.mass_properties = MassProperties.model_validate({
        "mass_kg": mass_file.mass_kg,
        "center_of_gravity": mass_file.center_of_gravity_xyz_m,
        **{f"{name.lower()}_kg_m2": value for name, value in inertia.items()},
    })
    geometry = surface_dimensions(aircraft.wing)
    reference = settings.published_avl_reference or ReferenceDimensions(
        area_m2=geometry.area_m2,
        chord_m=geometry.mean_aerodynamic_chord_m,
        span_m=geometry.projected_extent_m,
    )
    return EvaluationInput(
        aircraft=aircraft, flight=flight, geometry_path=geometry_path, settings=settings, reference=reference
    )


def _asset(filename: str, source: Path, directory: Path) -> str:
    path = source / filename
    samples = os.environ.get("AVL_SAMPLE_DIR")
    if not path.is_file() and samples:
        path = Path(samples) / filename
    if not path.is_file():
        raise ValueError(f"profile file {filename!r} was not found beside the geometry or in the AVL sample bundle")

    # Use a separate directory so profile names cannot overwrite AVL inputs.
    target = directory / "profiles" / Path(filename).name
    target.parent.mkdir(exist_ok=True)
    if target.exists() and target.read_bytes() != path.read_bytes():
        raise ValueError(f"more than one profile has the filename {target.name!r}")
    if not target.exists():
        shutil.copyfile(path, target)
    return f'"profiles/{target.name}"'


def _numbers(*values: float) -> str:
    return " ".join(f"{value:.12g}" for value in values)


def _surface_text(
    name: SurfaceName, surface: LiftingSurface, inputs: EvaluationInput, directory: Path
) -> list[str]:
    settings, controls = inputs.settings.avl, inputs.aircraft.control_surfaces
    mesh = settings.surface_mesh.get(name, _SurfaceMesh())
    sections = surface.airfoil_distribution
    if mesh.section_spacing and len(mesh.section_spacing) not in (len(sections) - 1, len(sections)):
        raise ValueError(f"{name} section_spacing must have one entry per section interval")
    mesh_line = _numbers(mesh.chord_panels, mesh.chord_spacing)
    if mesh.span_panels is not None or not mesh.section_spacing:
        mesh_line += " " + _numbers(mesh.span_panels or 12, mesh.span_spacing)
    lines = ["SURFACE", name, mesh_line]

    vertical = name == "vertical_tail"
    axis = 2 if vertical else 1
    if not vertical:
        lines.extend(["YDUPLICATE", "0"])
    root_angle = sections[0].incidence_deg
    lines.extend(["ANGLE", _numbers(root_angle)])
    root = sections[0].leading_edge_xyz_coordinates[axis]
    extent = sections[-1].leading_edge_xyz_coordinates[axis] - root

    for index, section in enumerate(sections):
        xyz = [coordinate / settings.length_unit_m for coordinate in section.leading_edge_xyz_coordinates]
        values = [*xyz, section.chord_m / settings.length_unit_m, section.incidence_deg - root_angle]
        if index < len(mesh.section_spacing):
            values.extend(mesh.section_spacing[index])
        lines.extend(["SECTION", _numbers(*values)])
        if section.airfoil_file_path is not None:
            profile = _asset(section.airfoil_file_path, inputs.geometry_path.parent, directory)
            lines.extend(["AFILE", profile])

        station = (section.leading_edge_xyz_coordinates[axis] - root) / extent
        for control in controls:
            if control.surface == name and control.span_start_fraction <= station <= control.span_end_fraction:
                hinge = "0 0 1" if vertical else "0 1 0"
                mirror = -1 if control.kind == "aileron" else 1
                lines.extend(["CONTROL", f"{control.kind} 1 {control.hinge_chord_fraction:g} {hinge} {mirror}"])
    return lines


def _geometry_text(inputs: EvaluationInput, mass: MassProperties, directory: Path) -> str:
    aircraft, settings, flight = inputs.aircraft, inputs.settings, inputs.flight
    reference, unit = inputs.reference, settings.avl.length_unit_m
    lines = [
        settings.name, _numbers(flight.mach), "0 0 0",
        _numbers(reference.area_m2 / unit**2, reference.chord_m / unit, reference.span_m / unit),
        _numbers(*(coordinate / unit for coordinate in mass.center_of_gravity)),
        _numbers(flight.profile_drag_coefficient),
    ]
    if isinstance(aircraft.fuselage, FuselageProfileType):
        body = aircraft.fuselage
        profile = _asset(body.profile_file, inputs.geometry_path.parent, directory)
        position = _numbers(*(coordinate / unit for coordinate in body.translation_xyz_m))
        lines.extend(["BODY", body.name, f"{settings.avl.body_panels} 1", "TRANSLATE", position, "BFILE", profile])
    elif aircraft.fuselage is not None:
        raise ValueError("AVL evaluation requires a body profile file for the fuselage")

    lines.extend(_surface_text("wing", aircraft.wing, inputs, directory))
    if aircraft.horizontal_tail is not None:
        lines.extend(_surface_text("horizontal_tail", aircraft.horizontal_tail, inputs, directory))
    if aircraft.vertical_tail is not None:
        lines.extend(_surface_text("vertical_tail", aircraft.vertical_tail, inputs, directory))
    return "\n".join(lines) + "\n"


def _mass_text(inputs: EvaluationInput, mass: MassProperties) -> str:
    flight, unit = inputs.flight, inputs.settings.avl.length_unit_m
    x, y, z = (coordinate / unit for coordinate in mass.center_of_gravity)
    inertia = (
        mass.ixx_kg_m2, mass.iyy_kg_m2, mass.izz_kg_m2,
        mass.ixy_kg_m2, mass.ixz_kg_m2, mass.iyz_kg_m2,
    )
    return "\n".join([
        f"Lunit = {unit:.12g} m", "Munit = 1 kg", "Tunit = 1 s",
        f"g = {flight.gravity_m_s2:.12g}", f"rho = {flight.air_density_kg_m3:.12g}",
        _numbers(mass.mass_kg, x, y, z, *(value / unit**2 for value in inertia)),
        "",
    ])


def write_avl_run(inputs: EvaluationInput, directory: Path, lift_target: float, pitch_deg: float = 0.0) -> None:
    flight, reference = inputs.flight, inputs.reference
    rates = flight.angular_rates_rad_s
    denominator = 2 * flight.speed_m_s
    normalized = {
        "pb/2V": rates.roll * reference.span_m / denominator,
        "qc/2V": rates.pitch * reference.chord_m / denominator,
        "rb/2V": rates.yaw * reference.span_m / denominator,
    }
    labels = {"CL": "CL", "Cl": "Cl roll mom", "Cm": "Cm pitchmom", "Cn": "Cn yaw  mom"}
    lines = [" ---------------------------------------------", " Run case  1:   " + flight.case_id, ""]
    for constraint in flight.trim_constraints:
        label = labels[constraint.target_coefficient]
        target = lift_target if constraint.target_coefficient == "CL" else constraint.target_value
        lines.append(f" {constraint.variable:<13} ->  {label:<12} = {target:.12g}")
    lines.extend(f" {name:<13} ->  {name:<12} = {value:.12g}" for name, value in normalized.items())
    lines.append("")
    parameters = {
        "alpha": 0.0, "beta": 0.0, **normalized, "CL": lift_target,
        "CDo": flight.profile_drag_coefficient, "bank": flight.bank_deg, "elevation": pitch_deg,
        "Mach": flight.mach, "velocity": flight.speed_m_s, "density": flight.air_density_kg_m3,
        "grav.acc.": flight.gravity_m_s2,
    }
    lines.extend(f" {name:<9} = {value:.12g}" for name, value in parameters.items())
    (directory / "aircraft.run").write_text("\n".join(lines) + "\n\n")


def write_avl_inputs(inputs: EvaluationInput, directory: Path) -> None:
    mass = inputs.aircraft.mass_properties
    if mass is None:
        raise ValueError("AVL evaluation requires mass properties")
    directory.mkdir(parents=True)
    (directory / "aircraft.avl").write_text(_geometry_text(inputs, mass, directory))
    (directory / "aircraft.mass").write_text(_mass_text(inputs, mass))
    write_avl_run(inputs, directory, inputs.flight.targets["CL"])
