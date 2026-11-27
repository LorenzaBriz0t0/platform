"""Render platform geometry and flight conditions as AVL inputs."""

from collections.abc import Callable
from pathlib import Path

from pydantic import BaseModel, Field, FiniteFloat, PositiveInt

from aircraft_platform.domain.entities import Aircraft, FuselageProfileType, MassProperties, PositiveFiniteFloat
from aircraft_platform.geometry.factories import LiftingSurface, SurfaceName
from aircraft_platform.repositories.flight_cases import FlightCase, RotationRates, TrimConstraint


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


def _numbers(*values: float) -> str:
    return " ".join(f"{value:.12g}" for value in values)


def _surface_text(
    name: SurfaceName, surface: LiftingSurface, inputs: EvaluationInput, resolve_profile: Callable[[str], str],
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
        # AVL SECTION uses an x-direction chord and a separate incidence for flow tangency.
        values = [*xyz, section.chord_m / settings.length_unit_m, section.incidence_deg - root_angle]
        if index < len(mesh.section_spacing):
            values.extend(mesh.section_spacing[index])
        lines.extend(["SECTION", _numbers(*values)])
        if section.airfoil_file_path is not None:
            profile = resolve_profile(section.airfoil_file_path)
            lines.extend(["AFILE", profile])

        span_fraction = (section.leading_edge_xyz_coordinates[axis] - root) / extent
        for control in controls:
            if control.surface == name and control.span_start_fraction <= span_fraction <= control.span_end_fraction:
                hinge = "0 0 1" if vertical else "0 1 0"
                mirror = -1 if control.kind == "aileron" else 1
                lines.extend(["CONTROL", f"{control.kind} 1 {control.hinge_chord_fraction:g} {hinge} {mirror}"])
    return lines


def render_geometry(inputs: EvaluationInput, mass: MassProperties, resolve_profile: Callable[[str], str]) -> str:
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
        profile = resolve_profile(body.profile_file)
        position = _numbers(*(coordinate / unit for coordinate in body.translation_xyz_m))
        lines.extend(["BODY", body.name, f"{settings.avl.body_panels} 1", "TRANSLATE", position, "BFILE", profile])
    elif aircraft.fuselage is not None:
        raise ValueError("AVL evaluation requires a body profile file for the fuselage")

    lines.extend(_surface_text("wing", aircraft.wing, inputs, resolve_profile))
    if aircraft.horizontal_tail is not None:
        lines.extend(_surface_text("horizontal_tail", aircraft.horizontal_tail, inputs, resolve_profile))
    if aircraft.vertical_tail is not None:
        lines.extend(_surface_text("vertical_tail", aircraft.vertical_tail, inputs, resolve_profile))
    return "\n".join(lines) + "\n"


def render_mass(inputs: EvaluationInput, mass: MassProperties) -> str:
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


def render_run(inputs: EvaluationInput, lift_target: float, pitch_deg: float = 0.0) -> str:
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
    return "\n".join(lines) + "\n\n"


def load_case(path: Path) -> EvaluationInput:
    from aircraft_platform.repositories.avl import AvlCaseRepository

    return AvlCaseRepository().load(path)


def write_avl_run(inputs: EvaluationInput, directory: Path, lift_target: float, pitch_deg: float = 0.0) -> None:
    from aircraft_platform.repositories.avl import AvlRunRepository

    AvlRunRepository(directory).write_run(inputs, lift_target, pitch_deg)


def write_avl_inputs(inputs: EvaluationInput, directory: Path) -> None:
    from aircraft_platform.repositories.avl import AvlRunRepository

    AvlRunRepository(directory).write_inputs(inputs)
