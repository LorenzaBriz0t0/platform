"""Construct and measure aircraft geometry in the aircraft frame."""

from itertools import pairwise
from math import isfinite
from typing import Any, Literal, get_args

from pydantic import BaseModel, NonNegativeInt, validate_call

from aircraft_platform.domain.entities import (
    Aircraft,
    ControlSurfaceType,
    HorizontalTailType,
    VerticalTailType,
    WingSectionType,
    WingType,
)


SurfaceName = Literal["wing", "horizontal_tail", "vertical_tail"]
LiftingSurface = WingType | HorizontalTailType | VerticalTailType
JsonObject = dict[str, Any]


class SurfaceDimensions(BaseModel):
    projected_extent_m: float  # full span for horizontal surfaces, height for the vertical tail
    area_m2: float
    mean_aerodynamic_chord_m: float # 2/(S)*{c(y)ˆ2 dy
    aspect_ratio: float # bˆ2/S

make_section = WingSectionType.from_projected_chord


def make_surface(name: SurfaceName, sections: list[WingSectionType]) -> LiftingSurface:
    """Select a constructor when the surface type comes from input data."""
    constructors = {
        "wing": WingType.from_sections,
        "horizontal_tail": HorizontalTailType.from_sections,
        "vertical_tail": VerticalTailType.from_sections,
    }
    return constructors[name](sections)


def make_aircraft(document: object, *, wing_only: bool = False) -> Aircraft:
    """Build validated domain geometry from a decoded document."""
    records, body = _geometry_records(document)
    sources: dict[SurfaceName, JsonObject] = {"wing": _find_wing(records)}
    for source in [] if wing_only else records:
        name = source.get("name")
        if name == "wing":
            continue
        if name not in get_args(SurfaceName):
            raise ValueError(f"unknown surface name {name!r}")
        if name in sources:
            raise ValueError(f"geometry contains more than one surface named {name!r}")
        sources[name] = source

    surfaces: dict[SurfaceName, LiftingSurface] = {}
    controls: list[ControlSurfaceType] = []
    for name, source in sources.items():
        sections = _make_sections(name, source.get("mirror_about_centerline"), source.get("sections"))
        surfaces[name] = make_surface(name, sections)
        controls.extend(_make_controls(name, source.get("controls", []), sections))
    return Aircraft.model_validate({
        **surfaces, "fuselage": body, "control_surfaces": controls,
    })


def _geometry_records(document: object) -> tuple[list[JsonObject], JsonObject | None]:
    if not isinstance(document, dict):
        raise ValueError("geometry must be a JSON object")
    surfaces = _records(document.get("surfaces"), "surfaces")
    bodies = _records(document.get("bodies", []), "bodies")
    if len(bodies) > 1:
        raise ValueError("geometry may contain at most one body")
    return surfaces, bodies[0] if bodies else None


def _records(value: object, field: str) -> list[JsonObject]:
    if not isinstance(value, list) or any(not isinstance(item, dict) for item in value):
        raise ValueError(f"{field} must be a list of JSON objects")
    return value


def _find_wing(surfaces: list[JsonObject]) -> JsonObject:
    wings = [surface for surface in surfaces if surface.get("name") == "wing"]
    if len(wings) != 1:
        raise ValueError("geometry must contain exactly one surface named 'wing'")
    return wings[0]


@validate_call
def _make_sections(
    name: SurfaceName, mirror_about_centerline: bool, sections: list[JsonObject],
) -> list[WingSectionType]:
    vertical = name == "vertical_tail"
    if mirror_about_centerline == vertical:
        raise ValueError(f"{name}: invalid mirror_about_centerline for this surface")
    return [
        make_section(
            leading_edge_xyz_m=section.get("leading_edge_xyz_m"),
            chord_m=section.get("chord_m"),
            incidence_deg=section.get("incidence_deg"),
            airfoil_file_path=section.get("airfoil_file"),
            vertical=vertical,
        )
        for section in sections
    ]


@validate_call
def _make_controls(
    name: SurfaceName, controls: list[JsonObject], sections: list[WingSectionType],
) -> list[ControlSurfaceType]:
    axis = 2 if name == "vertical_tail" else 1
    section_positions = [section.leading_edge_xyz_coordinates[axis] for section in sections]
    root = section_positions[0]
    extent = section_positions[-1] - root
    result = []
    for control in controls:
        kind = control.get("name")
        first, last = _control_sections(
            control.get("first_section"), control.get("last_section"), len(sections), f"{name}.{kind}",
        )
        result.append(ControlSurfaceType.model_validate({
            "kind": kind,
            "surface": name,
            "span_start_fraction": (section_positions[first] - root) / extent,
            "span_end_fraction": (section_positions[last] - root) / extent,
            "hinge_chord_fraction": control.get("hinge_chord_fraction"),
        }))
    return result


@validate_call
def _control_sections(
    first_section: NonNegativeInt, last_section: NonNegativeInt, section_count: int, control: str,
) -> tuple[int, int]:
    if not first_section < last_section < section_count:
        raise ValueError(f"{control}: control section indices must increase within the surface")
    return first_section, last_section


def surface_dimensions(surface: LiftingSurface) -> SurfaceDimensions:
    """Integrate projected area and chord squared between consecutive sections."""
    vertical = isinstance(surface, VerticalTailType)
    axis = 2 if vertical else 1
    sides = 1 if vertical else 2
    extent = area = chord_squared_integral = 0.0
    for inner, outer in pairwise(surface.airfoil_distribution):
        width = outer.leading_edge_xyz_coordinates[axis] - inner.leading_edge_xyz_coordinates[axis]
        inner_chord, outer_chord = inner.chord_m, outer.chord_m
        extent += width
        area += width * (inner_chord + outer_chord) / 2
        chord_squared_integral += width * (inner_chord**2 + inner_chord * outer_chord + outer_chord**2) / 3

    return SurfaceDimensions(
        projected_extent_m=sides * extent,
        area_m2=sides * area,
        mean_aerodynamic_chord_m=chord_squared_integral / area,
        aspect_ratio=(sides * extent) ** 2 / (sides * area),
    )


def aircraft_dimensions(aircraft: Aircraft) -> dict[SurfaceName, SurfaceDimensions]:
    dimensions: dict[SurfaceName, SurfaceDimensions] = {"wing": surface_dimensions(aircraft.wing)}
    if aircraft.horizontal_tail is not None:
        dimensions["horizontal_tail"] = surface_dimensions(aircraft.horizontal_tail)
    if aircraft.vertical_tail is not None:
        dimensions["vertical_tail"] = surface_dimensions(aircraft.vertical_tail)
    return dimensions


def resize_wing(wing: WingType, span_factor: float, taper_factor: float = 1.0) -> WingType:
    """Generate a wing variant at the original projected area."""
    if any(not isfinite(factor) or factor <= 0 for factor in (span_factor, taper_factor)):
        raise ValueError("span and taper factors must be finite and positive")

    source = wing.airfoil_distribution
    semispan = source[-1].leading_edge_xyz_coordinates[1]
    original_area = surface_dimensions(wing).area_m2
    scaled_chords = [
        section.chord_m * (1 + (taper_factor - 1) * section.leading_edge_xyz_coordinates[1] / semispan)
        for section in source
    ]
    scaled_area = span_factor * sum(
        (outer.leading_edge_xyz_coordinates[1] - inner.leading_edge_xyz_coordinates[1])
        * (inner_chord + outer_chord)
        for (inner, outer), (inner_chord, outer_chord) in zip(pairwise(source), pairwise(scaled_chords))
    )
    chord_factor = original_area / scaled_area

    sections = []
    for section, chord_m in zip(source, scaled_chords):
        x, y, z = section.leading_edge_xyz_coordinates
        sections.append(WingSectionType.from_projected_chord(
            (x, y * span_factor, z), chord_m * chord_factor, section.incidence_deg, section.airfoil_file_path
        ))

    return WingType.from_sections(sections)
