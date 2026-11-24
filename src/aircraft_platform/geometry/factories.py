"""Construct and measure lifting surfaces in the aircraft frame."""

from itertools import pairwise
from math import atan2, degrees, isfinite, radians, tan
from typing import Literal, cast

from pydantic import BaseModel

from aircraft_platform.domain.entities import (
    Coordinates,
    HorizontalTailType,
    VerticalTailType,
    WingSectionType,
    WingType,
)


SurfaceName = Literal["wing", "horizontal_tail", "vertical_tail"]
LiftingSurface = WingType | HorizontalTailType | VerticalTailType


class SurfaceDimensions(BaseModel):
    projected_extent_m: float  # full span for horizontal surfaces, height for the vertical tail
    area_m2: float
    mean_aerodynamic_chord_m: float
    aspect_ratio: float


def make_section(
    leading_edge_xyz_m: Coordinates,
    chord_m: float,
    incidence_deg: float,
    airfoil_file_path: str | None,
    *,
    vertical: bool = False,
) -> WingSectionType:
    """Construct section edges from a projected chord and local incidence."""
    if not -90 < incidence_deg < 90:
        raise ValueError("section incidence must be between -90 and 90 degrees")

    x, y, z = leading_edge_xyz_m
    offset = chord_m * tan(radians(incidence_deg))
    # Positive incidence raises the leading edge along the section's local normal.
    trailing_edge = (x + chord_m, y + offset, z) if vertical else (x + chord_m, y, z - offset)
    return WingSectionType(
        leading_edge_xyz_coordinates=leading_edge_xyz_m,
        trailing_edge_xyz_coordinates=trailing_edge,
        chord_m=chord_m,
        incidence_deg=incidence_deg,
        airfoil_file_path=airfoil_file_path,
    )


def make_surface(name: SurfaceName, sections: list[WingSectionType]) -> LiftingSurface:
    """Construct a wing or tail and derive its geometric parameters from its sections."""
    if len(sections) < 2:
        raise ValueError("a lifting surface requires at least two sections")

    root, tip = sections[0], sections[-1]
    root_x, root_y, root_z = root.leading_edge_xyz_coordinates
    tip_x, tip_y, tip_z = tip.leading_edge_xyz_coordinates
    vertical = name == "vertical_tail"
    extent = tip_z - root_z if vertical else tip_y - root_y
    common = {
        "root_chord": root.chord_m,
        "tip_chord": tip.chord_m,
        "sweep_angle": degrees(atan2(tip_x - root_x, extent)),
        "airfoil_distribution": sections,
        "geometric_reference_point": root.leading_edge_xyz_coordinates,
    }
    if vertical:
        return VerticalTailType(height=extent, **common)

    if name == "horizontal_tail":
        return HorizontalTailType(span=2 * extent, incidence_angle=root.incidence_deg, **common)

    return WingType(
        span=2 * extent,
        dihedral_angle=degrees(atan2(tip_z - root_z, extent)),
        incidence_angle=root.incidence_deg,
        **common,
    )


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
        sections.append(make_section(
            (x, y * span_factor, z), chord_m * chord_factor, section.incidence_deg, section.airfoil_file_path
        ))

    return cast(WingType, make_surface("wing", sections))
