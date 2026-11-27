"""Solver-independent models in the aircraft frame.

The origin is the main wing's centerline leading edge. Positive x points aft,
positive y points right, and positive z points up. Dimensions are in SI units
and input angles are in degrees.
"""

from itertools import pairwise
from math import atan2, degrees, radians, tan
from typing import Annotated, Literal, Self

from pydantic import AfterValidator, BaseModel, Field, FiniteFloat, field_validator, model_validator, validate_call


PositiveFiniteFloat = Annotated[FiniteFloat, Field(gt=0)]
NonnegativeFiniteFloat = Annotated[FiniteFloat, Field(ge=0)]
Fraction = Annotated[FiniteFloat, Field(ge=0, le=1)]
Coordinates = tuple[FiniteFloat, FiniteFloat, FiniteFloat]
AirfoilFilePath = Annotated[str, Field(min_length=1)]


class WingSectionType(BaseModel):
    leading_edge_xyz_coordinates: Coordinates  # x, y, z coordinates of the leading edge
    trailing_edge_xyz_coordinates: Coordinates  # x, y, z coordinates of the trailing edge
    chord_m: PositiveFiniteFloat  # local chord projected onto x: x_trailing_edge - x_leading_edge
    incidence_deg: FiniteFloat  # local incidence angle in degrees
    airfoil_file_path: AirfoilFilePath | None = None  # omitted for a flat section

    @classmethod
    def from_projected_chord(
        cls, leading_edge_xyz_m: Coordinates, chord_m: PositiveFiniteFloat, incidence_deg: FiniteFloat,
        airfoil_file_path: AirfoilFilePath | None = None, *, vertical: bool = False,
    ) -> Self:
        """Reconstruct the internal trailing edge from the x-projected chord.

        The projected chord is the adjacent side of the incidence triangle,
        so chord_m * tan(incidence) gives the signed transverse offset.
        Positive incidence moves the trailing edge down for horizontal
        surfaces and to the right for the vertical tail.
        """
        if not -90 < incidence_deg < 90:
            raise ValueError("section incidence must be between -90 and 90 degrees")
        x, y, z = leading_edge_xyz_m
        x_trailing_edge = x + chord_m
        incidence_offset_m = chord_m * tan(radians(incidence_deg))
        trailing_edge = (
            (x_trailing_edge, y + incidence_offset_m, z)
            if vertical else (x_trailing_edge, y, z - incidence_offset_m)
        )
        return cls(
            leading_edge_xyz_coordinates=leading_edge_xyz_m,
            trailing_edge_xyz_coordinates=trailing_edge,
            chord_m=chord_m,
            incidence_deg=incidence_deg,
            airfoil_file_path=airfoil_file_path,
        )


def validate_horizontal_sections(sections: list[WingSectionType]) -> list[WingSectionType]:
    lateral_positions = [section.leading_edge_xyz_coordinates[1] for section in sections]
    if lateral_positions[0] != 0:
        raise ValueError("the root leading edge must lie on the centerline (y = 0)")
    if any(tip <= root for root, tip in pairwise(lateral_positions)):
        raise ValueError("section leading edges must increase in y from root to tip")
    return sections


HorizontalSections = Annotated[
    list[WingSectionType], Field(min_length=2), AfterValidator(validate_horizontal_sections)
]


def _surface_parameters(
    sections: list[WingSectionType], axis: Literal[1, 2],
) -> tuple[float, dict[str, object]]:
    if len(sections) < 2:
        raise ValueError("a lifting surface requires at least two sections")
    root, tip = sections[0], sections[-1]
    start, end = root.leading_edge_xyz_coordinates, tip.leading_edge_xyz_coordinates
    extent = end[axis] - start[axis]
    return extent, {
        "root_chord": root.chord_m,
        "tip_chord": tip.chord_m,
        "sweep_angle": degrees(atan2(end[0] - start[0], extent)),
        "airfoil_distribution": sections,
        "geometric_reference_point": start,
    }


class WingType(BaseModel):
    span: PositiveFiniteFloat  # full projected span in meters
    root_chord: PositiveFiniteFloat  # root chord in meters
    tip_chord: PositiveFiniteFloat  # tip chord in meters
    sweep_angle: FiniteFloat  # leading-edge sweep in degrees, positive aft
    dihedral_angle: FiniteFloat  # dihedral angle in degrees, positive tip up
    incidence_angle: FiniteFloat  # root incidence in degrees, positive leading edge up
    airfoil_distribution: HorizontalSections  # right-half sections in root-to-tip order
    geometric_reference_point: Coordinates  # x, y, z in the aircraft frame

    @classmethod
    def from_sections(cls, sections: list[WingSectionType]) -> Self:
        extent, parameters = _surface_parameters(sections, 1)
        root, tip = sections[0], sections[-1]
        rise = tip.leading_edge_xyz_coordinates[2] - root.leading_edge_xyz_coordinates[2]
        return cls.model_validate({
            **parameters, "span": 2 * extent,
            "dihedral_angle": degrees(atan2(rise, extent)),
            "incidence_angle": root.incidence_deg,
        })

    @property
    def taper_ratio(self) -> float:
        return self.tip_chord / self.root_chord

    @property
    def twist_distribution_deg(self) -> list[float]:
        root_incidence = self.airfoil_distribution[0].incidence_deg
        return [section.incidence_deg - root_incidence for section in self.airfoil_distribution]


class HorizontalTailType(BaseModel):
    span: PositiveFiniteFloat  # full projected span in meters
    root_chord: PositiveFiniteFloat  # root chord in meters
    tip_chord: PositiveFiniteFloat  # tip chord in meters
    sweep_angle: FiniteFloat  # leading-edge sweep in degrees, positive aft
    incidence_angle: FiniteFloat  # root incidence in degrees, positive leading edge up
    airfoil_distribution: HorizontalSections  # right-half sections in root-to-tip order
    geometric_reference_point: Coordinates  # x, y, z in the aircraft frame

    @classmethod
    def from_sections(cls, sections: list[WingSectionType]) -> Self:
        extent, parameters = _surface_parameters(sections, 1)
        return cls.model_validate({
            **parameters, "span": 2 * extent, "incidence_angle": sections[0].incidence_deg,
        })


class VerticalTailType(BaseModel):
    height: PositiveFiniteFloat  # projected height along z in meters
    root_chord: PositiveFiniteFloat  # root chord in meters
    tip_chord: PositiveFiniteFloat  # tip chord in meters
    sweep_angle: FiniteFloat  # leading-edge sweep in degrees, positive aft
    airfoil_distribution: list[WingSectionType] = Field(min_length=2)  # sections in root-to-tip order
    geometric_reference_point: Coordinates  # x, y, z in the aircraft frame

    @classmethod
    def from_sections(cls, sections: list[WingSectionType]) -> Self:
        extent, parameters = _surface_parameters(sections, 2)
        return cls.model_validate({**parameters, "height": extent})

    @field_validator("airfoil_distribution")
    @classmethod
    def validate_section_order(cls, sections: list[WingSectionType]) -> list[WingSectionType]:
        heights = [section.leading_edge_xyz_coordinates[2] for section in sections]
        if any(tip <= root for root, tip in pairwise(heights)):
            raise ValueError("section leading edges must increase in z from root to tip")
        return sections


class FuselageSectionType(BaseModel):
    station_m: NonnegativeFiniteFloat  # distance aft of the fuselage reference point
    width_m: NonnegativeFiniteFloat  # cross-section width along y
    height_m: NonnegativeFiniteFloat  # cross-section height along z


class FuselageType(BaseModel):
    length_m: PositiveFiniteFloat  # length along x
    max_height_m: PositiveFiniteFloat  # maximum height along z
    cross_sections: list[FuselageSectionType] = Field(min_length=2)  # stations from nose to tail
    geometric_reference_point: Coordinates  # fuselage nose in the aircraft frame

    @model_validator(mode="after")
    def validate_cross_sections(self) -> Self:
        stations = [section.station_m for section in self.cross_sections]
        if any(aft <= forward for forward, aft in zip(stations, stations[1:])):
            raise ValueError("cross-section stations must increase from nose to tail")
        if stations[-1] > self.length_m:
            raise ValueError("cross-section stations must lie within the fuselage length")
        if any(section.height_m > self.max_height_m for section in self.cross_sections):
            raise ValueError("cross-section heights must be at most the maximum fuselage height")
        return self


class FuselageProfileType(BaseModel):
    name: str
    profile_file: AirfoilFilePath
    translation_xyz_m: Coordinates  # position of the profile origin in the aircraft frame


class ControlSurfaceType(BaseModel):
    kind: Literal["aileron", "elevator", "rudder", "flap"]
    surface: Literal["wing", "horizontal_tail", "vertical_tail"]  # parent lifting surface
    span_start_fraction: Fraction  # inboard end measured from root (0) to tip (1)
    span_end_fraction: Fraction  # outboard end measured from root (0) to tip (1)
    hinge_chord_fraction: Annotated[FiniteFloat, Field(ge=0, lt=1)]  # fraction aft of the leading edge

    @model_validator(mode="after")
    def validate_span(self) -> Self:
        if self.span_end_fraction <= self.span_start_fraction:
            raise ValueError("span_end_fraction must be greater than span_start_fraction")
        return self


class MassProperties(BaseModel):
    mass_kg: PositiveFiniteFloat  # total aircraft mass
    center_of_gravity: Coordinates  # x, y, z in the aircraft frame
    ixx_kg_m2: PositiveFiniteFloat  # moment about the x axis through the center of gravity
    iyy_kg_m2: PositiveFiniteFloat  # moment about the y axis through the center of gravity
    izz_kg_m2: PositiveFiniteFloat  # moment about the z axis through the center of gravity
    ixy_kg_m2: FiniteFloat  # product of inertia integral of x*y dm about the center of gravity
    ixz_kg_m2: FiniteFloat  # product of inertia integral of x*z dm about the center of gravity
    iyz_kg_m2: FiniteFloat  # product of inertia integral of y*z dm about the center of gravity


class FlightCondition(BaseModel):
    altitude_m: FiniteFloat  # altitude relative to mean sea level
    velocity_m_s: PositiveFiniteFloat  # true airspeed
    alpha_deg: FiniteFloat  # angle of attack, positive nose up relative to the flight path
    beta_deg: FiniteFloat  # sideslip angle, positive for relative wind from the right
    mach: NonnegativeFiniteFloat  # Mach number
    reynolds: PositiveFiniteFloat  # Reynolds number based on the reference chord


class AtmosphericConditions(BaseModel):
    temperature_k: PositiveFiniteFloat  # absolute air temperature
    pressure_pa: PositiveFiniteFloat  # static air pressure
    density_kg_m3: PositiveFiniteFloat  # air density
    dynamic_viscosity_pa_s: PositiveFiniteFloat  # dynamic viscosity of air
    speed_of_sound_m_s: PositiveFiniteFloat  # local speed of sound


class Aircraft(BaseModel):
    wing: WingType
    horizontal_tail: HorizontalTailType | None = None
    vertical_tail: VerticalTailType | None = None
    fuselage: FuselageType | FuselageProfileType | None = None
    control_surfaces: list[ControlSurfaceType] = Field(default_factory=list)
    mass_properties: MassProperties | None = None
