"""Load and validate solver-independent aircraft geometry files."""

from argparse import ArgumentParser
from pathlib import Path
from typing import Literal, Self, cast

from pydantic import BaseModel, Field, FiniteFloat, ValidationError, model_validator

from aircraft_platform.domain.entities import (
    Aircraft,
    AirfoilFilePath,
    ControlSurfaceType,
    Coordinates,
    FuselageProfileType,
    FuselageType,
    HorizontalTailType,
    PositiveFiniteFloat,
    VerticalTailType,
    WingType,
)
from aircraft_platform.geometry.factories import (
    LiftingSurface,
    SurfaceDimensions,
    SurfaceName,
    make_section,
    make_surface,
    surface_dimensions,
)


class _SectionInput(BaseModel):
    leading_edge_xyz_m: Coordinates
    chord_m: PositiveFiniteFloat
    incidence_deg: FiniteFloat = Field(gt=-90, lt=90)
    airfoil_file: AirfoilFilePath | None = None


class _ControlInput(BaseModel):
    name: Literal["aileron", "elevator", "rudder", "flap"]
    hinge_chord_fraction: FiniteFloat = Field(ge=0, lt=1)
    first_section: int = Field(ge=0)
    last_section: int = Field(ge=0)


class _SurfaceInput(BaseModel):
    name: SurfaceName
    mirror_about_centerline: bool
    sections: list[_SectionInput] = Field(min_length=2)
    controls: list[_ControlInput] = Field(default_factory=list)

    @model_validator(mode="after")
    def validate_geometry(self) -> Self:
        if self.mirror_about_centerline != (self.name != "vertical_tail"):
            raise ValueError(f"{self.name}: invalid mirror_about_centerline for this surface")
        for control in self.controls:
            if not control.first_section < control.last_section < len(self.sections):
                raise ValueError(f"{self.name}.{control.name}: control section indices must increase within the surface")
        return self


class _GeometryFile(BaseModel):
    surfaces: list[dict[str, object]]
    bodies: list[FuselageType | FuselageProfileType] = Field(default_factory=list, max_length=1)


class GeometryIssue(BaseModel):
    field: str
    message: str


class GeometryEvaluation(BaseModel):
    aircraft: Aircraft | None = None
    dimensions: dict[SurfaceName, SurfaceDimensions] = Field(default_factory=dict)
    issues: list[GeometryIssue] = Field(default_factory=list)


def load_wing(path: Path) -> WingType:
    """Construct a validated, symmetric main wing from JSON geometry."""
    geometry = _read_geometry(path)
    source = _find_wing(geometry)
    return cast(WingType, _build_surface(source))


def load_aircraft(path: Path) -> Aircraft:
    """Construct the main wing and the optional surfaces and body in the file."""
    geometry = _read_geometry(path)
    wing = _find_wing(geometry)
    sources = {wing.name: wing}
    for data in geometry.surfaces:
        if data.get("name") == "wing":
            continue
        source = _SurfaceInput.model_validate(data)
        if source.name in sources:
            raise ValueError(f"geometry contains more than one surface named {source.name!r}")
        sources[source.name] = source

    surfaces = {name: _build_surface(source) for name, source in sources.items()}
    return Aircraft(
        wing=cast(WingType, surfaces["wing"]),
        horizontal_tail=cast(HorizontalTailType | None, surfaces.get("horizontal_tail")),
        vertical_tail=cast(VerticalTailType | None, surfaces.get("vertical_tail")),
        fuselage=geometry.bodies[0] if geometry.bodies else None,
        control_surfaces=[
            control for source in sources.values() for control in _build_controls(source)
        ],
    )


def wing_dimensions(wing: WingType) -> tuple[float, float]:
    """Return the full projected span in meters and wing area in square meters."""
    dimensions = surface_dimensions(wing)
    return dimensions.projected_extent_m, dimensions.area_m2


def evaluate_geometry(path: Path) -> GeometryEvaluation:
    """Return normalized geometry, projected dimensions, and validation issues."""
    try:
        aircraft = load_aircraft(path)
    except ValidationError as error:
        return GeometryEvaluation(issues=[
            GeometryIssue(
                field=".".join([error.title, *(str(part) for part in item["loc"])]),
                message=item["msg"],
            )
            for item in error.errors()
        ])
    except (OSError, ValueError) as error:
        return GeometryEvaluation(issues=[GeometryIssue(field="geometry", message=str(error))])

    dimensions = {"wing": surface_dimensions(aircraft.wing)}
    if aircraft.horizontal_tail is not None:
        dimensions["horizontal_tail"] = surface_dimensions(aircraft.horizontal_tail)
    if aircraft.vertical_tail is not None:
        dimensions["vertical_tail"] = surface_dimensions(aircraft.vertical_tail)
    return GeometryEvaluation(aircraft=aircraft, dimensions=dimensions)


def _read_geometry(path: Path) -> _GeometryFile:
    return _GeometryFile.model_validate_json(path.read_text(encoding="utf-8"))


def _find_wing(geometry: _GeometryFile) -> _SurfaceInput:
    wings = [surface for surface in geometry.surfaces if surface.get("name") == "wing"]
    if len(wings) != 1:
        raise ValueError("geometry must contain exactly one surface named 'wing'")
    return _SurfaceInput.model_validate(wings[0])


def _build_surface(source: _SurfaceInput) -> LiftingSurface:
    sections = [
        make_section(
            section.leading_edge_xyz_m,
            section.chord_m,
            section.incidence_deg,
            section.airfoil_file,
            vertical=source.name == "vertical_tail",
        )
        for section in source.sections
    ]
    return make_surface(source.name, sections)


def _build_controls(source: _SurfaceInput) -> list[ControlSurfaceType]:
    if not source.controls:
        return []
    axis = 2 if source.name == "vertical_tail" else 1
    stations = [section.leading_edge_xyz_m[axis] for section in source.sections]
    root = stations[0]
    extent = stations[-1] - root
    return [
        ControlSurfaceType(
            kind=control.name,
            surface=source.name,
            span_start_fraction=(stations[control.first_section] - root) / extent,
            span_end_fraction=(stations[control.last_section] - root) / extent,
            hinge_chord_fraction=control.hinge_chord_fraction,
        )
        for control in source.controls
    ]


def main(argv: list[str] | None = None) -> None:
    parser = ArgumentParser(description="Validate aircraft geometry and report projected dimensions.")
    parser.add_argument("geometry_file", type=Path)
    parser.add_argument("--json", action="store_true", help="print the normalized geometry and validation results")
    args = parser.parse_args(argv)

    result = evaluate_geometry(args.geometry_file)
    if args.json:
        print(result.model_dump_json(indent=2))
        if result.issues:
            raise SystemExit(2)
        return

    if result.issues:
        parser.error("\n".join(f"{issue.field}: {issue.message}" for issue in result.issues))
    for name, dimensions in result.dimensions.items():
        extent_label = "Height" if name == "vertical_tail" else "Span"
        print(
            f"{name}: {extent_label}: {dimensions.projected_extent_m:.3f} m"
            f" | Area: {dimensions.area_m2:.3f} m²"
            f" | MAC: {dimensions.mean_aerodynamic_chord_m:.3f} m"
            f" | Aspect ratio: {dimensions.aspect_ratio:.3f}"
        )


if __name__ == "__main__":
    main()
