"""Read saved aircraft mass and inertia data."""

from pathlib import Path

from pydantic import BaseModel, FiniteFloat

from aircraft_platform.domain.entities import Coordinates, MassProperties, PositiveFiniteFloat


class MassFile(BaseModel):
    aircraft_id: str
    mass_kg: PositiveFiniteFloat
    center_of_gravity_xyz_m: Coordinates
    avl_moments_and_products_of_inertia_kg_m2: dict[str, FiniteFloat]


    def to_mass_properties(self) -> MassProperties:
        return MassProperties.model_validate({
            "mass_kg": self.mass_kg,
            "center_of_gravity": self.center_of_gravity_xyz_m,
            **{f"{name.lower()}_kg_m2": value for name, value in self.avl_moments_and_products_of_inertia_kg_m2.items()},
        })


class MassRepository:
    def load(self, path: Path) -> MassFile:
        return MassFile.model_validate_json(path.read_text(encoding="utf-8"))
