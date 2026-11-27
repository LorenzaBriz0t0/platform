"""Read saved flight conditions and trim constraints."""

from pathlib import Path
from typing import Literal

from pydantic import BaseModel, FiniteFloat

from aircraft_platform.domain.entities import NonnegativeFiniteFloat, PositiveFiniteFloat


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


class FlightCaseRepository:
    def load(self, path: Path) -> FlightCase:
        return FlightCase.model_validate_json(path.read_text(encoding="utf-8"))
