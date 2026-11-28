"""Contracts for wing studies and their candidate results."""

from pathlib import Path

from pydantic import BaseModel, Field, PositiveInt, computed_field, field_validator

from aircraft_platform.domain.entities import PositiveFiniteFloat, WingType
from aircraft_platform.solvers.avl.reports import CandidateEvaluation


class Trial(BaseModel):
    span_factor: float
    taper_factor: float
    span_m: float
    wing_area_m2: float
    directory: Path
    wing_geometry: WingType | None = None
    evaluation: CandidateEvaluation | None = None
    error: str | None = None
    lift_to_drag_change: float | None = None

    @computed_field
    @property
    def passed(self) -> bool:
        result = self.evaluation
        return result is not None and result.static_stability_passed and result.dynamic_stability_passed


class SearchSettings(BaseModel):
    span_bounds: tuple[PositiveFiniteFloat, PositiveFiniteFloat] = (0.9, 1.1)
    taper_bounds: tuple[PositiveFiniteFloat, PositiveFiniteFloat] = (0.8, 1.2)
    generations: PositiveInt = 8
    seed: int = Field(default=42, ge=0)

    @field_validator("span_bounds", "taper_bounds")
    @classmethod
    def contains_stock(cls, bounds: tuple[float, float]) -> tuple[float, float]:
        lower, upper = bounds
        if lower >= upper or not lower <= 1 <= upper:
            raise ValueError("bounds must increase and include the stock factor of 1.0")
        return bounds


class StudyResult(BaseModel):
    baseline: Trial
    best: Trial | None
    trials: list[Trial]
    settings: SearchSettings | None = None
    stop_reason: str | None = None

    @computed_field
    @property
    def lift_to_drag_change(self) -> float | None:
        if self.best is None or self.best.evaluation is None or self.baseline.evaluation is None:
            return None
        return self.best.evaluation.lift_to_drag - self.baseline.evaluation.lift_to_drag
