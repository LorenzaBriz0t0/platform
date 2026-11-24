"""Compare wing variants under a common flight condition."""

from pathlib import Path

from pydantic import BaseModel, Field, PositiveInt, computed_field, field_validator

from aircraft_platform.domain.entities import PositiveFiniteFloat
from aircraft_platform.geometry.factories import resize_wing, surface_dimensions
from aircraft_platform.pipeline.evaluate import evaluate_case
from aircraft_platform.solvers.avl.export import EvaluationInput
from aircraft_platform.solvers.avl.reports import AvlError, CandidateEvaluation


class Trial(BaseModel):
    span_factor: float
    taper_factor: float
    span_m: float
    wing_area_m2: float
    directory: Path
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


def _variant(inputs: EvaluationInput, span_factor: float, taper_factor: float) -> EvaluationInput:
    if (span_factor, taper_factor) == (1.0, 1.0):
        return inputs

    stock = inputs.aircraft.wing
    wing = resize_wing(stock, span_factor, taper_factor)
    old_chord = surface_dimensions(stock).mean_aerodynamic_chord_m
    new_chord = surface_dimensions(wing).mean_aerodynamic_chord_m
    reference = inputs.reference.model_copy(update={
        "span_m": inputs.reference.span_m * span_factor,
        "chord_m": inputs.reference.chord_m * new_chord / old_chord,
    })
    return inputs.model_copy(update={
        "aircraft": inputs.aircraft.model_copy(update={"wing": wing}),
        "reference": reference,
    })


def evaluate_trial(
    inputs: EvaluationInput, directory: Path, span_factor: float, taper_factor: float = 1.0
) -> Trial:
    variant = _variant(inputs, span_factor, taper_factor)
    dimensions = surface_dimensions(variant.aircraft.wing)
    trial = Trial(
        span_factor=span_factor,
        taper_factor=taper_factor,
        span_m=dimensions.projected_extent_m,
        wing_area_m2=dimensions.area_m2,
        directory=directory,
    )
    try:
        trial.evaluation = evaluate_case(variant, directory)
    except (AvlError, ValueError) as error:
        trial.error = str(error)
    return trial


def _lift_to_drag(trial: Trial) -> float:
    return trial.evaluation.lift_to_drag if trial.evaluation is not None else float("-inf")


def rank_passing_trials(trials: list[Trial]) -> list[Trial]:
    return sorted((trial for trial in trials if trial.passed), key=_lift_to_drag, reverse=True)


def compare_trials(
    baseline: Trial,
    trials: list[Trial],
    directory: Path,
    *,
    settings: SearchSettings | None = None,
    stop_reason: str | None = None,
) -> StudyResult:
    if baseline.evaluation is not None:
        for trial in trials:
            if trial.evaluation is not None:
                trial.lift_to_drag_change = trial.evaluation.lift_to_drag - baseline.evaluation.lift_to_drag
    best = next(iter(rank_passing_trials(trials)), None)
    result = StudyResult(baseline=baseline, best=best, trials=trials, settings=settings, stop_reason=stop_reason)
    (directory / "comparison.json").write_text(result.model_dump_json(indent=2) + "\n")
    return result


def sweep(inputs: EvaluationInput, directory: Path) -> StudyResult:
    directory.mkdir(parents=True)
    trials = [
        evaluate_trial(inputs, directory / f"span-{factor:.2f}", factor) for factor in (0.95, 1.0, 1.05)
    ]
    return compare_trials(trials[1], trials, directory)


def print_summary(study: StudyResult, directory: Path) -> None:
    print(f"Evaluated {len(study.trials)} candidates.")
    if study.baseline.evaluation is not None:
        print(f"Stock L/D: {study.baseline.evaluation.lift_to_drag:.3f}")
    else:
        print(f"Stock evaluation failed: {study.baseline.error}")
    if study.best is None:
        print("No candidate passed trim and the stability checks.")
    elif study.best.evaluation is not None:
        best = study.best
        print(f"Best AVL L/D (pending MATLAB): {best.evaluation.lift_to_drag:.3f} at span {best.span_m:.3f} m")
        print(f"Span factor: {best.span_factor:.4f} | Taper factor: {best.taper_factor:.4f}")
        if study.lift_to_drag_change is not None:
            print(f"Change from stock: {study.lift_to_drag_change:+.3f}")
            if study.lift_to_drag_change <= 0:
                print("No passing candidate improved on the stock L/D.")
    if study.stop_reason:
        print(f"Search stopped: {study.stop_reason}")
    print(f"Comparison: {directory / 'comparison.json'}")
