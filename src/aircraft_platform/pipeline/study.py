"""Compare wing variants under a common flight condition."""

from pathlib import Path

from aircraft_platform.geometry.factories import resize_wing, surface_dimensions
from aircraft_platform.pipeline.evaluate import evaluate_case
from aircraft_platform.solvers.avl.export import EvaluationInput
from aircraft_platform.pipeline.study_models import SearchSettings, StudyResult, Trial
from aircraft_platform.repositories.results import RunResultsRepository
from aircraft_platform.solvers.avl.reports import AvlError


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
        wing_geometry=variant.aircraft.wing,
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
    RunResultsRepository(directory).save_study(result)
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
