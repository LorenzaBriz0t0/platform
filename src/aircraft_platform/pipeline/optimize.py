"""Search for higher trimmed lift-to-drag ratio with the stock wing as the seed."""

from collections.abc import Iterable
from math import inf, nextafter
from pathlib import Path

from aircraft_platform.pipeline.study import SearchSettings, StudyResult, Trial, compare_trials, evaluate_trial
from aircraft_platform.solvers.avl.export import EvaluationInput
from aircraft_platform.solvers.avl.reports import AvlError


def optimize(inputs: EvaluationInput, directory: Path, settings: SearchSettings) -> StudyResult:
    from scipy.optimize import NonlinearConstraint, differential_evolution

    directory.mkdir(parents=True)
    trials: dict[tuple[float, float], Trial] = {}

    def trial_for(factors: Iterable[float]) -> Trial:
        span, taper = (float(value) for value in factors)
        key = (span, taper)
        if key not in trials:
            trial_dir = directory / f"candidate-{len(trials):03d}"
            trials[key] = evaluate_trial(inputs, trial_dir, span, taper)
        return trials[key]

    def objective(factors: Iterable[float]) -> float:
        evaluation = trial_for(factors).evaluation
        return -evaluation.lift_to_drag if evaluation is not None else inf

    def stability_margins(factors: Iterable[float]) -> tuple[float, float, float, float]:
        evaluation = trial_for(factors).evaluation
        if evaluation is None:
            return -1.0, -1.0, -1.0, -1.0
        derivatives = evaluation.derivatives
        return -derivatives.cm_alpha, -derivatives.cl_beta, derivatives.cn_beta, -evaluation.largest_real_eigenvalue

    stock = (1.0, 1.0)
    baseline = trial_for(stock)
    if baseline.evaluation is None:
        raise AvlError(f"stock evaluation failed: {baseline.error}")

    search = differential_evolution(
        objective,
        bounds=(settings.span_bounds, settings.taper_bounds),
        x0=stock,
        constraints=(NonlinearConstraint(stability_margins, nextafter(0.0, 1.0), inf),),
        rng=settings.seed,
        popsize=5,
        maxiter=settings.generations,
        tol=0,
        atol=0,
        polish=False,
    )
    return compare_trials(
        baseline, list(trials.values()), directory, settings=settings, stop_reason=str(search.message)
    )
