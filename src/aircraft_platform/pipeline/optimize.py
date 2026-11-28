"""Search for higher trimmed lift-to-drag ratio with the stock wing as the seed."""

from collections.abc import Iterable
from math import inf, nextafter
from pathlib import Path

from aircraft_platform.pipeline.study import SearchSettings, StudyResult, Trial, compare_trials, evaluate_trial
from aircraft_platform.solvers.avl.export import EvaluationInput
from aircraft_platform.solvers.avl.reports import AvlError
from scipy.optimize import NonlinearConstraint, differential_evolution

def optimize(inputs: EvaluationInput, directory: Path, settings: SearchSettings) -> StudyResult:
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


def main() -> None:
    """Execute the AVL phase inside Compose using settings supplied by the host."""
    from argparse import ArgumentParser

    from aircraft_platform.pipeline.study import print_summary
    from aircraft_platform.repositories.avl import AvlCaseRepository

    parser = ArgumentParser(description="Internal AVL optimization worker")
    parser.add_argument("flightcase_file", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("settings_json")
    args = parser.parse_args()
    try:
        settings = SearchSettings.model_validate_json(args.settings_json)
        inputs = AvlCaseRepository().load(args.flightcase_file)
        print_summary(optimize(inputs, args.out, settings), args.out)
    except (AvlError, OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
