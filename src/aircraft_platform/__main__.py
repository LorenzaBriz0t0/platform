"""Command-line entry point for complete aircraft optimization studies."""

from argparse import ArgumentParser
from pathlib import Path

from aircraft_platform.pipeline.comparison import comparison_markdown
from aircraft_platform.pipeline.run import optimize_in_compose
from aircraft_platform.pipeline.study_models import SearchSettings
from aircraft_platform.repositories.avl import AvlRunRepository
from aircraft_platform.repositories.results import RunResultsRepository
from aircraft_platform.solvers.avl.reports import AvlError
from aircraft_platform.solvers.matlab.stability import MatlabError, check_candidates


def report_matlab_stability(directory: Path, matlab_root: Path | None) -> None:
    selection = check_candidates(directory, matlab_root)
    checks = selection.checks
    if selection.stock is not None and selection.stock not in checks:
        checks = [selection.stock, *checks]
    for check in checks:
        result = check.toolbox
        if result is None:
            print(f"{check.candidate}: check failed: {check.error}")
            continue
        print(
            f"{check.candidate}: trim={result.trim_passed}, static={result.static_stability_passed}, "
            f"dynamic={result.dynamic_stability_passed}, max Re(λ)={result.largest_real_eigenvalue:.5f} 1/s"
        )

    print(directory / "matlab-stability.json")
    results = RunResultsRepository(directory)
    study = results.find_study()
    if study is not None:
        if selection.winner is not None:
            for trial in (study.baseline, *study.trials):
                if trial.directory.name in (study.baseline.directory.name, selection.winner.directory.name):
                    if trial.wing_geometry is None:
                        trial.wing_geometry = AvlRunRepository(directory / trial.directory.name).load_wing_geometry()
        plot = "poles.png" if (directory / "poles.png").is_file() else None
        print(results.save_comparison_report(comparison_markdown(study, selection, pole_plot=plot)))
    if selection.winner is None:
        print("No candidate passed the final stability checks.")
        raise SystemExit(1)
    print(f"Confirmed winner: {selection.winner.candidate} | L/D: {selection.winner.lift_to_drag:.3f}")


def main() -> None:
    parser = ArgumentParser(prog="aircraft-platform")
    commands = parser.add_subparsers(dest="command", required=True)

    run = commands.add_parser("run", help="run an optimization study and confirm the winner with MATLAB")
    run.add_argument("flightcase_file", type=Path)
    run.add_argument("--out", type=Path, required=True)
    run.add_argument("--span-bounds", nargs=2, type=float, metavar="FACTOR", default=(0.9, 1.1))
    run.add_argument("--taper-bounds", nargs=2, type=float, metavar="FACTOR", default=(0.8, 1.2))
    run.add_argument("--generations", type=int, default=8)
    run.add_argument("--seed", type=int, default=42)
    run.add_argument("--matlab-root", type=Path)

    matlab = commands.add_parser("matlab-stability", help="retry the MATLAB check on saved results")
    matlab.add_argument("run_directory", type=Path)
    matlab.add_argument("--matlab-root", type=Path)
    args = parser.parse_args()

    try:
        if args.command == "matlab-stability":
            report_matlab_stability(args.run_directory, args.matlab_root)
            return

        settings = SearchSettings(
            span_bounds=args.span_bounds,
            taper_bounds=args.taper_bounds,
            generations=args.generations,
            seed=args.seed,
        )
        optimize_in_compose(args.flightcase_file, args.out, settings)
        report_matlab_stability(args.out, args.matlab_root)
    except (AvlError, MatlabError, OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
