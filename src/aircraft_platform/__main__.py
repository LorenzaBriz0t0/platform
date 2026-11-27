"""Command-line entry point for aircraft geometry, AVL, and MATLAB."""

import json
from argparse import ArgumentParser
from pathlib import Path

from pydantic import ValidationError

from aircraft_platform.geometry.factories import aircraft_dimensions
from aircraft_platform.pipeline.comparison import comparison_markdown
from aircraft_platform.pipeline.evaluate import evaluate_case
from aircraft_platform.pipeline.optimize import optimize
from aircraft_platform.pipeline.run import optimize_in_compose
from aircraft_platform.pipeline.study import SearchSettings, print_summary, sweep
from aircraft_platform.repositories.avl import AvlCaseRepository
from aircraft_platform.repositories.geometry import GeometryRepository
from aircraft_platform.repositories.results import RunResultsRepository
from aircraft_platform.solvers.avl.reports import AvlError
from aircraft_platform.solvers.avl.runner import evaluate_native
from aircraft_platform.solvers.matlab.stability import MatlabError, check_candidates


def report_geometry(path: Path, json_output: bool, parser: ArgumentParser) -> None:
    try:
        aircraft = GeometryRepository().load_aircraft(path)
    except ValidationError as error:
        issues = [
            {
                "field": ".".join([error.title, *(str(part) for part in item["loc"])]),
                "message": item["msg"],
            }
            for item in error.errors()
        ]
    except (OSError, ValueError) as error:
        issues = [{"field": "geometry", "message": str(error)}]
    else:
        dimensions = aircraft_dimensions(aircraft)
        if json_output:
            print(json.dumps({
                "aircraft": aircraft.model_dump(mode="json"),
                "dimensions": {name: value.model_dump(mode="json") for name, value in dimensions.items()},
                "issues": [],
            }, indent=2, ensure_ascii=False))
            return

        for name, value in dimensions.items():
            extent_label = "Height" if name == "vertical_tail" else "Span"
            print(
                f"{name}: {extent_label}: {value.projected_extent_m:.3f} m"
                f" | Area: {value.area_m2:.3f} m²"
                f" | MAC: {value.mean_aerodynamic_chord_m:.3f} m"
                f" | Aspect ratio: {value.aspect_ratio:.3f}"
            )
        return

    if json_output:
        print(json.dumps({"aircraft": None, "dimensions": {}, "issues": issues}, indent=2, ensure_ascii=False))
        raise SystemExit(2)
    parser.error("\n".join(f"{issue['field']}: {issue['message']}" for issue in issues))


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
        print(results.save_comparison_report(comparison_markdown(study, selection)))
    if selection.winner is None:
        print("No candidate passed the final stability checks.")
        raise SystemExit(1)
    print(f"Confirmed winner: {selection.winner.candidate} | L/D: {selection.winner.lift_to_drag:.3f}")


def main() -> None:
    parser = ArgumentParser(prog="aircraft-platform")
    commands = parser.add_subparsers(dest="command", required=True)

    geometry = commands.add_parser("geometry", help="validate a geometry file")
    geometry.add_argument("geometry_file", type=Path)
    geometry.add_argument("--json", action="store_true")

    native = commands.add_parser("native", help="evaluate MIT's native Bubble Dancer files")
    native.add_argument("--out", type=Path, required=True)

    evaluate = commands.add_parser("evaluate", help="evaluate a platform flight case with AVL")
    evaluate.add_argument("flightcase_file", type=Path)
    evaluate.add_argument("--out", type=Path, required=True)
    trim = evaluate.add_mutually_exclusive_group()
    trim.add_argument(
        "--trim", choices=("glide", "level"), default="glide",
        help="solve steady glide (default) or straight and level flight with ideal thrust",
    )
    trim.add_argument("--replay-trim", action="store_true", help="replay the input coefficient targets for comparison")

    sweep_parser = commands.add_parser("sweep", help="compare the stock wing and two span variants")
    sweep_parser.add_argument("flightcase_file", type=Path)
    sweep_parser.add_argument("--out", type=Path, required=True)

    optimization = commands.add_parser("optimize", help="maximize trimmed L/D with the stock wing as a seed")
    run = commands.add_parser("run", help="optimize with AVL in Compose, then confirm the winner on the host")
    for command in (optimization, run):
        command.add_argument("flightcase_file", type=Path)
        command.add_argument("--out", type=Path, required=True)
        command.add_argument("--span-bounds", nargs=2, type=float, metavar="FACTOR", default=(0.9, 1.1))
        command.add_argument("--taper-bounds", nargs=2, type=float, metavar="FACTOR", default=(0.8, 1.2))
        command.add_argument("--generations", type=int, default=8)
        command.add_argument("--seed", type=int, default=42)
    run.add_argument("--matlab-root", type=Path)

    matlab = commands.add_parser("matlab-stability", help="check AVL results with Aerospace Toolbox on the host")
    matlab.add_argument("run_directory", type=Path)
    matlab.add_argument("--matlab-root", type=Path)
    args = parser.parse_args()

    if args.command == "geometry":
        report_geometry(args.geometry_file, args.json, geometry)
        return

    try:
        if args.command == "matlab-stability":
            report_matlab_stability(args.run_directory, args.matlab_root)
            return
        if args.command in ("optimize", "run"):
            settings = SearchSettings(
                span_bounds=args.span_bounds,
                taper_bounds=args.taper_bounds,
                generations=args.generations,
                seed=args.seed,
            )
            if args.command == "run":
                optimize_in_compose(args.flightcase_file, args.out, settings)
                report_matlab_stability(args.out, args.matlab_root)
            else:
                inputs = AvlCaseRepository().load(args.flightcase_file)
                print_summary(optimize(inputs, args.out, settings), args.out)
            return
        if args.command == "native":
            result = evaluate_native(args.out)
        else:
            inputs = AvlCaseRepository().load(args.flightcase_file)
            if args.command == "sweep":
                print_summary(sweep(inputs, args.out), args.out)
                return
            result = evaluate_case(inputs, args.out, trim_mode=args.trim, replay_trim=args.replay_trim)
    except (AvlError, MatlabError, OSError, ValueError) as error:
        parser.error(str(error))
    print(result.model_dump_json(indent=2))


if __name__ == "__main__":
    main()
