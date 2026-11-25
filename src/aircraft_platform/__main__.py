"""Command-line entry point for the geometry and AVL workflow."""

from argparse import ArgumentParser
from pathlib import Path

from aircraft_platform.geometry.validate_geometry_repository import main as geometry_main
from aircraft_platform.pipeline.evaluate import evaluate_case
from aircraft_platform.pipeline.optimize import optimize
from aircraft_platform.pipeline.study import SearchSettings, print_summary, sweep
from aircraft_platform.solvers.avl.export import load_case
from aircraft_platform.solvers.avl.reports import AvlError
from aircraft_platform.solvers.avl.runner import evaluate_native
from aircraft_platform.solvers.matlab.stability import MatlabError, check_candidates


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
    optimization.add_argument("flightcase_file", type=Path)
    optimization.add_argument("--out", type=Path, required=True)
    optimization.add_argument("--span-bounds", nargs=2, type=float, metavar="FACTOR", default=(0.9, 1.1))
    optimization.add_argument("--taper-bounds", nargs=2, type=float, metavar="FACTOR", default=(0.8, 1.2))
    optimization.add_argument("--generations", type=int, default=8)
    optimization.add_argument("--seed", type=int, default=42)

    matlab = commands.add_parser("matlab-stability", help="check AVL results with Aerospace Toolbox on the host")
    matlab.add_argument("run_directory", type=Path)
    matlab.add_argument("--matlab-root", type=Path)
    args = parser.parse_args()

    if args.command == "geometry":
        geometry_main([str(args.geometry_file), *(["--json"] if args.json else [])])
        return

    try:
        if args.command == "matlab-stability":
            selection = check_candidates(args.run_directory, args.matlab_root)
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
            print(args.run_directory / "matlab-stability.json")
            if selection.winner is None:
                print("No candidate passed the final stability checks.")
                raise SystemExit(1)
            print(f"Confirmed winner: {selection.winner.candidate} | L/D: {selection.winner.lift_to_drag:.3f}")
            return
        if args.command == "native":
            result = evaluate_native(args.out)
        else:
            inputs = load_case(args.flightcase_file)
            if args.command == "sweep":
                print_summary(sweep(inputs, args.out), args.out)
                return
            if args.command == "optimize":
                settings = SearchSettings(
                    span_bounds=args.span_bounds,
                    taper_bounds=args.taper_bounds,
                    generations=args.generations,
                    seed=args.seed,
                )
                print_summary(optimize(inputs, args.out, settings), args.out)
                return
            result = evaluate_case(inputs, args.out, trim_mode=args.trim, replay_trim=args.replay_trim)
    except (AvlError, MatlabError, OSError, ValueError) as error:
        parser.error(str(error))
    print(result.model_dump_json(indent=2))


if __name__ == "__main__":
    main()
