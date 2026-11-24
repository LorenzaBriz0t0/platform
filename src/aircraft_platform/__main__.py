"""Command-line entry point for the geometry and AVL workflow."""

from argparse import ArgumentParser
from pathlib import Path

from aircraft_platform.geometry.validate_geometry_repository import main as geometry_main
from aircraft_platform.solvers.avl.reports import AvlError
from aircraft_platform.solvers.avl.runner import evaluate_native


def main() -> None:
    parser = ArgumentParser(prog="aircraft-platform")
    commands = parser.add_subparsers(dest="command", required=True)

    geometry = commands.add_parser("geometry", help="validate a geometry file")
    geometry.add_argument("geometry_file", type=Path)
    geometry.add_argument("--json", action="store_true")

    native = commands.add_parser("native", help="evaluate MIT's native Bubble Dancer files")
    native.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    if args.command == "geometry":
        geometry_main([str(args.geometry_file), *(["--json"] if args.json else [])])
        return

    try:
        result = evaluate_native(args.out)
    except (AvlError, OSError, ValueError) as error:
        parser.error(str(error))
    print(result.model_dump_json(indent=2))


if __name__ == "__main__":
    main()
