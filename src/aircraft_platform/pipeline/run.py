"""Run the AVL phase of a complete study from the host."""

import subprocess
from pathlib import Path

from aircraft_platform.pipeline.study_models import SearchSettings
from aircraft_platform.solvers.avl.reports import AvlError


def optimize_in_compose(flightcase: Path, directory: Path, settings: SearchSettings) -> None:
    """Run the existing optimizer in the AVL service and write results to the checkout."""
    root = Path.cwd().resolve()
    if not (root / "compose.yaml").is_file():
        raise ValueError("run this command from the aircraft-platform checkout containing compose.yaml")
    try:
        case = flightcase.resolve().relative_to(root)
        output = directory.resolve().relative_to(root)
    except ValueError as error:
        raise ValueError("the flight case and output must be inside the checkout mounted by Compose") from error
    if not (root / case).is_file():
        raise FileNotFoundError(f"flight case does not exist: {flightcase}")
    if (root / output).exists():
        raise FileExistsError(f"choose a new output directory for the study: {directory}")

    compose = ["docker", "compose"]
    try:
        subprocess.run([*compose, "up", "-d", "--wait", "avl"], cwd=root, check=True)
        subprocess.run([
            *compose, "exec", "-T", "avl", "python", "-m", "aircraft_platform", "optimize",
            case.as_posix(), "--out", output.as_posix(),
            "--span-bounds", *map(str, settings.span_bounds),
            "--taper-bounds", *map(str, settings.taper_bounds),
            "--generations", str(settings.generations), "--seed", str(settings.seed),
        ], cwd=root, check=True)
    except subprocess.CalledProcessError as error:
        raise AvlError(f"Docker Compose exited with status {error.returncode}: {' '.join(error.cmd)}") from error
