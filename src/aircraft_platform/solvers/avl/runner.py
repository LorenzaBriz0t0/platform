"""Run the interactive AVL executable in an isolated working directory."""

import os
import shutil
import subprocess
from pathlib import Path

from aircraft_platform.repositories.avl import AvlRunRepository, bundled_samples
from aircraft_platform.repositories.results import RunResultsRepository
from aircraft_platform.solvers.avl.reports import AvlError, CandidateEvaluation


def run_avl(
    directory: Path, stem: str, *, apply_mass: bool = False, trim_report: str | None = None,
    compute_modes: bool = True,
) -> None:
    commands = [f"LOAD {stem}.avl", f"MASS {stem}.mass", f"CASE {stem}.run"]
    if apply_mass:
        commands.extend(["MSET", "1"])
    commands.extend(["OPER", "1", "X", "FT", trim_report or "forces.ft"])
    if trim_report is None:
        commands.extend(["ST", "stability.st"])
    commands.append("")
    if trim_report is None and compute_modes:
        commands.extend(["MODE", "1", "N", "S", "state-matrix.txt", "W", "modes.eig", ""])
    commands.extend(["QUIT", ""])

    argv = [os.environ.get("AVL_BIN", "avl")]
    if shutil.which("xvfb-run"):
        argv = ["xvfb-run", "-a", *argv]

    name = Path(trim_report).stem if trim_report else "avl"
    stdout_path, stderr_path = directory / f"{name}.stdout", directory / f"{name}.stderr"
    try:
        with stdout_path.open("w") as stdout, stderr_path.open("w") as stderr:
            process = subprocess.run(
                argv, cwd=directory, input="\n".join(commands), stdout=stdout, stderr=stderr,
                text=True, timeout=60,
            )
    except (OSError, subprocess.TimeoutExpired) as error:
        raise AvlError(f"could not run AVL; see {stdout_path}: {error}") from error
    if process.returncode:
        raise AvlError(f"AVL exited with code {process.returncode}; see {stderr_path}")


def save_evaluation(directory: Path, result: CandidateEvaluation) -> None:
    RunResultsRepository(directory).save_evaluation(result)


def evaluate_native(directory: Path) -> CandidateEvaluation:
    """Replay the bundled Bubble Dancer case with its published mass and trim."""
    repository = AvlRunRepository(directory)
    repository.stage_native_case()
    run_avl(directory, "bd")
    result = repository.load_evaluation({"CL": 0.7, "Cl": 0.0, "Cm": 0.0, "Cn": 0.0})
    RunResultsRepository(directory).save_evaluation(result)
    return result
