"""Evaluate a platform flight case with AVL."""

from pathlib import Path

from aircraft_platform.solvers.avl.export import EvaluationInput, write_avl_inputs
from aircraft_platform.solvers.avl.reports import CandidateEvaluation, read_evaluation
from aircraft_platform.solvers.avl.runner import run_avl, save_evaluation


def evaluate_case(inputs: EvaluationInput, directory: Path) -> CandidateEvaluation:
    write_avl_inputs(inputs, directory)
    run_avl(directory, "aircraft", apply_mass=True)
    result = read_evaluation(directory, inputs.flight.targets)
    save_evaluation(directory, result)
    return result
