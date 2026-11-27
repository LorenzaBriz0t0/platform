"""Evaluate a platform flight case with AVL."""

from math import atan2, degrees, hypot, sqrt
from pathlib import Path
from typing import Literal

from aircraft_platform.repositories.avl import AvlRunRepository
from aircraft_platform.repositories.results import RunResultsRepository
from aircraft_platform.solvers.avl.export import EvaluationInput
from aircraft_platform.solvers.avl.reports import (
    AvlError,
    CandidateEvaluation,
    GlideTrim,
    LevelTrim,
    TotalForces,
)
from aircraft_platform.solvers.avl.runner import run_avl


_FORCE_TOLERANCE = 1e-4
TrimMode = Literal["glide", "level"]


def _glide_residual(forces: TotalForces, required_coefficient: float) -> float:
    return hypot(hypot(forces.cl, forces.cd) - required_coefficient, forces.side) / required_coefficient


def _straight_trim_reference(inputs: EvaluationInput) -> tuple[float, float]:
    flight, mass = inputs.flight, inputs.aircraft.mass_properties
    if mass is None:
        raise ValueError("trim requires mass properties")
    if any(flight.angular_rates_rad_s.model_dump().values()) or any(
        value for name, value in flight.targets.items() if name != "CL"
    ):
        raise ValueError("straight flight requires zero rotation rates and zero moment targets")

    dynamic_pressure = 0.5 * flight.air_density_kg_m3 * flight.speed_m_s**2
    force_scale = dynamic_pressure * inputs.reference.area_m2
    return mass.mass_kg * flight.gravity_m_s2 / force_scale, force_scale


def _run_trim_pass(
    inputs: EvaluationInput, repository: AvlRunRepository, lift_target: float, report: str,
) -> TotalForces:
    directory = repository.directory
    repository.write_run(inputs, lift_target)
    run_avl(directory, "aircraft", apply_mass=True, trim_report=report)
    try:
        forces = repository.load_forces(report)
    except (OSError, ValueError) as error:
        raise AvlError(f"could not read trim report {directory / report}: {error}") from error
    if abs(forces.cl - lift_target) > _FORCE_TOLERANCE:
        raise AvlError("AVL could not reach the lift target")
    return forces


def _trim_glide(inputs: EvaluationInput, repository: AvlRunRepository, required: float) -> tuple[float, float]:
    lift_target = required
    for attempt in range(1, 6):
        forces = _run_trim_pass(inputs, repository, lift_target, f"trim-{attempt}.ft")
        if _glide_residual(forces, required) <= _FORCE_TOLERANCE and abs(forces.beta_deg) <= 1e-4:
            gamma_deg = -degrees(atan2(forces.cd, forces.cl))
            return lift_target, forces.alpha_deg + gamma_deg
        if forces.cd >= required:
            raise AvlError("drag alone exceeds the force required for steady glide at this speed")
        lift_target = sqrt((required - forces.cd) * (required + forces.cd))
    raise AvlError("AVL could not balance lift, drag, and weight at the requested glide speed")


def _evaluate_level(inputs: EvaluationInput, repository: AvlRunRepository) -> CandidateEvaluation:
    lift_target, force_scale = _straight_trim_reference(inputs)
    trim = _run_trim_pass(inputs, repository, lift_target, "trim-level.ft")
    pitch_deg = trim.alpha_deg
    repository.write_run(inputs, lift_target, pitch_deg)
    run_avl(repository.directory, "aircraft", apply_mass=True, compute_modes=False)
    targets = {**inputs.flight.targets, "CL": lift_target}
    result = repository.load_evaluation(targets, compute_modes=False)

    forces = result.forces
    # Ideal thrust along the flight path cancels drag and adds no moment about the CG.
    residual = hypot(forces.cl - lift_target, forces.side) / lift_target
    gamma_deg = pitch_deg - forces.alpha_deg
    if residual > _FORCE_TOLERANCE or abs(forces.beta_deg) > 1e-4 or abs(gamma_deg) > 1e-4:
        raise AvlError("the final AVL solution did not reproduce straight and level equilibrium")
    result.level_trim = LevelTrim(
        airspeed_m_s=inputs.flight.speed_m_s,
        flight_path_angle_deg=gamma_deg,
        pitch_deg=pitch_deg,
        force_residual_over_weight=residual,
        required_thrust_n=forces.cd * force_scale,
    )
    return result


def evaluate_case(
    inputs: EvaluationInput, directory: Path, *, trim_mode: TrimMode = "glide", replay_trim: bool = False
) -> CandidateEvaluation:
    if trim_mode not in ("glide", "level"):
        raise ValueError(f"unknown trim mode: {trim_mode}")
    if trim_mode == "level" and replay_trim:
        raise ValueError("level trim cannot replay coefficient targets")
    repository = AvlRunRepository(directory)
    results = RunResultsRepository(directory)
    repository.write_inputs(inputs)
    if trim_mode == "level":
        result = _evaluate_level(inputs, repository)
        results.save_evaluation(result)
        return result

    targets = inputs.flight.targets
    if not replay_trim:
        required, _ = _straight_trim_reference(inputs)
        targets["CL"], pitch_deg = _trim_glide(inputs, repository, required)
        repository.write_run(inputs, targets["CL"], pitch_deg)

    run_avl(directory, "aircraft", apply_mass=True)
    result = repository.load_evaluation(targets)
    if not replay_trim:
        forces = result.forces
        residual = _glide_residual(forces, required)
        gamma_deg = pitch_deg - forces.alpha_deg
        if residual > _FORCE_TOLERANCE or abs(forces.beta_deg) > 1e-4:
            raise AvlError("the final AVL solution did not reproduce the balanced glide")
        result.glide_trim = GlideTrim(
            airspeed_m_s=inputs.flight.speed_m_s,
            flight_path_angle_deg=gamma_deg,
            pitch_deg=pitch_deg,
            force_residual_over_weight=residual,
        )
    results.save_evaluation(result)
    return result
