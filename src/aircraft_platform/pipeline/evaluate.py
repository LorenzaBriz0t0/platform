"""Evaluate a platform flight case with AVL."""

from math import atan2, degrees, hypot, sqrt
from pathlib import Path

from aircraft_platform.solvers.avl.export import EvaluationInput, write_avl_inputs, write_avl_run
from aircraft_platform.solvers.avl.reports import (
    AvlError,
    CandidateEvaluation,
    GlideTrim,
    TotalForces,
    read_evaluation,
    read_total_forces,
)
from aircraft_platform.solvers.avl.runner import run_avl, save_evaluation


_FORCE_TOLERANCE = 1e-4


def _glide_residual(forces: TotalForces, required_coefficient: float) -> float:
    return hypot(hypot(forces.cl, forces.cd) - required_coefficient, forces.side) / required_coefficient


def _trim_glide(inputs: EvaluationInput, directory: Path) -> tuple[float, float, float]:
    flight, mass = inputs.flight, inputs.aircraft.mass_properties
    if mass is None:
        raise ValueError("glide trim requires mass properties")
    if any(flight.angular_rates_rad_s.model_dump().values()) or any(
        value for name, value in flight.targets.items() if name != "CL"
    ):
        raise ValueError("straight glide requires zero rotation rates and zero moment targets")

    dynamic_pressure = 0.5 * flight.air_density_kg_m3 * flight.speed_m_s**2
    required = mass.mass_kg * flight.gravity_m_s2 / (dynamic_pressure * inputs.reference.area_m2)
    lift_target = required
    for attempt in range(1, 6):
        report = f"trim-{attempt}.ft"
        write_avl_run(inputs, directory, lift_target)
        run_avl(directory, "aircraft", apply_mass=True, trim_report=report)
        try:
            forces = read_total_forces(directory / report)
        except (OSError, ValueError) as error:
            raise AvlError(f"could not read glide trim report {directory / report}: {error}") from error
        if abs(forces.cl - lift_target) > 1e-4:
            raise AvlError("AVL could not reach the lift target for steady glide")
        if _glide_residual(forces, required) <= _FORCE_TOLERANCE and abs(forces.beta_deg) <= 1e-4:
            gamma_deg = -degrees(atan2(forces.cd, forces.cl))
            return lift_target, forces.alpha_deg + gamma_deg, required
        if forces.cd >= required:
            raise AvlError("drag alone exceeds the force required for steady glide at this speed")
        lift_target = sqrt((required - forces.cd) * (required + forces.cd))
    raise AvlError("AVL could not balance lift, drag, and weight at the requested glide speed")


def evaluate_case(
    inputs: EvaluationInput, directory: Path, *, replay_trim: bool = False
) -> CandidateEvaluation:
    write_avl_inputs(inputs, directory)
    targets = inputs.flight.targets
    if not replay_trim:
        targets["CL"], pitch_deg, required = _trim_glide(inputs, directory)
        write_avl_run(inputs, directory, targets["CL"], pitch_deg)

    run_avl(directory, "aircraft", apply_mass=True)
    result = read_evaluation(directory, targets)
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
    save_evaluation(directory, result)
    return result
