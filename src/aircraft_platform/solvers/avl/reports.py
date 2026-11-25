"""Read the AVL text reports used for trim, performance, and stability."""

import re
from pathlib import Path

from pydantic import BaseModel, FiniteFloat, computed_field

from aircraft_platform.domain.entities import PositiveFiniteFloat


_NUMBER = r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[EeDd][+-]?\d+)?"
_TRIM_FIELDS = {"CL": "cl", "Cl": "roll", "Cm": "pitch", "Cn": "yaw"}


class AvlError(RuntimeError):
    pass


class TotalForces(BaseModel):
    cl: FiniteFloat
    cd: PositiveFiniteFloat
    roll: FiniteFloat
    pitch: FiniteFloat
    yaw: FiniteFloat
    alpha_deg: FiniteFloat
    beta_deg: FiniteFloat
    elevator_deg: FiniteFloat
    side: FiniteFloat = 0.0


class GlideTrim(BaseModel):
    airspeed_m_s: PositiveFiniteFloat
    flight_path_angle_deg: FiniteFloat
    pitch_deg: FiniteFloat
    force_residual_over_weight: FiniteFloat


class LevelTrim(BaseModel):
    airspeed_m_s: PositiveFiniteFloat
    flight_path_angle_deg: FiniteFloat
    pitch_deg: FiniteFloat
    force_residual_over_weight: FiniteFloat
    required_thrust_n: PositiveFiniteFloat


class StabilityDerivatives(BaseModel):
    cm_alpha: FiniteFloat
    cl_beta: FiniteFloat
    cn_beta: FiniteFloat


class Eigenvalue(BaseModel):
    real: FiniteFloat
    imag: FiniteFloat


class CandidateEvaluation(BaseModel):
    forces: TotalForces
    derivatives: StabilityDerivatives
    eigenvalues: list[Eigenvalue]
    trim_residuals: dict[str, float]
    glide_trim: GlideTrim | None = None
    stall_speed_status: str = "unevaluated"
    level_trim: LevelTrim | None = None

    @computed_field
    @property
    def lift_to_drag(self) -> float:
        return self.forces.cl / self.forces.cd

    @computed_field
    @property
    def largest_real_eigenvalue(self) -> float | None:
        return max((eigenvalue.real for eigenvalue in self.eigenvalues), default=None)

    @computed_field
    @property
    def static_stability_passed(self) -> bool:
        derivatives = self.derivatives
        return derivatives.cm_alpha < 0 and derivatives.cl_beta < 0 and derivatives.cn_beta > 0

    @computed_field
    @property
    def dynamic_stability_passed(self) -> bool | None:
        largest = self.largest_real_eigenvalue
        return largest < 0 if largest is not None else None


def _number(token: str) -> float:
    return float(token.replace("D", "E").replace("d", "e"))


def report_value(text: str, label: str) -> float:
    match = re.search(rf"(?<!\w){re.escape(label)}\s*=\s*({_NUMBER})(?![\w.])", text)
    if match is None:
        raise AvlError(f"AVL report is missing {label}")
    return _number(match[1])


def read_eigenvalues(text: str, case_index: int) -> list[Eigenvalue]:
    eigenvalues = []
    for line in text.splitlines():
        fields = line.split()
        if not fields or fields[0] != str(case_index):
            continue
        if len(fields) != 3:
            raise AvlError(f"invalid AVL eigenvalue row: {line}")
        eigenvalues.append(Eigenvalue(real=_number(fields[1]), imag=_number(fields[2])))
    if not eigenvalues:
        raise AvlError(f"AVL did not report eigenvalues for case {case_index}")
    return eigenvalues


def read_total_forces(path: Path) -> TotalForces:
    ft = path.read_text()
    return TotalForces(
        cl=report_value(ft, "CLtot"),
        cd=report_value(ft, "CDtot"),
        roll=report_value(ft, "Cltot"),
        pitch=report_value(ft, "Cmtot"),
        yaw=report_value(ft, "Cntot"),
        alpha_deg=report_value(ft, "Alpha"),
        beta_deg=report_value(ft, "Beta"),
        elevator_deg=report_value(ft, "elevator"),
        side=report_value(ft, "CYtot"),
    )


def read_evaluation(
    directory: Path, targets: dict[str, float], case_index: int = 1, *, compute_modes: bool = True
) -> CandidateEvaluation:
    try:
        st = (directory / "stability.st").read_text()
        forces = read_total_forces(directory / "forces.ft")
        residuals = {
            name: getattr(forces, _TRIM_FIELDS[name]) - target for name, target in targets.items()
        }
        if any(abs(residual) > 1e-4 for residual in residuals.values()):
            raise AvlError(f"AVL trim failed (coefficient residuals: {residuals})")

        return CandidateEvaluation(
            forces=forces,
            derivatives=StabilityDerivatives(
                cm_alpha=report_value(st, "Cma"),
                cl_beta=report_value(st, "Clb"),
                cn_beta=report_value(st, "Cnb"),
            ),
            eigenvalues=read_eigenvalues((directory / "modes.eig").read_text(), case_index) if compute_modes else [],
            trim_residuals=residuals,
        )
    except (OSError, ValueError) as error:
        raise AvlError(f"could not read AVL results in {directory}: {error}") from error
