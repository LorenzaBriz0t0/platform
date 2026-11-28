"""Read the AVL text reports used for trim, performance, and stability."""

import re
from pathlib import Path

from pydantic import BaseModel, FiniteFloat, computed_field

from aircraft_platform.domain.entities import Coordinates, PositiveFiniteFloat


_NUMBER = r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[EeDd][+-]?\d+)?"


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


class ApparentMassProperties(BaseModel):
    mass_matrix_kg: tuple[Coordinates, Coordinates, Coordinates]
    inertia_matrix_kg_m2: tuple[Coordinates, Coordinates, Coordinates]


def parse_apparent_mass(text: str) -> ApparentMassProperties:
    """Read APPSHO's SI tensors, including its already-signed off-diagonal entries."""
    _, marker, block = text.partition("Apparent mass, inertia")
    if not marker:
        raise AvlError("AVL log is missing apparent mass and inertia; rerun the AVL evaluation")
    rows = [line for line in block.splitlines() if "|" in line][:6]
    if len(rows) != 6 or "kg" not in rows[1] or "kg-m^2" not in rows[4]:
        raise AvlError("expected APPSHO mass in kg and inertia in kg-m^2")

    def tensor(lines: list[str]) -> tuple:
        values = [[_number(token) for token in line.split("|")[1].split()] for line in lines]
        if [len(row) for row in values] != [3, 2, 1]:
            raise AvlError("incomplete AVL apparent-mass tensor")
        (xx, xy, xz), (yy, yz), (zz,) = values
        if min(xx, yy, zz) < 0:
            raise AvlError("negative apparent-mass or apparent-inertia diagonal")
        return ((xx, xy, xz), (xy, yy, yz), (xz, yz, zz))

    return ApparentMassProperties(mass_matrix_kg=tensor(rows[:3]), inertia_matrix_kg_m2=tensor(rows[3:]))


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


def parse_total_forces(ft: str) -> TotalForces:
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


def read_total_forces(path: Path) -> TotalForces:
    from aircraft_platform.repositories.avl import AvlRunRepository

    return AvlRunRepository(path.parent).load_forces(path.name)


def read_evaluation(
    directory: Path, targets: dict[str, float], case_index: int = 1, *, compute_modes: bool = True
) -> CandidateEvaluation:
    from aircraft_platform.repositories.avl import AvlRunRepository

    return AvlRunRepository(directory).load_evaluation(targets, case_index, compute_modes=compute_modes)
