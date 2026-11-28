"""Result contracts for the Aerospace Toolbox stability check."""

from pathlib import Path

from pydantic import BaseModel, Field, FiniteFloat, computed_field

from aircraft_platform.domain.entities import Coordinates, PositiveFiniteFloat
from aircraft_platform.solvers.avl.reports import Eigenvalue, StabilityDerivatives


class ToolboxStability(BaseModel):
    dynamics_model: str = "rigid-body-legacy"
    apparent_mass_matrix_body_kg: list[list[FiniteFloat]] | None = None
    apparent_inertia_matrix_body_kg_m2: list[list[FiniteFloat]] | None = None
    effective_cy_beta: FiniteFloat | None = None
    matlab_release: str
    trim_airspeed_m_s: PositiveFiniteFloat
    glide_angle_deg: FiniteFloat
    force_residual_n: Coordinates
    moment_residual_nm: Coordinates
    trim_passed: bool
    derivatives: StabilityDerivatives
    a_matrix: list[list[FiniteFloat]]
    state_order: list[str] = Field(min_length=8, max_length=8)
    eigenvalues: list[Eigenvalue] = Field(min_length=8, max_length=8)

    @computed_field
    @property
    def static_stability_passed(self) -> bool:
        derivatives = self.derivatives
        return derivatives.cm_alpha < 0 and derivatives.cl_beta < 0 and derivatives.cn_beta > 0

    @computed_field
    @property
    def largest_real_eigenvalue(self) -> float:
        return max(eigenvalue.real for eigenvalue in self.eigenvalues)

    @computed_field
    @property
    def dynamic_stability_passed(self) -> bool:
        return self.trim_passed and self.largest_real_eigenvalue < 0


class StabilityCheck(BaseModel):
    candidate: str
    directory: Path
    avl_airspeed_m_s: PositiveFiniteFloat | None = None
    avl_largest_real_eigenvalue: FiniteFloat | None = None
    lift_to_drag: FiniteFloat | None = None
    toolbox: ToolboxStability | None = None
    error: str | None = None

    @computed_field
    @property
    def passed(self) -> bool:
        return (
            self.toolbox is not None
            and self.toolbox.static_stability_passed
            and self.toolbox.dynamic_stability_passed
        )


class StabilitySelection(BaseModel):
    stock: StabilityCheck | None = None
    checks: list[StabilityCheck]
    winner: StabilityCheck | None = None
