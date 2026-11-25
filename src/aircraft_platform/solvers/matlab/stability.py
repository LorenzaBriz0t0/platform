"""Check exported AVL cases with the host Aerospace Toolbox."""

import json
import os
import sys
from collections.abc import Callable
from importlib import import_module
from math import isclose
from pathlib import Path

from pydantic import BaseModel, Field, FiniteFloat, computed_field

from aircraft_platform.domain.entities import Coordinates, PositiveFiniteFloat
from aircraft_platform.pipeline.study import StudyResult, Trial, rank_passing_trials
from aircraft_platform.solvers.avl.reports import (
    AvlError,
    CandidateEvaluation,
    Eigenvalue,
    StabilityDerivatives,
    report_value,
)


class MatlabError(RuntimeError):
    pass


class ToolboxStability(BaseModel):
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


def read_toolbox_input(directory: Path) -> dict:
    """Recover a symmetric glide's operating point from the generated AVL case."""
    if not (directory / "aircraft.mass").is_file():
        raise MatlabError(f"{directory}: run 'evaluate' or 'optimize' to generate the platform AVL inputs")

    ft = (directory / "forces.ft").read_text()
    st = (directory / "stability.st").read_text()
    run = (directory / "aircraft.run").read_text()
    mass = (directory / "aircraft.mass").read_text().strip()
    if "X fwd, Z down" not in ft:
        raise MatlabError("the MATLAB stability check requires AVL's standard force and moment axes")
    if any(abs(report_value(ft, field)) > 1e-4 for field in ("Beta", "pb/2V", "qc/2V", "rb/2V", "CYtot")):
        raise MatlabError("the MATLAB stability check requires straight symmetric flight")

    unit = report_value(mass, "Lunit")
    mass_unit = report_value(mass, "Munit")
    total_mass, x, y, z, *inertia = map(float, mass.splitlines()[-1].split())
    if len(inertia) != 6:
        raise MatlabError("expected one aggregate mass and inertia row from the platform exporter")
    if not all(
        isclose(coordinate, report_value(ft, field), rel_tol=1e-4, abs_tol=1e-8)
        for coordinate, field in zip((x, y, z), ("Xref", "Yref", "Zref"))
    ):
        raise MatlabError("AVL aerodynamic moments must be reported about the center of gravity")

    coefficients = ("CD", "CY", "CL", "Cl", "Cm", "Cn")
    totals = ("CDtot", "CYtot", "CLtot", "Cl'tot", "Cmtot", "Cn'tot")
    return {
        "area_m2": report_value(ft, "Sref") * unit**2,
        "chord_m": report_value(ft, "Cref") * unit,
        "span_m": report_value(ft, "Bref") * unit,
        "mass_kg": total_mass * mass_unit,
        "center_of_gravity_m": [coordinate * unit for coordinate in (x, y, z)],
        "inertia_diagonal_kg_m2": [value * mass_unit * unit**2 for value in inertia[:3]],
        "products_of_inertia_kg_m2": [value * mass_unit * unit**2 for value in inertia[3:]],
        "density_kg_m3": report_value(run, "density"),
        "gravity_m_s2": report_value(run, "grav.acc."),
        "avl_airspeed_m_s": report_value(run, "velocity"),
        "pitch_deg": report_value(run, "elevation"),
        "alpha_deg": report_value(ft, "Alpha"),
        "coefficients": [report_value(ft, field) for field in totals],
        "angle_derivatives": [[report_value(st, coefficient + axis) for axis in "ab"] for coefficient in coefficients],
        "rate_derivatives": [[report_value(st, coefficient + axis) for axis in "pqr"] for coefficient in coefficients],
    }


def _engine_module(matlab_root: Path | None):
    root = matlab_root or os.environ.get("MATLAB_ROOT")
    if root is None:
        installations = sorted(Path("/Applications").glob("MATLAB_R*.app"), reverse=True)
        root = next(iter(installations), None)
    if root is not None:
        bundle = Path(root) / "extern" / "engines" / "python" / "dist"
        if bundle.is_dir() and str(bundle) not in sys.path:
            sys.path.insert(0, str(bundle))
    try:
        return import_module("matlab.engine")
    except ImportError as error:
        raise MatlabError("MATLAB Engine is unavailable; run this command on the host with --matlab-root") from error


def confirm_ranked_trials(
    study: StudyResult, directory: Path, check: Callable[[str, Path], StabilityCheck]
) -> StabilitySelection:
    stock = check("stock", directory / study.baseline.directory.name)
    checks = []
    for trial in rank_passing_trials(study.trials):
        path = directory / trial.directory.name
        result = stock if path == stock.directory else check(trial.directory.name, path)
        checks.append(result)
        if result.passed:
            return StabilitySelection(stock=stock, checks=checks, winner=result)
    return StabilitySelection(stock=stock, checks=checks)


def check_candidates(directory: Path, matlab_root: Path | None = None) -> StabilitySelection:
    comparison = directory / "comparison.json"
    study = StudyResult.model_validate_json(comparison.read_text()) if comparison.is_file() else None
    baseline = study.baseline.evaluation if study is not None else CandidateEvaluation.model_validate_json(
        (directory / "evaluation.json").read_text()
    )
    if baseline is not None and baseline.level_trim is not None:
        raise MatlabError("MATLAB stability requires a steady glide; level-flight thrust dynamics are not modeled")
    if baseline is None or baseline.glide_trim is None:
        raise MatlabError("rerun the case or study to generate a balanced glide at the configured airspeed")

    engine = _engine_module(matlab_root)
    try:
        session = engine.start_matlab("-nodesktop -nosplash")
        try:
            session.addpath(str(Path(__file__).resolve().parent), nargout=0)

            def check(name: str, path: Path) -> StabilityCheck:
                result = StabilityCheck(candidate=name, directory=path)
                try:
                    avl = CandidateEvaluation.model_validate_json((path / "evaluation.json").read_text())
                    data = read_toolbox_input(path)
                    if avl.glide_trim is None or not (
                        isclose(data["avl_airspeed_m_s"], avl.glide_trim.airspeed_m_s)
                        and isclose(data["pitch_deg"], avl.glide_trim.pitch_deg, abs_tol=1e-8)
                    ):
                        raise MatlabError("AVL inputs do not match the saved balanced glide")
                    result.avl_airspeed_m_s = avl.glide_trim.airspeed_m_s
                    result.avl_largest_real_eigenvalue = avl.largest_real_eigenvalue
                    result.lift_to_drag = avl.lift_to_drag
                    result.toolbox = ToolboxStability.model_validate_json(
                        session.check_stability(json.dumps(data))
                    )
                except (AvlError, MatlabError, OSError, ValueError, engine.MatlabExecutionError) as error:
                    result.error = str(error)
                return result

            if study is None:
                result = check("candidate", directory)
                passed_avl = baseline.static_stability_passed and baseline.dynamic_stability_passed
                selection = StabilitySelection(
                    checks=[result], winner=result if passed_avl and result.passed else None
                )
            else:
                selection = confirm_ranked_trials(study, directory, check)
        finally:
            session.quit()
    except (engine.EngineError, engine.MatlabExecutionError) as error:
        raise MatlabError(f"MATLAB stability check failed: {error}") from error

    (directory / "matlab-stability.json").write_text(selection.model_dump_json(indent=2) + "\n")
    return selection
