"""Check exported AVL cases with the host Aerospace Toolbox."""

import json
import os
import sys
from collections.abc import Callable
from importlib import import_module
from math import isclose
from pathlib import Path

from aircraft_platform.pipeline.comparison import pole_plot_data
from aircraft_platform.pipeline.study import StudyResult, rank_passing_trials
from aircraft_platform.repositories.avl import AvlRunRepository
from aircraft_platform.repositories.results import RunResultsRepository
from aircraft_platform.solvers.avl.reports import AvlError, report_value
from aircraft_platform.solvers.matlab.models import StabilityCheck, StabilitySelection, ToolboxStability


class MatlabError(RuntimeError):
    pass


def read_toolbox_input(directory: Path) -> dict:
    """Recover a symmetric glide's operating point from the generated AVL case."""
    repository = AvlRunRepository(directory)
    case = repository.load_platform_case()
    if case is None:
        raise MatlabError(f"{directory}: run 'evaluate' or 'optimize' to generate the platform AVL inputs")

    ft, st, run, mass = case
    mass = mass.strip()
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
    apparent = repository.load_apparent_mass()
    density = report_value(run, "density")
    report_density = report_value(mass, "rho")
    if report_density <= 0:
        raise MatlabError("apparent-mass report requires a positive mass-file reference density")
    # APPSHO prints tensors multiplied by the density from the mass file (RHO0).
    density_ratio = density / report_density
    return {
        "area_m2": report_value(ft, "Sref") * unit**2,
        "chord_m": report_value(ft, "Cref") * unit,
        "span_m": report_value(ft, "Bref") * unit,
        "mass_kg": total_mass * mass_unit,
        "center_of_gravity_m": [coordinate * unit for coordinate in (x, y, z)],
        "inertia_diagonal_kg_m2": [value * mass_unit * unit**2 for value in inertia[:3]],
        "products_of_inertia_kg_m2": [value * mass_unit * unit**2 for value in inertia[3:]],
        "density_kg_m3": density,
        "apparent_mass_matrix_kg": [[value * density_ratio for value in row] for row in apparent.mass_matrix_kg],
        "apparent_inertia_matrix_kg_m2": [
            [value * density_ratio for value in row] for row in apparent.inertia_matrix_kg_m2
        ],
        "profile_drag_coefficient": report_value(run, "CDo"),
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
    results = RunResultsRepository(directory)
    study = results.find_study()
    baseline = study.baseline.evaluation if study is not None else results.load_evaluation()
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
                    avl = RunResultsRepository(path).load_evaluation()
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
            results.save_matlab_stability(selection)
            session.plot_poles(json.dumps(pole_plot_data(study, selection)), str(directory.resolve()), nargout=0)
        finally:
            session.quit()
    except (engine.EngineError, engine.MatlabExecutionError) as error:
        raise MatlabError(f"MATLAB stability check failed: {error}") from error

    return selection
