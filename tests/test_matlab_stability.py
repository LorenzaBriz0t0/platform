from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory
from unittest import TestCase

from aircraft_platform.pipeline.comparison import comparison_markdown
from aircraft_platform.pipeline.study import StudyResult, Trial
from aircraft_platform.solvers.avl.reports import read_evaluation
from aircraft_platform.solvers.matlab.stability import (
    StabilityCheck,
    ToolboxStability,
    confirm_ranked_trials,
    read_toolbox_input,
)


class ToolboxInputTests(TestCase):
    def test_converts_avl_reference_units_and_uses_stability_axis_derivatives(self):
        reference = Path(__file__).parent / "fixtures" / "bubble-dancer"
        with TemporaryDirectory() as directory:
            path = Path(directory)
            for report in ("forces.ft", "stability.st"):
                copyfile(reference / report, path / report)
            (path / "aircraft.mass").write_text(
                "Lunit = 0.0254 m\nMunit = 0.001 kg\nrho = 2.45\n900 3.4 0 0.5 10 20 30 0 -4 0\n"
            )
            (path / "aircraft.run").write_text("velocity = 5.64806\nelevation = 0.6\ndensity = 1.225\ngrav.acc. = 9.81\nCDo = 0.017\n")
            (path / "avl.stdout").write_text(
                "Apparent mass, inertia\n"
                "mxx mxy mxz | 0 0 0 |\nmyy myz = | 0.02 0 | kg\nmzz | 0.26 |\n"
                "Ixx -Ixy -Ixz | 0.18 0 -0.004 |\nIyy -Iyz = | 0.02 0 | kg-m^2\nIzz | 0.018 |\n"
            )
            data = read_toolbox_input(path)

        self.assertAlmostEqual(data["area_m2"], 0.64516)
        self.assertAlmostEqual(data["span_m"], 2.96164)
        self.assertAlmostEqual(data["center_of_gravity_m"][0], 0.08636)
        self.assertAlmostEqual(data["mass_kg"], 0.9)
        self.assertAlmostEqual(data["products_of_inertia_kg_m2"][1], -4 * 0.001 * 0.0254**2)
        self.assertAlmostEqual(data["angle_derivatives"][4][0], -0.90393)
        self.assertAlmostEqual(data["rate_derivatives"][4][1], -12.192474)
        self.assertEqual(data["pitch_deg"], 0.6)
        self.assertEqual(data["apparent_mass_matrix_kg"][1][1], 0.01)
        self.assertEqual(data["apparent_inertia_matrix_kg_m2"][0][2], -0.002)
        self.assertEqual(data["profile_drag_coefficient"], 0.017)

    def test_final_selection_skips_avl_failures_and_advances_after_matlab_rejection(self):
        fixture = Path(__file__).parent / "fixtures" / "bubble-dancer"
        avl = read_evaluation(fixture, {"CL": 0.7})
        trial = Trial(span_factor=1.0, taper_factor=1.0, span_m=3, wing_area_m2=0.65, directory=Path("stock"))
        trial.evaluation = avl
        best = trial.model_copy(deep=True, update={"directory": Path("best")})
        best.evaluation.forces.cd = 0.026
        next_best = trial.model_copy(deep=True, update={"directory": Path("next")})
        next_best.evaluation.forces.cd = 0.027
        unstable = trial.model_copy(deep=True, update={"directory": Path("unstable")})
        unstable.evaluation.forces.cd = 0.02
        unstable.evaluation.eigenvalues[0].real = 0.1
        study = StudyResult(baseline=trial, best=best, trials=[unstable, next_best, best, trial])
        toolbox = ToolboxStability(
            matlab_release="2026b", trim_airspeed_m_s=5.6, glide_angle_deg=-2,
            force_residual_n=(0, 0, 0), moment_residual_nm=(0, 0, 0), trim_passed=True,
            derivatives=avl.derivatives, a_matrix=[], state_order=["U", "V", "W", "P", "Q", "R", "Phi", "Theta"],
            eigenvalues=avl.eigenvalues,
        )
        checked = []

        def check(name, directory):
            checked.append(name)
            result = toolbox.model_copy(deep=True)
            if name == "best":
                result.eigenvalues[0].real = 0.1
            return StabilityCheck(candidate=name, directory=directory, toolbox=result)

        selection = confirm_ranked_trials(study, Path("study"), check)
        self.assertEqual(checked, ["stock", "best", "next"])
        self.assertEqual([result.passed for result in selection.checks], [False, True])
        self.assertEqual(selection.winner.candidate, "next")
        report = comparison_markdown(study, selection)
        self.assertIn("Líder da triagem no AVL `best`", report)
        self.assertIn("Vencedor confirmado pelos dois solvers **next**", report)
        self.assertIn("| `best` | Passou | Passou | -0.12205 | Passou | Passou | Falhou | 0.10000 |", report)

        def reject_all(name, directory):
            return StabilityCheck(candidate=name, directory=directory, error="toolbox could not evaluate the case")

        self.assertIsNone(confirm_ranked_trials(study, Path("study"), reject_all).winner)
