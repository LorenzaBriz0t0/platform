import os
from math import hypot
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, skipUnless

from aircraft_platform.pipeline.evaluate import evaluate_case
from aircraft_platform.pipeline.optimize import optimize
from aircraft_platform.pipeline.study import SearchSettings, sweep
from aircraft_platform.solvers.avl.export import load_case
from aircraft_platform.solvers.avl.runner import evaluate_native


CASE = Path(__file__).resolve().parents[1] / "examples" / "bubble-dancer" / "bd.flightcase.txt"


@skipUnless(os.environ.get("AVL_SAMPLE_DIR"), "requires the Compose AVL service")
class AvlEvaluationTests(TestCase):
    def test_straight_level_trim_balances_weight_and_reports_required_thrust(self):
        inputs = load_case(CASE)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "level"
            result = evaluate_case(inputs, path, trim_mode="level")
            self.assertFalse((path / "modes.eig").exists())

        trim = result.level_trim
        self.assertIsNotNone(trim)
        self.assertIsNone(result.glide_trim)
        self.assertEqual(trim.airspeed_m_s, inputs.flight.speed_m_s)
        self.assertAlmostEqual(trim.flight_path_angle_deg, 0.0, delta=1e-4)
        force_scale = 0.5 * inputs.flight.air_density_kg_m3 * trim.airspeed_m_s**2 * inputs.reference.area_m2
        weight = inputs.aircraft.mass_properties.mass_kg * inputs.flight.gravity_m_s2
        self.assertAlmostEqual(force_scale * result.forces.cl / weight, 1.0, delta=1e-4)
        self.assertAlmostEqual(trim.required_thrust_n, force_scale * result.forces.cd)
        self.assertLessEqual(trim.force_residual_over_weight, 1e-4)
        for moment in (result.forces.roll, result.forces.pitch, result.forces.yaw):
            self.assertAlmostEqual(moment, 0.0, delta=1e-4)
        self.assertIsNone(result.dynamic_stability_passed)

    def test_exported_bubble_dancer_matches_the_native_run(self):
        with TemporaryDirectory() as directory:
            native = evaluate_native(Path(directory) / "native")
            exported = evaluate_case(load_case(CASE), Path(directory) / "exported", replay_trim=True)

        for coefficient in ("cl", "cd", "pitch"):
            self.assertAlmostEqual(
                getattr(exported.forces, coefficient), getattr(native.forces, coefficient), delta=1e-4
            )
        self.assertTrue(exported.static_stability_passed)
        self.assertTrue(exported.dynamic_stability_passed)

    def test_sweep_preserves_wing_area_and_stock_result(self):
        inputs = load_case(CASE)
        with TemporaryDirectory() as directory:
            stock = evaluate_case(inputs, Path(directory) / "stock")
            study = sweep(inputs, Path(directory) / "sweep")

        self.assertEqual([trial.span_factor for trial in study.trials], [0.95, 1.0, 1.05])
        self.assertEqual(study.baseline.evaluation, stock)
        dynamic_pressure = 0.5 * inputs.flight.air_density_kg_m3 * inputs.flight.speed_m_s**2
        weight = inputs.aircraft.mass_properties.mass_kg * inputs.flight.gravity_m_s2
        for trial in study.trials:
            self.assertIsNotNone(trial.evaluation)
            self.assertAlmostEqual(trial.wing_area_m2, study.baseline.wing_area_m2)
            result = trial.evaluation
            self.assertEqual(result.glide_trim.airspeed_m_s, inputs.flight.speed_m_s)
            force = dynamic_pressure * inputs.reference.area_m2 * hypot(result.forces.cl, result.forces.cd)
            self.assertAlmostEqual(force / weight, 1.0, delta=1e-4)

    def test_optimization_seeds_stock_and_ranks_passing_models_by_lift_to_drag(self):
        inputs = load_case(CASE)
        with TemporaryDirectory() as directory:
            study = optimize(inputs, Path(directory) / "search", SearchSettings(generations=1))

        self.assertEqual(study.trials[0], study.baseline)
        self.assertEqual((study.baseline.span_factor, study.baseline.taper_factor), (1.0, 1.0))
        self.assertGreater(len(study.trials), 3)
        self.assertLessEqual(len(study.trials), 20)
        passing_scores = [trial.evaluation.lift_to_drag for trial in study.trials if trial.passed]
        self.assertEqual(study.best.evaluation.lift_to_drag, max(passing_scores))
        self.assertTrue(all(abs(trial.wing_area_m2 - study.baseline.wing_area_m2) < 1e-12 for trial in study.trials))
