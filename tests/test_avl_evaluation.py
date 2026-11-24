import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, skipUnless

from aircraft_platform.pipeline.evaluate import evaluate_case
from aircraft_platform.solvers.avl.export import load_case
from aircraft_platform.solvers.avl.runner import evaluate_native


CASE = Path(__file__).resolve().parents[1] / "examples" / "bubble-dancer" / "bd.flightcase.txt"


@skipUnless(os.environ.get("AVL_SAMPLE_DIR"), "requires the Compose AVL service")
class AvlEvaluationTests(TestCase):
    def test_exported_bubble_dancer_matches_the_native_run(self):
        with TemporaryDirectory() as directory:
            native = evaluate_native(Path(directory) / "native")
            exported = evaluate_case(load_case(CASE), Path(directory) / "exported")

        for coefficient in ("cl", "cd", "pitch"):
            self.assertAlmostEqual(
                getattr(exported.forces, coefficient), getattr(native.forces, coefficient), delta=1e-4
            )
        self.assertTrue(exported.static_stability_passed)
        self.assertTrue(exported.dynamic_stability_passed)
