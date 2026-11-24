from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory
from unittest import TestCase

from aircraft_platform.solvers.matlab.stability import read_toolbox_input


class ToolboxInputTests(TestCase):
    def test_converts_avl_reference_units_and_uses_stability_axis_derivatives(self):
        reference = Path(__file__).parent / "fixtures" / "bubble-dancer"
        with TemporaryDirectory() as directory:
            path = Path(directory)
            for report in ("forces.ft", "stability.st"):
                copyfile(reference / report, path / report)
            (path / "aircraft.mass").write_text(
                "Lunit = 0.0254 m\nMunit = 0.001 kg\n900 3.4 0 0.5 10 20 30 0 -4 0\n"
            )
            (path / "aircraft.run").write_text("velocity = 5.64806\ndensity = 1.225\ngrav.acc. = 9.81\n")
            data = read_toolbox_input(path)

        self.assertAlmostEqual(data["area_m2"], 0.64516)
        self.assertAlmostEqual(data["span_m"], 2.96164)
        self.assertAlmostEqual(data["center_of_gravity_m"][0], 0.08636)
        self.assertAlmostEqual(data["mass_kg"], 0.9)
        self.assertAlmostEqual(data["products_of_inertia_kg_m2"][1], -4 * 0.001 * 0.0254**2)
        self.assertAlmostEqual(data["angle_derivatives"][4][0], -0.90393)
        self.assertAlmostEqual(data["rate_derivatives"][4][1], -12.192474)
