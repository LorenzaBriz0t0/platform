import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from pydantic import ValidationError

from aircraft_platform.geometry.factories import resize_wing, surface_dimensions
from aircraft_platform.geometry.validate_geometry_repository import evaluate_geometry, load_wing, wing_dimensions


BUBBLE_DANCER = Path(__file__).resolve().parents[1] / "examples" / "bubble-dancer" / "bd.geom.txt"


class GeometryRepositoryTests(TestCase):
    def setUp(self):
        self.geometry = {
            "surfaces": [{
                "name": "wing",
                "mirror_about_centerline": True,
                "sections": [
                    {"leading_edge_xyz_m": [0, 0, 0], "chord_m": 1.0,
                     "incidence_deg": 0, "airfoil_file": "root.dat"},
                    {"leading_edge_xyz_m": [0, 2, 0], "chord_m": 0.5,
                     "incidence_deg": 0, "airfoil_file": "tip.dat"},
                ],
            }]
        }

    def load_geometry(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "wing.geom.txt"
            path.write_text(json.dumps(self.geometry), encoding="utf-8")
            return load_wing(path)

    def test_loads_and_measures_symmetric_trapezoid(self):
        wing = self.load_geometry()
        self.assertEqual(wing_dimensions(wing), (4.0, 3.0))
        dimensions = surface_dimensions(wing)
        self.assertAlmostEqual(dimensions.mean_aerodynamic_chord_m, 7 / 9)
        self.assertAlmostEqual(dimensions.aspect_ratio, 16 / 3)
        self.assertEqual(wing.airfoil_distribution[1].airfoil.file_path, "tip.dat")
        self.assertEqual(wing.airfoil_distribution[1].trailing_edge_xyz_coordinates, (0.5, 2, 0))

    def test_rejects_nonpositive_chord(self):
        self.geometry["surfaces"][0]["sections"][1]["chord_m"] = 0
        with self.assertRaisesRegex(ValidationError, "chord_m"):
            self.load_geometry()

    def test_rejects_out_of_order_sections(self):
        sections = self.geometry["surfaces"][0]["sections"]
        sections.append({**sections[-1], "leading_edge_xyz_m": [0, 1, 0]})
        with self.assertRaisesRegex(ValidationError, "increase in y"):
            self.load_geometry()

    def test_bubble_dancer_controls_and_body_are_loaded(self):
        result = evaluate_geometry(BUBBLE_DANCER)
        self.assertEqual(result.issues, [])
        aircraft = result.aircraft
        self.assertIsNotNone(aircraft)
        self.assertEqual([control.kind for control in aircraft.control_surfaces], ["elevator", "rudder"])
        self.assertEqual(aircraft.fuselage.profile_file, "fuseBD.dat")
        self.assertIsNone(aircraft.vertical_tail.airfoil_distribution[0].airfoil)
        self.assertAlmostEqual(result.dimensions["vertical_tail"].projected_extent_m, 0.3556)

    def test_resizing_preserves_area_and_scales_taper(self):
        stock = load_wing(BUBBLE_DANCER)
        variant = resize_wing(stock, 1.05, 0.9)
        self.assertAlmostEqual(variant.span, 1.05 * stock.span)
        self.assertAlmostEqual(variant.taper_ratio, 0.9 * stock.taper_ratio)
        self.assertAlmostEqual(wing_dimensions(variant)[1], wing_dimensions(stock)[1])
        self.assertEqual(resize_wing(stock, 1.0), stock)
