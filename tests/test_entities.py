from copy import deepcopy
from math import inf, nan
from unittest import TestCase

from pydantic import ValidationError

from aircraft_platform.domain.entities import (
    Aircraft,
    AtmosphericConditions,
    FlightCondition,
    HorizontalTailType,
    VerticalTailType,
    WingType,
)


class DomainModelTests(TestCase):
    def setUp(self):
        self.wing = {
            "span": 4.0,
            "root_chord": 1.0,
            "tip_chord": 0.5,
            "sweep_angle": 0.0,
            "dihedral_angle": 0.0,
            "incidence_angle": 2.0,
            "airfoil_distribution": [
                {
                    "leading_edge_xyz_coordinates": (0, 0, 0),
                    "trailing_edge_xyz_coordinates": (1, 0, -0.035),
                    "chord_m": 1.0,
                    "incidence_deg": 2.0,
                    "airfoil_file_path": "root.dat",
                },
                {
                    "leading_edge_xyz_coordinates": (0, 2, 0),
                    "trailing_edge_xyz_coordinates": (0.5, 2, 0),
                    "chord_m": 0.5,
                    "incidence_deg": 0.0,
                    "airfoil_file_path": "tip.dat",
                },
            ],
            "geometric_reference_point": (0, 0, 0),
        }
        self.horizontal_tail = {
            "span": 1.0,
            "root_chord": 0.25,
            "tip_chord": 0.125,
            "sweep_angle": 0.0,
            "incidence_angle": 0.0,
            "airfoil_distribution": [
                {
                    "leading_edge_xyz_coordinates": (2, 0, 0),
                    "trailing_edge_xyz_coordinates": (2.25, 0, 0),
                    "chord_m": 0.25,
                    "incidence_deg": 0.0,
                    "airfoil_file_path": "tail.dat",
                },
                {
                    "leading_edge_xyz_coordinates": (2, 0.5, 0),
                    "trailing_edge_xyz_coordinates": (2.125, 0.5, 0),
                    "chord_m": 0.125,
                    "incidence_deg": 0.0,
                    "airfoil_file_path": "tail.dat",
                },
            ],
            "geometric_reference_point": (2, 0, 0),
        }
        self.vertical_tail = {
            "height": 0.5,
            "root_chord": 0.25,
            "tip_chord": 0.125,
            "sweep_angle": 0.0,
            "airfoil_distribution": [
                self.horizontal_tail["airfoil_distribution"][0],
                {
                    "leading_edge_xyz_coordinates": (2, 0, 0.5),
                    "trailing_edge_xyz_coordinates": (2.125, 0, 0.5),
                    "chord_m": 0.125,
                    "incidence_deg": 0.0,
                    "airfoil_file_path": "tail.dat",
                },
            ],
            "geometric_reference_point": (2, 0, 0),
        }

    def test_wing_derives_taper_and_twist(self):
        wing = WingType.model_validate(self.wing)
        self.assertEqual(wing.taper_ratio, 0.5)
        self.assertEqual(wing.twist_distribution_deg, [0.0, -2.0])
        self.assertEqual(wing.airfoil_distribution[0].airfoil_file_path, "root.dat")
        self.assertEqual(wing.model_dump(), self.wing)

    def test_existing_aircraft_constructor(self):
        aircraft = Aircraft(
            wing=WingType.model_validate(self.wing),
            horizontal_tail=HorizontalTailType.model_validate(self.horizontal_tail),
        )
        self.assertIsNone(aircraft.vertical_tail)
        self.assertEqual(aircraft.control_surfaces, [])
        self.assertEqual(Aircraft.model_validate_json(aircraft.model_dump_json()), aircraft)

    def test_wing_rejects_nonpositive_or_nonfinite_dimensions(self):
        for span in (0, -1, inf, nan):
            with self.subTest(span=span), self.assertRaises(ValidationError) as error:
                WingType.model_validate({**self.wing, "span": span})
            self.assertEqual(error.exception.errors()[0]["loc"], ("span",))

    def test_wing_rejects_invalid_sections(self):
        sections = self.wing["airfoil_distribution"]
        for invalid_sections in ([], sections[:1], sections[::-1], [sections[0], sections[0]]):
            with self.subTest(sections=invalid_sections), self.assertRaises(ValidationError):
                WingType.model_validate({**self.wing, "airfoil_distribution": invalid_sections})
        self.wing["airfoil_distribution"][1]["leading_edge_xyz_coordinates"] = (0, 2, nan)
        with self.assertRaises(ValidationError) as error:
            WingType.model_validate(self.wing)
        self.assertEqual(
            error.exception.errors()[0]["loc"],
            ("airfoil_distribution", 1, "leading_edge_xyz_coordinates", 2),
        )

    def test_vertical_tail_requires_sections_to_run_upward(self):
        self.vertical_tail["airfoil_distribution"] = self.horizontal_tail["airfoil_distribution"]
        with self.assertRaisesRegex(ValidationError, "increase in z"):
            VerticalTailType.model_validate(self.vertical_tail)

    def test_complete_aircraft_round_trips(self):
        data = {
            "wing": self.wing,
            "horizontal_tail": self.horizontal_tail,
            "vertical_tail": self.vertical_tail,
            "fuselage": {
                "length_m": 3.0,
                "max_height_m": 0.3,
                "cross_sections": [
                    {"station_m": 0, "width_m": 0, "height_m": 0},
                    {"station_m": 1, "width_m": 0.2, "height_m": 0.3},
                    {"station_m": 3, "width_m": 0, "height_m": 0},
                ],
                "geometric_reference_point": (-1, 0, 0),
            },
            "control_surfaces": [
                {
                    "kind": "rudder",
                    "surface": "vertical_tail",
                    "span_start_fraction": 0.1,
                    "span_end_fraction": 1.0,
                    "hinge_chord_fraction": 0.7,
                },
            ],
            "mass_properties": {
                "mass_kg": 1.5,
                "center_of_gravity": (0.25, 0, 0),
                "ixx_kg_m2": 0.3,
                "iyy_kg_m2": 0.2,
                "izz_kg_m2": 0.5,
                "ixy_kg_m2": 0,
                "ixz_kg_m2": -0.01,
                "iyz_kg_m2": 0,
            },
        }
        aircraft = Aircraft.model_validate(data)
        self.assertEqual(Aircraft.model_validate_json(aircraft.model_dump_json()), aircraft)

        invalid_fuselage = deepcopy(data)
        invalid_fuselage["fuselage"]["length_m"] = 2
        with self.assertRaisesRegex(ValidationError, "within the fuselage length"):
            Aircraft.model_validate(invalid_fuselage)

        invalid_control = deepcopy(data)
        invalid_control["control_surfaces"][0]["span_end_fraction"] = 0.1
        with self.assertRaisesRegex(ValidationError, "must be greater than span_start_fraction"):
            Aircraft.model_validate(invalid_control)

    def test_flight_condition_and_atmosphere_validate_physical_values(self):
        flight = {
            "altitude_m": -20,
            "velocity_m_s": 10,
            "alpha_deg": 2,
            "beta_deg": -1,
            "mach": 0.03,
            "reynolds": 250_000,
        }
        atmosphere = {
            "temperature_k": 288.15,
            "pressure_pa": 101_325,
            "density_kg_m3": 1.225,
            "dynamic_viscosity_pa_s": 1.8e-5,
            "speed_of_sound_m_s": 340.3,
        }
        self.assertEqual(FlightCondition.model_validate(flight).altitude_m, -20)
        self.assertEqual(AtmosphericConditions.model_validate(atmosphere).density_kg_m3, 1.225)
        with self.assertRaises(ValidationError):
            FlightCondition.model_validate({**flight, "mach": -0.03})
        with self.assertRaises(ValidationError):
            AtmosphericConditions.model_validate({**atmosphere, "density_kg_m3": inf})
