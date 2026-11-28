from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from aircraft_platform.geometry.factories import resize_wing
from aircraft_platform.pipeline.comparison import comparison_markdown, pole_plot_data
from aircraft_platform.pipeline.study_models import StudyResult, Trial
from aircraft_platform.repositories.avl import AvlRunRepository
from aircraft_platform.repositories.geometry import GeometryRepository
from aircraft_platform.solvers.avl.reports import read_evaluation
from aircraft_platform.solvers.matlab.models import StabilityCheck, StabilitySelection, ToolboxStability


class ComparisonReportTests(TestCase):
    def setUp(self):
        root = Path(__file__).resolve().parents[1]
        evaluation = read_evaluation(root / "tests/fixtures/bubble-dancer", {"CL": 0.7})
        wing = GeometryRepository().load_aircraft(root / "examples/bubble-dancer/bd.geom.txt").wing
        self.stock = Trial(
            span_factor=1, taper_factor=1, span_m=wing.span, wing_area_m2=0.6509261175,
            directory=Path("stock"), evaluation=evaluation, wing_geometry=wing,
        )
        self.winner = self.stock.model_copy(deep=True, update={
            "directory": Path("winner"), "span_factor": 1.05, "taper_factor": 0.9,
            "span_m": wing.span * 1.05, "wing_geometry": resize_wing(wing, 1.05, 0.9),
        })
        self.winner.evaluation.forces.cd /= 1.1
        leader = self.stock.model_copy(deep=True, update={"directory": Path("avl-leader")})
        leader.evaluation.forces.cd /= 1.2
        self.study = StudyResult(
            baseline=self.stock, best=leader, trials=[self.stock, leader, self.winner],
        )
        toolbox = ToolboxStability(
            matlab_release="2026b", trim_airspeed_m_s=5.6, glide_angle_deg=-2,
            force_residual_n=(0, 0, 0), moment_residual_nm=(0, 0, 0), trim_passed=True,
            derivatives=evaluation.derivatives, a_matrix=[],
            state_order=["U", "V", "W", "P", "Q", "R", "Phi", "Theta"],
            eigenvalues=evaluation.eigenvalues,
        )
        stock = StabilityCheck(candidate="stock", directory=Path("stock"), toolbox=toolbox)
        winner = StabilityCheck(candidate="winner", directory=Path("winner"), toolbox=toolbox)
        self.selection = StabilitySelection(stock=stock, checks=[winner], winner=winner)

    def test_report_uses_confirmed_winner_and_reports_actual_geometry_and_poles(self):
        report = comparison_markdown(self.study, self.selection, pole_plot="poles.png")
        self.assertIn("variação percentual **+10.00%**", report)
        self.assertIn("Candidato confirmado **winner**", report)
        self.assertIn("Razão de afilamento ponta/raiz", report)
        self.assertIn("Corda aerodinâmica média", report)
        self.assertIn("### Seções da asa", report)
        self.assertIn("| C_Y |", report)
        self.assertIn("| C_mα |", report)
        self.assertIn("![Polos no plano complexo](poles.png)", report)
        self.assertIn("[Abrir figura no MATLAB](poles.fig)", report)
        self.assertIn("| Par | Polo AVL", report)

    def test_poles_are_paired_even_when_matlab_returns_a_different_order(self):
        self.selection.winner.toolbox.eigenvalues = list(reversed(self.winner.evaluation.eigenvalues))
        report = comparison_markdown(self.study, self.selection)
        rows = report.split("|---:|---:|---:|---:|\n")[-1].split("\n\n", 1)[0].splitlines()
        self.assertEqual(len(rows), 8)
        for row in rows:
            cells = [cell.strip() for cell in row.split("|")]
            self.assertEqual(cells[2], cells[3])
            self.assertEqual(cells[4], "0.000000")

    def test_plot_payload_uses_stock_and_confirmed_winner(self):
        payload = pole_plot_data(self.study, self.selection)
        self.assertEqual(
            [(item["label"], item["solver"]) for item in payload["series"]],
            [("Stock", "AVL"), ("Stock", "MATLAB"), ("Winner", "AVL"), ("Winner", "MATLAB")],
        )
        self.assertEqual(
            payload["series"][2]["poles"],
            [pole.model_dump() for pole in self.winner.evaluation.eigenvalues],
        )

    def test_no_winner_retains_diagnostics_and_legacy_trials_load(self):
        trial = self.stock.model_dump()
        trial.pop("wing_geometry")
        self.assertIsNone(Trial.model_validate(trial).wing_geometry)
        selection = StabilitySelection(stock=self.selection.stock, checks=[])
        report = comparison_markdown(self.study, selection)
        self.assertIn("Nenhum candidato foi confirmado", report)
        self.assertNotIn("## Resultado do vencedor", report)
        self.assertEqual(len(pole_plot_data(self.study, selection)["series"]), 2)

    def test_recovers_legacy_geometry_using_units_and_root_incidence(self):
        with TemporaryDirectory() as temporary:
            directory = Path(temporary)
            (directory / "aircraft.mass").write_text("Lunit = 0.0254 m\n")
            (directory / "aircraft.avl").write_text(
                "SURFACE\nwing\n6 1 12 1\nANGLE\n1.4\n"
                "SECTION\n0 0 0 10.5 0\nAFILE\nag35.dat\n"
                "SECTION\n1 50 5 5 -1\n"
                "SURFACE\nhorizontal_tail\nANGLE\n0\nSECTION\n40 0 0 5 0\n"
            )
            wing = AvlRunRepository(directory).load_wing_geometry()
        self.assertAlmostEqual(wing.span, 2.54)
        self.assertAlmostEqual(wing.root_chord, 0.2667)
        self.assertAlmostEqual(wing.airfoil_distribution[1].incidence_deg, 0.4)
        self.assertEqual(len(wing.airfoil_distribution), 2)
