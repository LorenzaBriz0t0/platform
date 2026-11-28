import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from aircraft_platform.__main__ import main
from aircraft_platform.pipeline.optimize import main as worker_main
from aircraft_platform.pipeline.study_models import SearchSettings, StudyResult, Trial
from aircraft_platform.repositories.results import RunResultsRepository
from aircraft_platform.solvers.matlab.models import StabilitySelection


class RunCommandTests(TestCase):
    def test_run_waits_for_avl_and_reports_when_no_candidate_wins(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary).resolve()
            (root / "compose.yaml").touch()
            case = root / "case.json"
            case.touch()
            directory = root / "runs" / "study"
            stock = Trial(
                span_factor=1.0, taper_factor=1.0, span_m=3, wing_area_m2=0.65, directory=directory / "stock",
            )
            study = StudyResult(baseline=stock, best=None, trials=[stock])
            results = RunResultsRepository(directory)
            calls = []

            def compose(command, *, cwd, check):
                self.assertEqual(cwd, root)
                self.assertTrue(check)
                calls.append(command[2])
                if command[2] == "exec":
                    self.assertIn("aircraft_platform.pipeline.optimize", command)
                    self.assertIn("case.json", command)
                    self.assertIn("runs/study", command)
                    self.assertEqual(SearchSettings.model_validate_json(command[-1]).seed, 11)
                    directory.mkdir(parents=True)
                    results.save_study(study)

            def matlab(output, matlab_root):
                self.assertEqual(output, directory)
                self.assertEqual(matlab_root, root / "MATLAB.app")
                self.assertEqual(results.find_study(), study)
                calls.append("matlab")
                selection = StabilitySelection(checks=[])
                results.save_matlab_stability(selection)
                return selection

            command = [
                "aircraft-platform", "run", str(case), "--out", str(directory), "--seed", "11",
                "--matlab-root", str(root / "MATLAB.app"),
            ]
            with (
                patch.object(sys, "argv", command),
                patch("aircraft_platform.pipeline.run.Path.cwd", return_value=root),
                patch("aircraft_platform.pipeline.run.subprocess.run", side_effect=compose),
                patch("aircraft_platform.__main__.check_candidates", side_effect=matlab),
                patch("builtins.print"),
                self.assertRaises(SystemExit) as exit_status,
            ):
                main()

            self.assertEqual(exit_status.exception.code, 1)
            self.assertEqual(calls, ["up", "exec", "matlab"])
            self.assertIn("Nenhum candidato foi confirmado", (directory / "comparison.md").read_text(encoding="utf-8"))

    def test_run_does_not_call_matlab_after_compose_failure(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary).resolve()
            (root / "compose.yaml").touch()
            case = root / "case.json"
            case.touch()
            directory = root / "study"
            with (
                patch.object(sys, "argv", ["aircraft-platform", "run", str(case), "--out", str(directory)]),
                patch("aircraft_platform.pipeline.run.Path.cwd", return_value=root),
                patch("aircraft_platform.pipeline.run.subprocess.run", side_effect=subprocess.CalledProcessError(1, ["docker", "compose", "up"])),
                patch("aircraft_platform.__main__.check_candidates") as matlab,
                patch.object(sys, "stderr"),
                self.assertRaises(SystemExit) as exit_status,
            ):
                main()

            self.assertEqual(exit_status.exception.code, 2)
            matlab.assert_not_called()
            self.assertFalse(directory.exists())


    def test_worker_loads_case_and_uses_host_settings(self):
        settings = SearchSettings(span_bounds=(0.95, 1.05), generations=3, seed=11)
        with (
            patch.object(sys, "argv", [
                "worker", "case.json", "runs/study", settings.model_dump_json(),
            ]),
            patch("aircraft_platform.repositories.avl.AvlCaseRepository.load") as load,
            patch("aircraft_platform.pipeline.optimize.optimize") as optimize,
            patch("aircraft_platform.pipeline.study.print_summary") as summary,
        ):
            worker_main()

        load.assert_called_once_with(Path("case.json"))
        optimize.assert_called_once_with(load.return_value, Path("runs/study"), settings)
        summary.assert_called_once_with(optimize.return_value, Path("runs/study"))

    def test_public_help_lists_run_and_matlab_retry(self):
        from io import StringIO

        with (
            patch.object(sys, "argv", ["aircraft-platform", "--help"]),
            patch("sys.stdout", new_callable=StringIO) as output,
            self.assertRaises(SystemExit) as exit_status,
        ):
            main()

        self.assertEqual(exit_status.exception.code, 0)
        self.assertIn("{run,matlab-stability}", output.getvalue())
