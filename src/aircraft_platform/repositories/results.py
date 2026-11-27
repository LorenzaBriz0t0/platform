"""Read and save the structured results for an analysis directory."""

from pathlib import Path
from tempfile import TemporaryDirectory

from pydantic import BaseModel

from aircraft_platform.pipeline.study_models import StudyResult
from aircraft_platform.solvers.avl.reports import CandidateEvaluation
from aircraft_platform.solvers.matlab.models import StabilitySelection


class RunResultsRepository:
    def __init__(self, directory: Path):
        self.directory = directory

    def load_evaluation(self) -> CandidateEvaluation:
        path = self.directory / "evaluation.json"
        return CandidateEvaluation.model_validate_json(path.read_text(encoding="utf-8"))

    def save_evaluation(self, result: CandidateEvaluation) -> None:
        self._save("evaluation.json", result)

    def find_study(self) -> StudyResult | None:
        path = self.directory / "comparison.json"
        try:
            text = path.read_text(encoding="utf-8")
        except FileNotFoundError:
            return None
        return StudyResult.model_validate_json(text)

    def save_study(self, result: StudyResult) -> None:
        self._save("comparison.json", result)

    def load_matlab_stability(self) -> StabilitySelection:
        path = self.directory / "matlab-stability.json"
        return StabilitySelection.model_validate_json(path.read_text(encoding="utf-8"))

    def save_matlab_stability(self, result: StabilitySelection) -> None:
        self._save("matlab-stability.json", result)

    def save_comparison_report(self, markdown: str) -> Path:
        return self._save_text("comparison.md", markdown)

    def _save(self, filename: str, result: BaseModel) -> None:
        self._save_text(filename, result.model_dump_json(indent=2) + "\n")

    def _save_text(self, filename: str, content: str) -> Path:
        # Replace the finished document so a reader never sees partial JSON.
        destination = self.directory / filename
        with TemporaryDirectory(dir=self.directory) as temporary:
            draft = Path(temporary) / filename
            draft.write_text(content, encoding="utf-8")
            draft.replace(destination)
        return destination
