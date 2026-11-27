"""Read aircraft geometry files and delegate construction to the factory."""

import json
from pathlib import Path

from aircraft_platform.domain.entities import Aircraft, WingType
from aircraft_platform.geometry.factories import make_aircraft


class GeometryRepository:
    @staticmethod
    def read(path: Path) -> str:
        return path.read_text(encoding="utf-8")

    def load_wing(self, path: Path) -> WingType:
        return self.reconstruct(self.read(path), wing_only=True).wing

    def load_aircraft(self, path: Path) -> Aircraft:
        return self.reconstruct(self.read(path))

    @staticmethod
    def reconstruct(text: str, *, wing_only: bool = False) -> Aircraft:
        return make_aircraft(json.loads(text), wing_only=wing_only)
