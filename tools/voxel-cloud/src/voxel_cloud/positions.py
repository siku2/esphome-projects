"""LED positions in meters, keyed by LED index. The z axis points up."""

import json
from pathlib import Path

Positions = dict[int, tuple[float, float, float]]


def load(path: Path) -> Positions:
    raw = json.loads(path.read_text())
    return {
        int(i): (float(p[0]), float(p[1]), float(p[2]))
        for i, p in raw["positions"].items()
    }


def to_json(positions: Positions) -> dict[str, list[float]]:
    return {str(i): list(p) for i, p in sorted(positions.items())}
