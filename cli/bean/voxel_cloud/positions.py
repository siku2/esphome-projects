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


def fill_gaps(positions: Positions, count: int) -> Positions:
    """Give every LED below `count` a position.

    LEDs between two known ones are placed on the line between them. LEDs
    before the first or after the last known one get its position.
    """
    known = sorted(i for i in positions if i < count)
    if not known:
        return {}
    filled = {i: positions[i] for i in known}
    for i in range(count):
        if i in filled:
            continue
        before = max((k for k in known if k < i), default=None)
        after = min((k for k in known if k > i), default=None)
        if before is None or after is None:
            nearest = after if before is None else before
            assert nearest is not None
            filled[i] = positions[nearest]
            continue
        t = (i - before) / (after - before)
        a, b = positions[before], positions[after]
        filled[i] = (
            a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t,
        )
    return filled
