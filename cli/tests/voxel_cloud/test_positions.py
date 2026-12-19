import json
from pathlib import Path

import pytest

from bean.voxel_cloud import positions


def test_load_and_serialize(tmp_path: Path) -> None:
    path = tmp_path / "p.json"
    path.write_text(
        json.dumps(
            {"max_spacing_m": 0.03, "positions": {"2": [1, 2, 3], "0": [0.5, 0, 0]}}
        )
    )
    loaded = positions.load(path)
    assert loaded == {0: (0.5, 0.0, 0.0), 2: (1.0, 2.0, 3.0)}
    assert positions.to_json(loaded) == {"0": [0.5, 0.0, 0.0], "2": [1.0, 2.0, 3.0]}


def test_fill_gaps_interpolates_and_extends() -> None:
    known = {1: (0.0, 0.0, 0.0), 4: (3.0, 0.0, 0.3)}
    filled = positions.fill_gaps(known, 6)
    assert filled[0] == (0.0, 0.0, 0.0)
    assert filled[2] == pytest.approx((1.0, 0.0, 0.1))
    assert filled[3] == pytest.approx((2.0, 0.0, 0.2))
    assert filled[5] == (3.0, 0.0, 0.3)
    assert sorted(filled) == list(range(6))


def test_fill_gaps_ignores_leds_beyond_count() -> None:
    assert positions.fill_gaps({0: (1.0, 1.0, 1.0), 9: (2.0, 2.0, 2.0)}, 2) == {
        0: (1.0, 1.0, 1.0),
        1: (1.0, 1.0, 1.0),
    }
