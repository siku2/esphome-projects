import json
from pathlib import Path

from voxel_cloud import positions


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
