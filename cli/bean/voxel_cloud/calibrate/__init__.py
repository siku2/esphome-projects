"""Find LED positions from calibration videos.

Decoded holds are cached next to each video as VIDEO.holds.json, so a second
run with more videos only decodes the new ones.
"""

import json
from pathlib import Path

from bean.voxel_cloud.calibrate import decode, imu, solve
from bean.voxel_cloud.positions import Positions

CACHE_VERSION = 2


def load_or_decode(
    path: Path, num_leds: int, slot_s: float, log: decode.Log
) -> decode.Video:
    cache = path.with_name(path.name + ".holds.json")
    params = {"version": CACHE_VERSION, "num_leds": num_leds, "slot_s": slot_s}
    if cache.exists():
        raw = json.loads(cache.read_text())
        if raw.get("params") == params:
            log(f"{path.name}: using {cache.name}")
            return decode.from_json(raw)
    video = decode.decode(path, num_leds, slot_s, log)
    cache.write_text(json.dumps({"params": params, **decode.to_json(video)}))
    return video


def calibrate(
    videos: list[Path], num_leds: int, spacing: float, slot_s: float, log: decode.Log
) -> Positions:
    decoded = [load_or_decode(v, num_leds, slot_s, log) for v in videos]
    imus = [imu.load(p, [h.span for h in d.holds]) for p, d in zip(videos, decoded)]
    for p, i in zip(videos, imus):
        if i is None:
            log(f"{p.name}: no sensor files")
    return solve.solve(decoded, imus, num_leds, spacing, log)
