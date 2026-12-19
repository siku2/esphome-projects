"""Gravity and magnetic field per hold, from the sensor files OpenCamera Sensors records.

For VID_x.mp4 the files are VID_xaccel.csv, VID_xmagnetic.csv and
VID_x_imu_timestamps.csv in the same directory.
"""

from dataclasses import dataclass
from pathlib import Path

import numpy as np

# Android device axes to back camera axes (x right, y down, z forward) for a
# sensor mounted along the long side of the phone.
DEVICE_TO_CAMERA = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)


@dataclass
class HoldImu:
    # Unit vector in camera axes that points up.
    up: np.ndarray
    # Field in camera axes in microtesla, including the phone's own constant offset.
    magnetic: np.ndarray


def sensor_files(video: Path) -> tuple[Path, Path, Path]:
    stem = str(video.with_suffix(""))
    return (
        Path(stem + "accel.csv"),
        Path(stem + "magnetic.csv"),
        Path(stem + "_imu_timestamps.csv"),
    )


def load(video: Path, spans: list[tuple[int, int]]) -> list[HoldImu | None] | None:
    """Sensor values per hold span of frame indices, or None without sensor files.

    A hold without sensor samples gets None.
    """
    accel_path, magnetic_path, frames_path = sensor_files(video)
    if not (accel_path.exists() and magnetic_path.exists() and frames_path.exists()):
        return None
    accel = np.loadtxt(accel_path, delimiter=",", ndmin=2)
    magnetic = np.loadtxt(magnetic_path, delimiter=",", ndmin=2)
    frame_ns = np.loadtxt(frames_path, ndmin=1)
    result: list[HoldImu | None] = []
    for a, b in spans:
        t0, t1 = (
            frame_ns[min(a, len(frame_ns) - 1)],
            frame_ns[min(b, len(frame_ns)) - 1],
        )
        g = accel[(accel[:, 3] >= t0) & (accel[:, 3] <= t1), :3]
        m = magnetic[(magnetic[:, 3] >= t0) & (magnetic[:, 3] <= t1), :3]
        if len(g) == 0 or len(m) == 0:
            result.append(None)
            continue
        g, m = g.mean(0), m.mean(0)
        up = DEVICE_TO_CAMERA @ g
        result.append(HoldImu(up / np.linalg.norm(up), DEVICE_TO_CAMERA @ m))
    return result
