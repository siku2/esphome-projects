from pathlib import Path

import numpy as np
import pytest

from bean.voxel_cloud.calibrate import decode, imu, pattern, solve

W, H, F = 1920, 1080, 1400.0
SPACING = 0.03


def helix(n: int) -> np.ndarray:
    """A strip wound around a vertical axis, 3 cm between neighbors."""
    t = np.arange(n) * SPACING / np.hypot(0.25, 0.08 / (2 * np.pi))
    return np.column_stack([0.25 * np.cos(t), 0.25 * np.sin(t), 0.08 * t / (2 * np.pi)])


def camera(
    angle: float, portrait: bool
) -> tuple[np.ndarray, np.ndarray, tuple[float, float]]:
    """World to camera rotation, translation and the sensor up direction."""
    pos = np.array([1.6 * np.cos(angle), 1.6 * np.sin(angle), 0.5])
    forward = -pos / np.linalg.norm(pos)
    right = np.cross(forward, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    up = (0.0, -1.0)
    if portrait:
        right, down = down, -right
        up = (-1.0, 0.0)
    rot = np.array([right, down, forward])
    return rot, -rot @ pos, up


def videos(
    points: np.ndarray, per_video: int
) -> tuple[list[decode.Video], list[np.ndarray]]:
    """Six cameras around the strip. The second half of the videos is portrait."""
    result, rotations = [], []
    for start in range(0, 6, per_video):
        holds = []
        for k in range(start, start + per_video):
            rot, t, up = camera(k * 0.5, portrait=k >= 3)
            cam = points @ rot.T + t
            xy = F * cam[:, :2] / cam[:, 2:] + [W / 2, H / 2]
            xy += np.random.default_rng(k).normal(0, 0.3, xy.shape)
            n = len(points)
            holds.append(
                decode.Hold(xy, np.arange(n), np.full(n, 0.9), np.full(n, 0.1))
            )
            rotations.append(rot)
        result.append(decode.Video(W, H, up, holds))
    return result, rotations


def test_solve_recovers_shape_and_up() -> None:
    points = helix(150)
    vids, _ = videos(points, 1)

    found = solve.solve(vids, [None] * len(vids), len(points), SPACING, lambda _: None)

    assert sorted(found) == list(range(len(points)))
    got = np.array([found[i] for i in range(len(points))])
    want = points - np.median(points, axis=0)
    # Up must match. The horizontal axes may be rotated about it.
    assert got[:, 2] == pytest.approx(want[:, 2], abs=0.01)
    radius = np.linalg.norm(want[:, :2], axis=1)
    assert np.linalg.norm(got[:, :2], axis=1) == pytest.approx(radius, abs=0.01)


def test_solve_uses_gravity_and_north() -> None:
    points = helix(150)
    vids, rotations = videos(points, 3)
    # North along y with a 65 degree dip. Each video has its own phone offset.
    field = np.array([0, 20.0, -43.0])
    offsets = [np.array([120.0, -80, 200]), np.array([60.0, 150, -90])]
    imus = [
        [
            imu.HoldImu(rot @ [0, 0, 1.0], rot @ field + offsets[n])
            for rot in rotations[3 * n : 3 * n + 3]
        ]
        for n in range(2)
    ]

    found = solve.solve(vids, imus, len(points), SPACING, lambda _: None)

    got = np.array([found[i] for i in range(len(points))])
    want = points - np.median(points, axis=0)
    assert got == pytest.approx(want, abs=0.01)


def test_correlate_finds_index() -> None:
    templates = pattern.templates(50)
    rng = np.random.default_rng(1)
    slot_s, t0 = 0.1, 0.37
    times = np.arange(0, 8, 1 / 30)
    slot = np.floor((times - t0) / slot_s).astype(int) % pattern.CYCLE_SLOTS
    leds = [7, 30]
    samples = np.column_stack(
        [np.where(templates[i, slot] > 0, 200.0, 50.0) for i in leds]
    )
    samples += rng.normal(0, 5, samples.shape)
    rows = np.zeros_like(samples)

    _, fit_t0, _ = decode.fit_clock(samples, rows, times, templates, slot_s)
    values, counts = decode.slot_values(samples, times[:, None] + rows, fit_t0, slot_s)

    assert decode.correlate(values, counts, templates).argmax(1).tolist() == leds


def test_imu_hold_without_samples_is_none(tmp_path: Path) -> None:
    video = tmp_path / "VID_1.mp4"
    accel, magnetic, frames = imu.sensor_files(video)
    accel.write_text("0,9.8,0,100\n")
    magnetic.write_text("20,0,-40,100\n")
    frames.write_text("100\n200\n300\n400\n")
    held = imu.load(video, [(0, 2), (2, 4)])
    assert held is not None
    assert held[0] is not None and held[1] is None
