"""Find LEDs and their indices in a calibration video.

The video is read in sensor orientation, so every view of one camera has the
same intrinsics. Still segments (holds) become views. Frames of a hold are
aligned to its first frame, LEDs are found on the mean image and their
brightness per slot is matched against the pattern of every index.
"""

from collections.abc import Callable, Iterator
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from bean.voxel_cloud.calibrate import pattern

MOTION_SCALE = 4
HOLD_MIN_S = 4.0
HOLD_MAX_S = 10.0
HOLD_MAX_SHIFT = 3.5
ECC_SCALE = 0.5
EXPOSURE_S = 1 / 60

Log = Callable[[str], None]


@dataclass
class Hold:
    """LEDs found in one still segment, in sensor pixel coordinates."""

    xy: np.ndarray
    index: np.ndarray
    corr: np.ndarray
    second: np.ndarray
    # First and end frame index of the hold.
    span: tuple[int, int] = (0, 0)


@dataclass
class Video:
    width: int
    height: int
    # Direction in sensor pixels that points up in the displayed video.
    up: tuple[float, float]
    holds: list[Hold]


def open_raw(path: Path) -> cv2.VideoCapture:
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise OSError(f"cannot open {path}")
    cap.set(cv2.CAP_PROP_ORIENTATION_AUTO, 0)
    return cap


def display_up(path: Path) -> tuple[float, float]:
    """Compare the first frame with and without rotation to find the displayed up direction."""
    raw = open_raw(path).read()[1]
    shown = cv2.VideoCapture(str(path)).read()[1]
    for k in range(4):
        if np.array_equal(np.rot90(raw, k), shown):
            h, w = raw.shape[:2]
            coords = np.rot90(np.dstack(tuple(np.mgrid[0:h, 0:w])), k)
            top, bottom = (
                coords[0, coords.shape[1] // 2],
                coords[-1, coords.shape[1] // 2],
            )
            dy, dx = (top - bottom).astype(float)
            n = float(np.hypot(dx, dy))
            return dx / n, dy / n
    raise ValueError(f"{path}: the displayed video is not a rotation of the raw frames")


def frames(cap: cv2.VideoCapture) -> Iterator[tuple[float, np.ndarray]]:
    while True:
        ok, frame = cap.read()
        if not ok:
            return
        yield (
            cap.get(cv2.CAP_PROP_POS_MSEC) / 1000,
            cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY),
        )


def motion(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Timestamps and camera shift in pixels per frame, from phase correlation."""
    times, shifts = [], []
    prev = window = None
    for t, gray in frames(open_raw(path)):
        small = cv2.resize(
            gray,
            None,
            fx=1 / MOTION_SCALE,
            fy=1 / MOTION_SCALE,
            interpolation=cv2.INTER_AREA,
        )
        small = cv2.GaussianBlur(small.astype(np.float32), (0, 0), 2)
        if window is None:
            window = cv2.createHanningWindow(small.shape[::-1], cv2.CV_32F)
        if prev is None:
            shifts.append(0.0)
        else:
            (dx, dy), _ = cv2.phaseCorrelate(prev, small, window)
            shifts.append(float(np.hypot(dx, dy)) * MOTION_SCALE)
        times.append(t)
        prev = small
    return np.array(times), np.array(shifts)


def find_holds(times: np.ndarray, shifts: np.ndarray) -> list[tuple[int, int]]:
    """Frame ranges where the camera is still for at least HOLD_MIN_S."""
    smooth = np.convolve(shifts, np.ones(15) / 15, mode="same")
    still = np.append(smooth < HOLD_MAX_SHIFT, False)
    holds, start = [], None
    for i, s in enumerate(still):
        if s and start is None:
            start = i
        elif not s and start is not None:
            if times[i - 1] - times[start] >= HOLD_MIN_S:
                end = start + int(
                    np.searchsorted(times[start:i], times[start] + HOLD_MAX_S)
                )
                holds.append((start, end))
            start = None
    return holds


def ecc_image(gray: np.ndarray) -> np.ndarray:
    small = cv2.resize(
        gray, None, fx=ECC_SCALE, fy=ECC_SCALE, interpolation=cv2.INTER_AREA
    )
    return cv2.GaussianBlur(small.astype(np.float32), (0, 0), 3)


def align(grays: list[np.ndarray]) -> tuple[list[np.ndarray], int]:
    """Homographies from the first frame to every frame, and the number of failed fits."""
    ref = ecc_image(grays[0])
    warp: np.ndarray = np.eye(3, dtype=np.float32)
    mask = np.ones(ref.shape, np.uint8)
    scale = np.diag([1 / ECC_SCALE, 1 / ECC_SCALE, 1.0])
    crit = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 50, 1e-5)
    homs, fails = [], 0
    for g in grays:
        try:
            _, fit = cv2.findTransformECC(
                ref, ecc_image(g), warp, cv2.MOTION_HOMOGRAPHY, crit, mask, 1
            )
            warp = np.asarray(fit)
        except cv2.error:
            fails += 1
        homs.append(scale @ warp.astype(np.float64) @ np.linalg.inv(scale))
    return homs, fails


def detect_spots(mean: np.ndarray) -> np.ndarray:
    """Subpixel centers of bright spots on the background, as (n, 2) x, y."""
    blur = cv2.GaussianBlur(mean, (0, 0), 1.5)
    bg = cv2.GaussianBlur(mean, (0, 0), 25)
    peak = blur == cv2.dilate(blur, np.ones((7, 7), np.uint8))
    contrast = blur - bg
    thresh = (
        max(3.0, float(np.percentile(contrast[peak], 50)) * 0.5) if peak.any() else 3.0
    )
    peak[:4, :] = peak[-4:, :] = peak[:, :4] = peak[:, -4:] = False
    ys, xs = np.nonzero(peak & (contrast > thresh))
    pts = []
    for x, y in zip(xs, ys):
        w = np.clip(contrast[y - 2 : y + 3, x - 2 : x + 3], 0, None)
        gy, gx = np.mgrid[y - 2 : y + 3, x - 2 : x + 3]
        s = w.sum()
        pts.append(
            (float((gx * w).sum() / s), float((gy * w).sum() / s))
            if s > 0
            else (float(x), float(y))
        )
    return np.array(pts, np.float64).reshape(-1, 2)


def bilinear(img: np.ndarray, xy: np.ndarray) -> np.ndarray:
    h, w = img.shape
    x = np.clip(xy[:, 0], 0, w - 2)
    y = np.clip(xy[:, 1], 0, h - 2)
    x0, y0 = x.astype(int), y.astype(int)
    fx, fy = x - x0, y - y0
    return np.asarray(
        img[y0, x0] * (1 - fx) * (1 - fy)
        + img[y0, x0 + 1] * fx * (1 - fy)
        + img[y0 + 1, x0] * (1 - fx) * fy
        + img[y0 + 1, x0 + 1] * fx * fy
    )


def slot_values(
    samples: np.ndarray, times: np.ndarray, t0: float, slot_s: float
) -> tuple[np.ndarray, np.ndarray]:
    """Mean brightness and sample count per spot and cycle slot. Frames near slot edges are skipped."""
    s = (times - t0) / slot_s
    frac = s - np.floor(s)
    ok = (frac > 0.1) & (frac < 0.9 - EXPOSURE_S / slot_s)
    slot = np.floor(s).astype(int) % pattern.CYCLE_SLOTS
    n = samples.shape[1]
    key = (slot + pattern.CYCLE_SLOTS * np.arange(n)[None, :])[ok]
    size = pattern.CYCLE_SLOTS * n
    sums = np.bincount(key, samples[ok], minlength=size).reshape(n, -1)
    counts = np.bincount(key, minlength=size).reshape(n, -1)
    return sums / np.maximum(counts, 1), counts


def correlate(
    values: np.ndarray, counts: np.ndarray, templates: np.ndarray
) -> np.ndarray:
    """Normalized correlation of every spot with every template, as (spots, templates)."""
    missing = counts == 0
    mean = np.where(missing, 0, values).sum(1, keepdims=True) / np.maximum(
        (~missing).sum(1, keepdims=True), 1
    )
    v = np.where(missing, mean, values) - mean
    v /= np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-9)
    return np.asarray(v @ templates.T / np.sqrt(pattern.CYCLE_SLOTS))


def fit_clock(
    samples: np.ndarray,
    rows: np.ndarray,
    times: np.ndarray,
    templates: np.ndarray,
    slot_s: float,
) -> tuple[float, float, float]:
    """Find the cycle start and the rolling shutter readout time. Returns (score, t0, readout)."""

    def score(t0: float, readout: float) -> float:
        v, c = slot_values(samples, times[:, None] + rows * readout, t0, slot_s)
        return float(np.median(correlate(v, c, templates).max(1)))

    cycle_s = pattern.CYCLE_SLOTS * slot_s
    best = max(
        (score(t0, ro), t0, ro)
        for ro in (0.0, 0.01, 0.02, 0.03, 0.04)
        for t0 in np.arange(0, cycle_s, slot_s / 5)
    )
    _, t0c, roc = best
    best = max(
        best,
        *(
            (score(t0, ro), t0, ro)
            for ro in np.arange(max(roc - 0.01, 0), roc + 0.0101, 0.0025)
            for t0 in np.arange(t0c - slot_s / 5, t0c + slot_s / 5 + 1e-6, slot_s / 25)
        ),
    )
    return float(best[0]), float(best[1]), float(best[2])


def decode_hold(
    times: np.ndarray, grays: list[np.ndarray], templates: np.ndarray, slot_s: float
) -> tuple[Hold, str]:
    homs, fails = align(grays)
    h, w = grays[0].shape
    acc = np.zeros((h, w), np.float64)
    for g, hm in zip(grays, homs):
        acc += cv2.warpPerspective(
            g.astype(np.float32),
            hm,
            (w, h),
            flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
        )
    spots = detect_spots((acc / len(grays)).astype(np.float32))
    if len(spots) == 0:
        empty = np.zeros(0)
        return Hold(np.zeros((0, 2)), empty.astype(int), empty, empty), "no LEDs found"

    samples = np.empty((len(grays), len(spots)))
    rows = np.empty((len(grays), len(spots)))
    homog = np.hstack([spots, np.ones((len(spots), 1))])
    for k, (g, hm) in enumerate(zip(grays, homs)):
        p = homog @ hm.T
        p = p[:, :2] / p[:, 2:]
        samples[k] = bilinear(
            cv2.boxFilter(g.astype(np.float32), -1, (5, 5), normalize=False), p
        )
        rows[k] = p[:, 1] / h

    score, t0, readout = fit_clock(samples, rows, times, templates, slot_s)
    v, c = slot_values(samples, times[:, None] + rows * readout, t0, slot_s)
    corr = correlate(v, c, templates)
    order = np.argsort(corr, axis=1)
    n = np.arange(len(spots))
    best, second = order[:, -1], order[:, -2]
    hold = Hold(spots, best, corr[n, best], corr[n, second])
    return hold, (
        f"{len(grays)} frames, {fails} alignment failures, {len(spots)} spots, "
        f"readout {readout * 1000:.1f} ms, median correlation {score:.2f}"
    )


def decode(path: Path, num_leds: int, slot_s: float, log: Log) -> Video:
    up = display_up(path)
    times, shifts = motion(path)
    holds = find_holds(times, shifts)
    log(f"{path.name}: {len(times)} frames, {len(holds)} holds")
    templates = pattern.templates(num_leds)
    result: list[Hold] = []
    stream = enumerate(frames(open_raw(path)))
    width = height = 0
    for n, (a, b) in enumerate(holds):
        ts, grays = [], []
        for i, (t, gray) in stream:
            if i >= a:
                ts.append(t)
                grays.append(gray)
            if i >= b - 1:
                break
        height, width = grays[0].shape
        hold, summary = decode_hold(np.array(ts), grays, templates, slot_s)
        hold.span = (a, b)
        result.append(hold)
        log(f"  hold {n}: {summary}")
    if not result:
        gray = next(frames(open_raw(path)))[1]
        height, width = gray.shape
    return Video(width, height, up, result)


def to_json(video: Video) -> dict[str, object]:
    return {
        "width": video.width,
        "height": video.height,
        "up": list(video.up),
        "holds": [
            {
                "xy": np.round(h.xy, 2).tolist(),
                "index": h.index.tolist(),
                "corr": np.round(h.corr, 3).tolist(),
                "second": np.round(h.second, 3).tolist(),
                "span": list(h.span),
            }
            for h in video.holds
        ],
    }


def from_json(raw: dict[str, Any]) -> Video:
    return Video(
        raw["width"],
        raw["height"],
        (raw["up"][0], raw["up"][1]),
        [
            Hold(
                np.array(h["xy"], np.float64).reshape(-1, 2),
                np.array(h["index"], int),
                np.array(h["corr"], np.float64),
                np.array(h["second"], np.float64),
                (h["span"][0], h["span"][1]),
            )
            for h in raw["holds"]
        ],
    )
