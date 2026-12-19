"""Reconstruct LED positions in 3D from the decoded holds of one camera.

Views are registered incrementally with PnP and refined with a bundle
adjustment. The result is scaled so the median distance between strip
neighbors equals the LED spacing.
"""

import itertools
from collections.abc import Sequence
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

from bean.voxel_cloud.calibrate.decode import Hold, Log, Video
from bean.voxel_cloud.calibrate.imu import HoldImu
from bean.voxel_cloud.positions import Positions

MIN_CORR, MIN_MARGIN = 0.7, 0.15
WEAK_CORR, WEAK_MARGIN = 0.35, 0.03
# Initial focal length as a fraction of the long image side, about 70 degrees field of view.
FOCAL_GUESS = 0.745
MAX_POINT_ERROR = 4.0
MIN_COMMON = 30
MIN_PNP = 12

Pose = tuple[np.ndarray, np.ndarray]


@dataclass
class View:
    leds: dict[int, np.ndarray]
    center: np.ndarray
    up: np.ndarray
    video: int
    imu: HoldImu | None


def accept(hold: Hold) -> tuple[dict[int, np.ndarray], int]:
    """Confident decodes, plus weak ones next to an accepted strip neighbor."""
    best: dict[int, tuple[float, np.ndarray]] = {}
    weak: list[tuple[int, float, np.ndarray]] = []
    for xy, i, c, s in zip(hold.xy, hold.index.tolist(), hold.corr, hold.second):
        if c >= MIN_CORR and c - s >= MIN_MARGIN:
            if i not in best or c > best[i][0]:
                best[i] = (float(c), xy)
        elif c >= WEAK_CORR and c - s >= WEAK_MARGIN:
            weak.append((i, float(c), xy))
    steps = [np.linalg.norm(best[i][1] - best[i + 1][1]) for i in best if i + 1 in best]
    rescued = 0
    if len(steps) >= 5:
        reach = 2.0 * float(np.median(steps))
        weak.sort(key=lambda w: -w[1])
        grew = True
        while grew:
            grew = False
            for i, c, xy in weak:
                if i not in best and any(
                    j in best and np.linalg.norm(best[j][1] - xy) < reach
                    for j in (i - 1, i + 1)
                ):
                    best[i] = (c, xy)
                    rescued += 1
                    grew = True
    return {i: xy for i, (_, xy) in best.items()}, rescued


def kmat(f: float, center: np.ndarray) -> np.ndarray:
    return np.array([[f, 0, center[0]], [0, f, center[1]], [0, 0, 1]])


def triangulate(
    views: list[View], poses: dict[int, Pose], f: float, led: int
) -> np.ndarray | None:
    rows = []
    for v, (r, t) in poses.items():
        if led in views[v].leds:
            pm = kmat(f, views[v].center) @ np.hstack(
                [cv2.Rodrigues(r)[0], t.reshape(3, 1)]
            )
            x, y = views[v].leds[led]
            rows += [x * pm[2] - pm[0], y * pm[2] - pm[1]]
    if len(rows) < 4:
        return None
    x = np.linalg.svd(np.array(rows))[2][-1]
    return np.asarray(x[:3] / x[3])


def initial_pair(views: list[View], f: float, log: Log) -> dict[int, Pose]:
    best = None
    for a, b in itertools.combinations(range(len(views)), 2):
        common = sorted(set(views[a].leds) & set(views[b].leds))
        if len(common) < MIN_COMMON:
            continue
        p1 = np.array([views[a].leds[i] for i in common])
        p2 = np.array([views[b].leds[i] for i in common])
        # Undistorted pixel offsets from each view's own center, so the pair may differ in size.
        k = kmat(f, np.zeros(2))
        p1, p2 = p1 - views[a].center, p2 - views[b].center
        e, mask = cv2.findEssentialMat(p1, p2, k, cv2.RANSAC, 0.999, 3.0)
        if e is None or e.shape != (3, 3):
            continue
        n, r, t, _ = cv2.recoverPose(e, p1, p2, k, mask=mask)
        angle = np.degrees(np.arccos(np.clip((np.trace(r) - 1) / 2, -1, 1)))
        score = n * min(angle, 20)
        if best is None or score > best[0]:
            best = (score, a, b, r, t)
    if best is None:
        raise ValueError(f"no two views share {MIN_COMMON} LEDs")
    _, a, b, r, t = best
    log(f"initial views {a} and {b}")
    return {a: (np.zeros(3), np.zeros(3)), b: (cv2.Rodrigues(r)[0].ravel(), t.ravel())}


def bundle_adjust(
    views: list[View],
    poses: dict[int, Pose],
    points: dict[int, np.ndarray],
    f: float,
    fix_f: bool = False,
) -> tuple[
    dict[int, Pose], dict[int, np.ndarray], float, np.ndarray, dict[int, list[float]]
]:
    cams = sorted(poses)
    ids = sorted(points)
    ci = {c: k for k, c in enumerate(cams)}
    pi = {p: k for k, p in enumerate(ids)}
    obs = [
        (ci[c], pi[i], views[c].leds[i], views[c].center)
        for c in cams
        for i in views[c].leds
        if i in pi
    ]
    oc = np.array([o[0] for o in obs])
    op = np.array([o[1] for o in obs])
    ox = np.array([o[2] for o in obs])
    ocenter = np.array([o[3] for o in obs])
    nc, npt = len(cams), len(ids)
    x0 = np.concatenate(
        [
            [f],
            np.concatenate([np.concatenate(poses[c]) for c in cams]),
            np.concatenate([points[i] for i in ids]),
        ]
    )

    def residuals(x: np.ndarray) -> np.ndarray:
        cam = x[1 : 1 + 6 * nc].reshape(nc, 6)
        pts = x[1 + 6 * nc :].reshape(npt, 3)
        rot = np.stack([cv2.Rodrigues(c[:3])[0] for c in cam])
        pc = np.einsum("nij,nj->ni", rot[oc], pts[op]) + cam[oc, 3:]
        return np.asarray(x[0] * pc[:, :2] / pc[:, 2:3] + ocenter - ox).ravel()

    sp = lil_matrix((2 * len(obs), len(x0)), dtype=int)
    for k, (c, p) in enumerate(zip(oc, op)):
        for j in (2 * k, 2 * k + 1):
            sp[j, 0] = 0 if fix_f else 1
            sp[j, 1 + 6 * c : 7 + 6 * c] = 1
            sp[j, 1 + 6 * nc + 3 * p : 4 + 6 * nc + 3 * p] = 1
    x = least_squares(
        residuals,
        x0,
        jac_sparsity=sp,
        loss="soft_l1",
        f_scale=2.0,
        x_scale="jac",
        method="trf",
        max_nfev=200,
    ).x
    cam = x[1 : 1 + 6 * nc].reshape(nc, 6)
    pts = x[1 + 6 * nc :].reshape(npt, 3)
    err = np.linalg.norm(residuals(x).reshape(-1, 2), axis=1)
    per_point: dict[int, list[float]] = {}
    for p, e in zip(op, err):
        per_point.setdefault(ids[p], []).append(float(e))
    return (
        {c: (cam[k, :3].copy(), cam[k, 3:].copy()) for k, c in enumerate(cams)},
        {i: pts[k].copy() for k, i in enumerate(ids)},
        float(x[0]),
        err,
        per_point,
    )


def reconstruct(
    views: list[View], f: float, log: Log
) -> tuple[dict[int, Pose], dict[int, np.ndarray], float]:
    poses = initial_pair(views, f, log)
    points: dict[int, np.ndarray] = {}
    failed: set[int] = set()
    while True:
        for i in set().union(*(views[v].leds.keys() for v in poses)):
            x = triangulate(views, poses, f, i)
            if x is not None:
                points[i] = x
        poses, points, f, err, per_point = bundle_adjust(
            views, poses, points, f, fix_f=len(poses) < 3
        )
        points = {
            i: p for i, p in points.items() if np.median(per_point[i]) < MAX_POINT_ERROR
        }
        log(
            f"  {len(poses)} views, {len(points)} LEDs, median error {np.median(err):.2f} px"
        )
        cand = []
        for v in range(len(views)):
            if v not in poses and v not in failed:
                ids = [i for i in views[v].leds if i in points]
                if len(ids) >= MIN_PNP:
                    cand.append((len(ids), v, ids))
        if not cand:
            break
        _, v, ids = max(cand)
        obj = np.array([points[i] for i in ids])
        img = np.array([views[v].leds[i] for i in ids])
        ok, r, t, inliers = cv2.solvePnPRansac(
            obj, img, kmat(f, views[v].center), None, reprojectionError=4.0
        )
        if not ok or inliers is None or len(inliers) < 10:
            log(f"  view {v}: no pose found")
            failed.add(v)
            continue
        failed.clear()
        poses[v] = (r.ravel(), t.ravel())
    return poses, points, f


def neighbor_distances(points: dict[int, np.ndarray]) -> np.ndarray:
    return np.array(
        [np.linalg.norm(points[i] - points[i + 1]) for i in points if i + 1 in points]
    )


def drop_outliers(
    views: list[View],
    poses: dict[int, Pose],
    points: dict[int, np.ndarray],
    f: float,
    log: Log,
) -> tuple[dict[int, Pose], dict[int, np.ndarray], float]:
    """Remove LEDs that are too far from both strip neighbors. These are decoding errors."""
    for _ in range(3):
        limit = 1.5 * float(np.median(neighbor_distances(points)))
        bad = [
            i
            for i in points
            if (i - 1 in points or i + 1 in points)
            and all(
                j not in points or np.linalg.norm(points[i] - points[j]) > limit
                for j in (i - 1, i + 1)
            )
        ]
        if not bad:
            break
        log(f"removing {len(bad)} LEDs that are too far from both neighbors")
        for i in bad:
            points.pop(i)
            for v in views:
                v.leds.pop(i, None)
        poses, points, f, _, _ = bundle_adjust(views, poses, points, f)
    return poses, points, f


def place_on_rays(
    views: list[View],
    poses: dict[int, Pose],
    points: dict[int, np.ndarray],
    f: float,
    num_leds: int,
) -> dict[int, np.ndarray]:
    """Place LEDs seen by a single view on its camera ray, at the depth nearest to the strip interpolation."""
    known = sorted(points)
    limit = 1.5 * float(np.median(neighbor_distances(points)))
    placed = {}
    for i in range(num_leds):
        if i in points:
            continue
        rays = []
        for v, (r, t) in poses.items():
            if i in views[v].leds:
                rot = cv2.Rodrigues(r)[0]
                d = (
                    rot.T
                    @ np.linalg.inv(kmat(f, views[v].center))
                    @ np.array([*views[v].leds[i], 1.0])
                )
                rays.append((-rot.T @ t, d / np.linalg.norm(d)))
        lo = max((k for k in known if k < i), default=None)
        hi = min((k for k in known if k > i), default=None)
        if not rays:
            continue
        if lo is not None and hi is not None:
            target = points[lo] + (points[hi] - points[lo]) * (i - lo) / (hi - lo)
        elif lo is not None:
            target = points[lo]
        elif hi is not None:
            target = points[hi]
        else:
            continue
        a = 0.01 * np.eye(3)
        b = 0.01 * target
        for c, d in rays:
            p = np.eye(3) - np.outer(d, d)
            a += p
            b += p @ c
        x = np.linalg.solve(a, b)
        if all(
            n is None or np.linalg.norm(x - points[n]) <= limit * abs(i - n)
            for n in (lo, hi)
        ):
            placed[i] = x
    return placed


def rotation(pose: Pose) -> np.ndarray:
    return cv2.Rodrigues(pose[0])[0]


def level_up(views: list[View], poses: dict[int, Pose]) -> np.ndarray:
    """Up as the direction most perpendicular to all camera right axes.

    Cameras are held level but may look up or down. The result is pulled
    slightly toward the mean camera up to pick a side.
    """
    ups, rights = [], []
    for v, pose in poses.items():
        rot = rotation(pose)
        ux, uy = views[v].up
        ups.append(rot.T @ np.array([ux, uy, 0.0]))
        rights.append(rot.T @ np.array([-uy, ux, 0.0]))
    mean_up = np.mean(ups, axis=0)
    mean_up /= np.linalg.norm(mean_up)
    m = sum(np.outer(r, r) for r in rights) + 0.1 * (
        np.eye(3) - np.outer(mean_up, mean_up)
    )
    z = np.linalg.eigh(m)[1][:, 0]
    return z * np.sign(z @ mean_up)


def gravity_up(
    views: list[View], poses: dict[int, Pose], log: Log
) -> np.ndarray | None:
    ups = [
        rotation(poses[v]).T @ imu.up
        for v in poses
        if (imu := views[v].imu) is not None
    ]
    if not ups:
        return None
    z = np.mean(ups, axis=0)
    z /= np.linalg.norm(z)
    spread = np.degrees(np.arccos(np.clip(np.array(ups) @ z, -1, 1)))
    log(
        f"up from gravity in {len(ups)} views, median deviation {np.median(spread):.1f} deg"
    )
    return z


def fit_field(
    views: list[View], poses: dict[int, Pose], used: list[int]
) -> tuple[np.ndarray, np.ndarray]:
    """Earth field in world axes and the error of every view.

    Every view measures R @ field + offset, where the offset belongs to the
    phone and changes between videos. Both are found by least squares.
    """
    videos = sorted({views[v].video for v in used})
    a = np.zeros((3 * len(used), 3 + 3 * len(videos)))
    b = np.zeros(3 * len(used))
    for k, v in enumerate(used):
        a[3 * k : 3 * k + 3, :3] = rotation(poses[v])
        n = videos.index(views[v].video)
        a[3 * k : 3 * k + 3, 3 + 3 * n : 6 + 3 * n] = np.eye(3)
        imu = views[v].imu
        assert imu is not None
        b[3 * k : 3 * k + 3] = imu.magnetic
    x, *_ = np.linalg.lstsq(a, b, rcond=None)
    return x[:3], np.linalg.norm((a @ x - b).reshape(-1, 3), axis=1)


def horizontal(v: np.ndarray, z: np.ndarray) -> np.ndarray:
    h = v - z * (v @ z)
    return np.asarray(h / np.linalg.norm(h))


def magnetic_north(
    views: list[View], poses: dict[int, Pose], z: np.ndarray, log: Log
) -> np.ndarray | None:
    """Horizontal direction of the Earth field."""
    used = [v for v in poses if views[v].imu is not None]
    if len(used) < 3:
        return None
    field, error = fit_field(views, poses, used)
    north = horizontal(field, z)
    dip = np.degrees(np.arcsin(-(field @ z) / np.linalg.norm(field)))
    log(
        f"magnetic field {np.linalg.norm(field):.0f} uT, dip {dip:.0f} deg, median error {np.median(error):.1f} uT"
    )
    for n in sorted({views[v].video for v in used}):
        own = [v for v in used if views[v].video == n]
        if len(own) >= 3:
            h = horizontal(fit_field(views, poses, own)[0], z)
            angle = np.degrees(np.arctan2(np.cross(north, h) @ z, north @ h))
            log(f"  video {n} alone: north off by {angle:+.0f} deg")
    return north


def world_frame(views: list[View], poses: dict[int, Pose], log: Log) -> np.ndarray:
    """Rows are the x, y and z axes. With sensor data x points east and y north."""
    z = gravity_up(views, poses, log)
    if z is None:
        log("no sensor data, up assumes level cameras")
        z = level_up(views, poses)
    y = magnetic_north(views, poses, z, log)
    if y is None:
        log("no magnetic data, the horizontal axes are arbitrary")
        first = rotation(poses[min(poses)]).T[:, 0]
        y = np.cross(z, first)
        y /= np.linalg.norm(y)
    return np.array([np.cross(y, z), y, z])


def solve(
    videos: list[Video],
    imus: Sequence[Sequence[HoldImu | None] | None],
    num_leds: int,
    spacing: float,
    log: Log,
) -> Positions:
    views = []
    for n, (video, imu) in enumerate(zip(videos, imus)):
        for k, hold in enumerate(video.holds):
            leds, rescued = accept(hold)
            leds = {i: xy for i, xy in leds.items() if i < num_leds}
            log(f"video {n} hold {k}: {len(leds)} LEDs, {rescued} next to a neighbor")
            views.append(
                View(
                    leds,
                    np.array([video.width / 2, video.height / 2]),
                    np.array(video.up),
                    n,
                    None if imu is None else imu[k],
                )
            )
    long_side = max(max(v.width, v.height) for v in videos)
    poses, points, f = reconstruct(views, FOCAL_GUESS * long_side, log)
    poses, points, f = drop_outliers(views, poses, points, f, log)
    placed = place_on_rays(views, poses, points, f, num_leds)
    log(f"placed {len(placed)} LEDs seen from a single view")
    points.update(placed)

    scale = spacing / float(np.median(neighbor_distances(points)))
    frame = world_frame(views, poses, log)
    center = np.median(np.array(list(points.values())), axis=0)
    out: Positions = {}
    for i, p in sorted(points.items()):
        x, y, z = (frame @ (p - center) * scale).round(4).tolist()
        out[i] = (x, y, z)
    log(
        f"{len(out)} of {num_leds} LEDs from {len(poses)} of {len(views)} views, focal length {f:.0f} px"
    )
    return out
