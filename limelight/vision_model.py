"""
Shared model + helpers for analysing VisionTuner CSVs (vision_data/vision_tuner_*.csv).

Frames: CSV visionX/visionY are already converted to Pedro inches (x = LL.y + 72, y = 72 - LL.x).
visionHeading = normalize(LL yaw - pi/2); visionPitch/visionRoll are raw Limelight botpose radians.

Two fixers are implemented:
  current_fix  - exact port of Vision.update() (distance-preserving sqrt(d^2 - h^2) tilt solve)
  physics_fix  - proposed: tilt read from the camera orientation's up-vector, then a rigid rotation
                 about the hinge. No sqrt, no state guessing, also fixes heading.
"""
from dataclasses import dataclass, replace

import numpy as np
import pandas as pd
from scipy.optimize import least_squares

PIVOT_Y = 72.0  # in, Pedro y of the hinge line (the hinge runs parallel to Pedro x)
FIELD = 144.0


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def load(path):
    d = pd.read_csv(path)
    d["speed"] = np.hypot(d.odoVx, d.odoVy)
    d["t"] = d.timeMs / 1000.0
    return d


# ------------------------------------------------------------------ rotations (batched)
def _stack(rows):
    return np.stack([np.stack(r, -1) for r in rows], -2)


def rot_z(a):
    c, s, o, i = np.cos(a), np.sin(a), np.zeros_like(a), np.ones_like(a)
    return _stack([[c, -s, o], [s, c, o], [o, o, i]])


def rot_y(a):
    c, s, o, i = np.cos(a), np.sin(a), np.zeros_like(a), np.ones_like(a)
    return _stack([[c, o, s], [o, i, o], [-s, o, c]])


def rot_x(a):
    c, s, o, i = np.cos(a), np.sin(a), np.zeros_like(a), np.ones_like(a)
    return _stack([[i, o, o], [o, c, -s], [o, s, c]])


def camera_rotation(df):
    """Reported robot orientation matrix in the Limelight field frame."""
    yaw = (df.visionHeading + np.pi / 2).to_numpy()
    return rot_z(yaw) @ rot_y(df.visionPitch.to_numpy()) @ rot_x(df.visionRoll.to_numpy())


def tilt_from_orientation(df):
    """
    Hive tilt (rad, + = SCORING_UP convention of Vision.java) read from the up-vector of the reported
    orientation. The hinge is the Limelight y axis, so the tilt is the up-vector's rotation about y.
    Independent of robot yaw. Precondition: df has visionHeading/Pitch/Roll.
    """
    up = camera_rotation(df)[:, :, 2]
    return -np.arctan2(up[:, 0], up[:, 2])


# ------------------------------------------------------------------ current fixer (port of Vision.java)
@dataclass(frozen=True)
class CurrentParams:
    h: float = 43.95
    pivot_y: float = 72.0
    z_offset: float = 0.0
    z_per_dist: float = 0.0
    fwd: float = 0.446
    left: float = -4.165
    blue_bx: float = -4.001
    blue_by: float = -0.267


def current_fix(df, p=CurrentParams()):
    """Returns DataFrame(x_raw, y, x_full, tilt_deg) of what Vision.update() would output (NaN if h-gate fails)."""
    x, y = df.visionX.to_numpy(), df.visionY.to_numpy()
    z = df.visionZ.to_numpy() - p.z_offset - p.z_per_dist * df.avgDist.to_numpy()
    rel_y, rel_z = y - p.pivot_y, z - p.h
    dd = np.hypot(rel_y, rel_z)
    ok = dd >= p.h
    true_rel_y = np.sqrt(np.abs(dd**2 - p.h**2)) * np.sign(rel_y)
    tilt = wrap(np.arctan2(-p.h, true_rel_y) - np.arctan2(rel_z, rel_y))
    c, s = np.cos(df.odoHeading.to_numpy()), np.sin(df.odoHeading.to_numpy())
    err_x = p.fwd * c - p.left * s + p.blue_bx
    err_y = p.fwd * s + p.left * c + p.blue_by
    out = pd.DataFrame({"x_raw": x, "y": p.pivot_y + true_rel_y - err_y, "x_full": x - err_x,
                        "tilt_deg": np.degrees(tilt)}, index=df.index)
    out.loc[~ok, :] = np.nan
    return out


# ------------------------------------------------------------------ proposed fixer
@dataclass(frozen=True)
class FixParams:
    """dphi_deg: tilt calibration added to the orientation tilt; pivot_z: LL z of the hinge axis relative
    to the true camera plane; fwd/left: camera offset in robot frame; bx/by: constant field-frame bias;
    heading_off_deg: constant yaw bias."""
    dphi_deg: float = 0.0
    pivot_z: float = 44.0
    fwd: float = 0.446
    left: float = -4.165
    bx: float = 0.0
    by: float = 0.0
    heading_off_deg: float = 0.0


def physics_fix(df, p, tilt=None, heading=None, lock_k=None):
    """
    Returns DataFrame(x, y, heading, tilt_deg, z_check). z_check = camera z after un-rotating (should be a
    constant = camera height above pivot-plane; its scatter is a free sanity gate).
    Pre: df has vision*/odoHeading columns.
    heading: robot heading (rad) used to rotate the camera offset; default = logged odoHeading (as Vision.java does).
             For a fair test pass the heading the robot had when the frame was CAPTURED.
    lock_k: if set, also pivot the position about the seen tags so the vision heading equals `heading`
            (MegaTag2-style: trust the gyro/odo heading, k scales avgDist to horizontal distance, ~1).
    """
    tilt = tilt_from_orientation(df) if tilt is None else tilt
    phi = tilt + np.radians(p.dphi_deg)
    x, y, z = (df[c].to_numpy() for c in ("visionX", "visionY", "visionZ"))
    ry, rz = y - PIVOT_Y, z - p.pivot_z
    cy = PIVOT_Y + ry * np.cos(phi) - rz * np.sin(phi)
    cz = ry * np.sin(phi) + rz * np.cos(phi)
    h = df.odoHeading.to_numpy() if heading is None else np.asarray(heading)
    rt = rot_y(phi) @ camera_rotation(df)
    vis_heading = wrap(np.arctan2(rt[:, 1, 0], rt[:, 0, 0]) - np.pi / 2 + np.radians(p.heading_off_deg))
    if lock_k is not None:
        dist = df.avgDist.to_numpy() * lock_k
        x = x + dist * (np.cos(vis_heading) - np.cos(h))
        cy = cy + dist * (np.sin(vis_heading) - np.sin(h))
    c, s = np.cos(h), np.sin(h)
    xs = x - (p.fwd * c - p.left * s + p.bx)
    ys = cy - (p.fwd * s + p.left * c + p.by)
    return pd.DataFrame({"x": xs, "y": ys, "heading": vis_heading, "tilt_deg": np.degrees(phi), "z_check": cz},
                        index=df.index)


# ------------------------------------------------------------------ truth (odo at capture time)
def odo_at_capture(df, lag_s, max_gap_ms=250):
    """
    Odometry interpolated at (timeMs - lag): the pose the robot had when the frame was captured.
    Returns (x, y, heading, valid). valid=False where the bracketing log rows are > max_gap_ms apart
    (the CSV only has rows for new frames, so long gaps would be a straight-line guess).
    """
    t = df.timeMs.to_numpy(float)
    tq = t - lag_s * 1000.0
    idx = np.clip(np.searchsorted(t, tq), 1, len(t) - 1)
    lo, hi = idx - 1, idx
    valid = (t[hi] - t[lo] <= max_gap_ms) & (tq >= t[0])
    w = np.clip((tq - t[lo]) / np.maximum(t[hi] - t[lo], 1e-9), 0, 1)
    ox, oy = df.odoX.to_numpy(), df.odoY.to_numpy()
    oh = np.unwrap(df.odoHeading.to_numpy())
    f = lambda a: a[lo] * (1 - w) + a[hi] * w
    return f(ox), f(oy), wrap(f(oh)), valid


def good_frames(df, min_tags=3):
    """Frames usable for fitting: enough tags, sane botpose (drops the Limelight flip/garbage frames)."""
    return df[(df.tagCount >= min_tags) & (df.visionY > 20) & (df.avgDist < 80)
              & (df.visionRoll.abs() < 0.7)].copy()


# ------------------------------------------------------------------ fitting
FIT_NAMES = ("dphi_deg", "pivot_z", "bx", "by")


def fit_physics(df, tx, ty, base=FixParams(), names=FIT_NAMES, loss_scale=3.0, heading=None, lock_k=None):
    """Robust (soft-L1) fit of `names` so physics_fix(df) matches the truth (tx, ty). Returns (FixParams, sigma)."""
    tilt = tilt_from_orientation(df)

    def resid(q):
        out = physics_fix(df, replace(base, **dict(zip(names, q))), tilt, heading, lock_k)
        return np.concatenate([out.x.to_numpy() - tx, out.y.to_numpy() - ty])

    x0 = np.array([getattr(base, n) for n in names], float)
    r = least_squares(resid, x0, loss="soft_l1", f_scale=loss_scale)
    cov = np.linalg.pinv(r.jac.T @ r.jac) * np.mean(r.fun**2)
    return replace(base, **dict(zip(names, r.x))), dict(zip(names, np.sqrt(np.diag(cov))))


def heading_offset_deg(df, tx, th, p):
    """Median yaw bias (deg) of physics_fix heading vs truth heading."""
    out = physics_fix(df, p)
    return float(np.degrees(np.median(wrap(out.heading.to_numpy() - th))))


def fit_with_heading_lock(df, tx, ty, th, base, lock_k=1.0, names=("bx", "by"), iters=3):
    """
    Fit `names` with the heading lock on AND the yaw offset, jointly. The two interact (the lock pivots the
    position about the tags by the offset-corrected vision yaw), so alternate until the offset is stable.
    Pre: th = truth heading at capture. Returns (FixParams with heading_off_deg set, sigma dict).
    """
    p, sig = base, {}
    for _ in range(iters):
        p, sig = fit_physics(df, tx, ty, p, names, heading=th, lock_k=lock_k)
        p = replace(p, heading_off_deg=p.heading_off_deg - heading_offset_deg(df, tx, th, p))
    return p, sig


def contiguous_folds(n, k=5):
    return np.minimum(np.arange(n) * k // n, k - 1)
