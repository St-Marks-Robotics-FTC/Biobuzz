"""
Graphs + fit for a VisionTuner CSV: odo vs raw vision vs current fixer vs proposed fixer.

USAGE:  python limelight/analyze_vision_tuner.py vision_data/vision_tuner_20261202_155644.csv
OUTPUT: vision_data/analysis_<stamp>/*.png, summary.md, fit.json

TRUTH = odometry interpolated at (frame time - latency). Odo is only "truth" if its origin was tape-measured,
so constant biases (bx, by) absorb any odo origin error. Re-run with several CSVs before trusting them.
"""
import json
import sys
from dataclasses import asdict, replace
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.patches import Ellipse, Rectangle

sys.path.insert(0, str(Path(__file__).parent))
from vision_model import (FIELD, FixParams, PIVOT_Y, contiguous_folds, current_fix, fit_physics,  # noqa: E402
                          fit_with_heading_lock, good_frames, load, odo_at_capture, physics_fix,
                          tilt_from_orientation, wrap)

PIVOT_H = 43.95  # in, hand-measured hinge height (Tunables.visionHivePivotHeight)
COLORS = {"raw": "#9aa0a6", "current": "#e8710a", "physics": "#1a73e8", "locked": "#188038", "odo": "#202124"}
LABELS = {"raw": "raw Limelight", "current": "current fixer (Vision.java)", "physics": "tilt-rotation fixer",
          "locked": "tilt-rotation + heading lock"}


def lag_scan(d, g, lags):
    rows = []
    for lag in lags:
        tx, ty, th, v = odo_at_capture(d, lag)
        m = d.index.isin(g.index) & v
        p, _ = fit_physics(d[m], tx[m], ty[m], FixParams(pivot_z=PIVOT_H, fwd=0, left=0), ("bx", "by"))
        o = physics_fix(d[m], p)
        rows.append((lag, np.sqrt(np.mean((o.x - tx[m]) ** 2 + (o.y - ty[m]) ** 2)), int(m.sum())))
    return pd.DataFrame(rows, columns=["lag_s", "rms2d", "n"])


def std_ellipse(ax, ex, ey, x0, y0, color, nsig=1.0):
    """1-sigma covariance ellipse of the error cloud, drawn at (x0, y0)."""
    cov = np.cov(np.vstack([ex, ey]))
    w, v = np.linalg.eigh(cov)
    ang = np.degrees(np.arctan2(v[1, 1], v[0, 1]))
    ax.add_patch(Ellipse((x0, y0), 2 * nsig * np.sqrt(w[1]), 2 * nsig * np.sqrt(w[0]), angle=ang,
                         fill=False, ec=color, lw=2))


def field_axes(ax, title):
    ax.set_xlim(0, FIELD)
    ax.set_ylim(0, FIELD)
    ax.set_aspect("equal")
    ax.add_patch(Rectangle((0, 0), FIELD, FIELD, fill=False, ec="k", lw=1.5))
    ax.axhline(PIVOT_Y, color="purple", ls="--", lw=1, alpha=0.6)
    ax.text(2, PIVOT_Y + 1.5, "hive hinge y=72", color="purple", fontsize=7)
    ax.set_xticks(range(0, 145, 24))
    ax.set_yticks(range(0, 145, 24))
    ax.grid(alpha=0.25)
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("Pedro x (in)")
    ax.set_ylabel("Pedro y (in)")


def binned(ax, x, e, bins, color, label):
    idx = np.digitize(x, bins)
    mid, mean, std = [], [], []
    for i in range(1, len(bins)):
        s = e[idx == i]
        s = s[np.isfinite(s)]
        if len(s) >= 5:
            mid.append((bins[i - 1] + bins[i]) / 2)
            mean.append(s.mean())
            std.append(s.std())
    mid, mean, std = map(np.array, (mid, mean, std))
    ax.errorbar(mid, mean, yerr=std, color=color, marker="o", capsize=3, label=label, alpha=0.9)


def main(csv_path):
    csv_path = Path(csv_path)
    d = load(csv_path)
    out = csv_path.parent / ("analysis_" + csv_path.stem.split("_", 2)[-1])
    out.mkdir(exist_ok=True)
    g = good_frames(d)
    summary = []
    say = lambda s="": (summary.append(s), print(s))

    # ---- latency
    ls = lag_scan(d, g, np.arange(0, 0.31, 0.02))
    lag = float(ls.lag_s[ls.rms2d.idxmin()])
    say(f"## Latency\nBest lag between odo and vision frame: **{lag * 1000:.0f} ms** (rms2d {ls.rms2d.min():.2f} in)\n")
    tx, ty, th, valid = odo_at_capture(d, lag)
    d["truthX"], d["truthY"], d["truthH"], d["labelValid"] = tx, ty, th, valid
    E = d[d.index.isin(g.index) & valid].copy()
    say(f"Frames: {len(d)} total, {len(g)} good (>=3 tags, sane pose), {len(E)} with a valid capture-time label.\n")

    # ---- fits
    base = FixParams(pivot_z=PIVOT_H, fwd=0, left=0)
    TX, TY, TH = E.truthX.to_numpy(), E.truthY.to_numpy(), E.truthH.to_numpy()
    p_phys, sig_phys = fit_physics(E, TX, TY, base, ("bx", "by"), heading=TH)
    p_lock, sig_lock = fit_with_heading_lock(E, TX, TY, TH, base)
    # richer fit (shows identifiability problems): free tilt offset + camera offset
    p_full, sig_full = fit_physics(E, TX, TY, replace(base, fwd=0.3, left=0.3),
                                   ("dphi_deg", "bx", "by", "fwd", "left"), heading=TH, lock_k=1.0)

    # ---- outputs per method
    cur = current_fix(E)
    o_ph = physics_fix(E, p_phys, heading=TH)
    o_lk = physics_fix(E, p_lock, heading=TH, lock_k=1.0)
    est = {
        "raw": (E.visionX.to_numpy(), E.visionY.to_numpy(), E.visionHeading.to_numpy()),
        # what VisionResult actually carries: raw x ("DON'T SCREW WITH X") + corrected y
        "current": (cur.x_raw.where(E.status == "accepted").to_numpy(),
                    cur.y.where(E.status == "accepted").to_numpy(), E.visionHeading.to_numpy()),
        "physics": (o_ph.x.to_numpy(), o_ph.y.to_numpy(), o_ph.heading.to_numpy()),
        "locked": (o_lk.x.to_numpy(), o_lk.y.to_numpy(), TH.copy()),  # locked heading = trusted odo heading
    }
    err = {k: (v[0] - TX, v[1] - TY, np.degrees(wrap(v[2] - TH))) for k, v in est.items()}
    err["locked_visionheading"] = (err["locked"][0], err["locked"][1], np.degrees(wrap(o_lk.heading.to_numpy() - TH)))
    acc = (E.status == "accepted").to_numpy()
    for k in ("raw", "current", "physics", "locked"):
        E[f"{k}_x"], E[f"{k}_y"] = est[k][0], est[k][1]
        E[f"{k}_ex"], E[f"{k}_ey"] = err[k][0], err[k][1]

    def row(name, ex, ey, mask):
        ex, ey = ex[mask], ey[mask]
        ok = np.isfinite(ex) & np.isfinite(ey)
        ex, ey = ex[ok], ey[ok]
        return (f"| {name} | {len(ex)} | {ex.mean():+.2f} | {ex.std():.2f} | {ey.mean():+.2f} | {ey.std():.2f} | "
                f"{np.sqrt(np.mean(ex**2 + ey**2)):.2f} | {np.percentile(np.hypot(ex, ey), 90):.2f} |")

    hdr = "| method | n | x mean | x std | y mean | y std | rms 2D | p90 2D |\n|---|---|---|---|---|---|---|---|"
    say("## Position error vs odo at capture (inches)")
    say("Frames the current fixer accepts (apples to apples):\n\n" + hdr)
    for k in ("raw", "current", "physics", "locked"):
        say(row(LABELS[k], err[k][0], err[k][1], acc))
    say("\nAll good frames (current fixer rejects some, the new one need not):\n\n" + hdr)
    for k in ("raw", "physics", "locked"):
        say(row(LABELS[k], err[k][0], err[k][1], np.ones(len(E), bool)))
    say("\n## Heading error (deg)")
    for k, nm in (("raw", "raw/current (same)"), ("physics", "tilt-rotated yaw"), ("locked_visionheading", "tilt-rotated yaw + offset")):
        e = err[k][2] if k != "locked_visionheading" else err[k][2]
        say(f"- {nm}: mean {np.nanmean(e):+.2f}, std {np.nanstd(e):.2f}")

    # ---- static noise floor
    s = d[(d.timeMs > 205000) & (d.tagCount >= 3)]
    say("\n## Sensor noise floor (robot sitting still, last segment)")
    say(f"- {len(s)} frames, 7 tags @ {s.avgDist.mean():.0f} in: vision x std {s.visionX.std():.2f}, y std {s.visionY.std():.2f}, "
        f"heading std {np.degrees(s.visionHeading.std()):.2f} deg")
    say("- So Limelight *precision* is ~0.1-0.3 in; the 3-5 in errors are systematic (tilt/heading/bias), hence fixable.")

    # ---- heading coupling
    eh = np.radians(err["physics"][2])
    k_fit = np.linalg.lstsq((E.avgDist.to_numpy() * eh)[:, None], err["physics"][0] - err["physics"][0].mean(), rcond=None)[0][0]
    corr = np.corrcoef(err["physics"][0], err["physics"][2])[0, 1]
    say(f"\n## Heading <-> X coupling\ncorr(x error, heading error) = **{corr:+.2f}**; x error = {k_fit:+.2f} * avgDist * heading error "
        "(pure geometry: yaw error pivots the pose about the tags).")

    # ---- tilt truth
    ry, rz = E.visionY.to_numpy() - PIVOT_Y, E.visionZ.to_numpy() - PIVOT_H
    tilt_true = np.degrees(wrap(np.arctan2(-PIVOT_H, TY - PIVOT_Y) - np.arctan2(rz, ry)))
    tilt_ori = np.degrees(tilt_from_orientation(E))
    tilt_cur = cur.tilt_deg.to_numpy()
    say("\n## Hive tilt (deg), truth implied by odo y")
    say(f"- truth: mean {tilt_true.mean():.1f}, std {tilt_true.std():.1f} (hive never flipped this run; sat at ~28 deg)")
    say(f"- orientation-based estimate: error mean {np.mean(tilt_ori - tilt_true):+.1f}, std {np.std(tilt_ori - tilt_true):.1f}")
    ok = np.isfinite(tilt_cur)
    say(f"- current distance-solver: error mean {np.mean(tilt_cur[ok] - tilt_true[ok]):+.1f}, std {np.std(tilt_cur[ok] - tilt_true[ok]):.1f}")

    # ---- sigma calibration
    E["err2d_new"] = np.hypot(err["locked"][0], err["locked"][1])
    say("\n## Empirical error sigma of the new fixer (use for Fusion measurement noise)")
    say("| tags | dist (in) | n | x std | y std | mean LL stdX | mean LL stdY |\n|---|---|---|---|---|---|---|")
    E["tagBin"] = pd.cut(E.tagCount, [2, 3, 4, 8], labels=["3", "4", "5+"])
    E["distBin"] = pd.cut(E.avgDist, [0, 50, 60, 100], labels=["<50", "50-60", ">60"])
    sigma_rows = []
    for (tb, db), gr in E.groupby(["tagBin", "distBin"], observed=True):
        if len(gr) < 10:
            continue
        sx, sy = gr.locked_ex.std(), gr.locked_ey.std()
        sigma_rows.append((tb, db, len(gr), sx, sy))
        say(f"| {tb} | {db} | {len(gr)} | {sx:.2f} | {sy:.2f} | {gr.stdX.mean():.1f} | {gr.stdY.mean():.1f} |")

    # ---- fit report
    say("\n## Fitted parameters")
    say("| model | params | 1-sigma |\n|---|---|---|")
    for nm, p, sg, names in (("tilt-rotation (bias only)", p_phys, sig_phys, ("bx", "by")),
                             ("+ heading lock (RECOMMENDED)", p_lock, sig_lock, ("bx", "by")),
                             ("everything free (poorly identified)", p_full, sig_full, ("dphi_deg", "bx", "by", "fwd", "left"))):
        say(f"| {nm} | " + ", ".join(f"{n}={getattr(p, n):+.2f}" for n in names) + " | "
            + ", ".join(f"{n}±{sg[n]:.2f}" for n in names) + " |")
    say(f"\nheading_off_deg to ADD to tilt-rotated vision yaw: {p_lock.heading_off_deg:+.2f} deg")
    say(f"z_check (camera z after un-rotating): mean {o_lk.z_check.mean():.1f}, std {o_lk.z_check.std():.1f} in")

    # Cross-validation must run the SAME procedure that produced p_lock (bias fit + heading
    # offset, iterated): fitting bias-only without the offset is pessimistic on x.
    fold = contiguous_folds(len(E))
    cv = np.zeros((len(E), 2))
    for f in range(5):
        tr = fold != f
        pk, _ = fit_with_heading_lock(E[tr], TX[tr], TY[tr], TH[tr], base, lock_k=1.0)
        o = physics_fix(E[~tr], pk, heading=TH[~tr], lock_k=1.0)
        cv[~tr] = np.c_[o.x - TX[~tr], o.y - TY[~tr]]
    say(f"\n5-fold contiguous-block CV of the recommended fixer: rms x {np.sqrt(np.mean(cv[:, 0]**2)):.2f}, "
        f"rms y {np.sqrt(np.mean(cv[:, 1]**2)):.2f} (train std x {err['locked'][0].std():.2f}, y {err['locked'][1].std():.2f})")

    # ---- ML feasibility: does a ridge model find structure left in the residual?
    feats = pd.DataFrame({
        "dist": E.avgDist, "tags": E.tagCount, "tilt": tilt_ori, "zchk": o_lk.z_check.to_numpy(),
        "pitch": E.visionPitch, "roll": E.visionRoll, "sinH": np.sin(E.visionHeading), "cosH": np.cos(E.visionHeading),
        "speed": E.speed, "omega": E.odoOmega, "stdX": E.stdX, "stdY": E.stdY, "x": E.visionX, "y": E.visionY,
        "hdgErrProxy": np.degrees(wrap(E.visionHeading - E.odoHeading)),
    }).fillna(0)
    X = ((feats - feats.mean()) / feats.std().replace(0, 1)).to_numpy()
    X = np.c_[X, X**2, np.ones(len(X))]
    res = np.c_[err["locked"][0], err["locked"][1]]
    pred = np.zeros_like(res)
    for f in range(5):
        tr = fold != f
        A = X[tr]
        w = np.linalg.solve(A.T @ A + 30 * np.eye(A.shape[1]), A.T @ res[tr])
        pred[~tr] = X[~tr] @ w
    say(f"\n## ML feasibility (ridge on residual, block CV)\nrms x {np.sqrt(np.mean(res[:, 0]**2)):.2f} -> {np.sqrt(np.mean((res[:, 0]-pred[:, 0])**2)):.2f}, "
        f"rms y {np.sqrt(np.mean(res[:, 1]**2)):.2f} -> {np.sqrt(np.mean((res[:, 1]-pred[:, 1])**2)):.2f} "
        "(hdgErrProxy uses odo heading as a feature; legal at runtime).")

    json.dump({"lag_s": lag, "recommended": asdict(p_lock), "recommended_sigma": {n: float(v) for n, v in sig_lock.items()},
               "tilt_only": asdict(p_phys), "all_free": asdict(p_full),
               "sigma_table": [dict(tags=str(a), dist=str(b), n=n, x_std=float(x), y_std=float(y)) for a, b, n, x, y in sigma_rows]},
              open(out / "fit.json", "w"), indent=2)

    # ============================================================ FIGURES
    plt.rcParams.update({"figure.dpi": 110, "font.size": 9})
    t = E.t.to_numpy()

    # 1 field trajectories ------------------------------------------------------------------
    fig, axs = plt.subplots(2, 2, figsize=(13, 13))
    ax = axs[0, 0]; field_axes(ax, "Odo path (colour = time) + raw Limelight (grey)")
    ax.scatter(E.visionX, E.visionY, s=4, c=COLORS["raw"], alpha=0.5, label="raw vision")
    sc = ax.scatter(E.odoX, E.odoY, s=6, c=t, cmap="viridis"); plt.colorbar(sc, ax=ax, label="time (s)", fraction=0.04)
    ax.legend(loc="lower left")
    for ax, key, ttl in ((axs[0, 1], "current", "Odo vs CURRENT fixer (accepted frames)"),
                         (axs[1, 0], "physics", "Odo vs tilt-rotation fixer"),
                         (axs[1, 1], "locked", "Odo vs tilt-rotation + heading lock")):
        field_axes(ax, ttl)
        ax.scatter(E.truthX, E.truthY, s=5, c=COLORS["odo"], alpha=0.5, label="odo (at capture)")
        ex, ey = E[f"{key}_x"], E[f"{key}_y"]
        ax.scatter(ex, ey, s=5, c=COLORS[key], alpha=0.5, label=LABELS[key])
        ok = np.isfinite(ex) & np.isfinite(ey)
        ax.legend(loc="lower left")
        ax.text(2, 136, f"error std  x {np.nanstd(E[f'{key}_ex']):.2f}  y {np.nanstd(E[f'{key}_ey']):.2f} in", fontsize=9,
                bbox=dict(fc="w", alpha=0.8))
    fig.tight_layout(); fig.savefig(out / "01_field_paths.png"); plt.close(fig)

    # 2 error vectors -----------------------------------------------------------------------
    fig, axs = plt.subplots(1, 3, figsize=(18, 6.5))
    for ax, key in zip(axs, ("raw", "current", "locked")):
        field_axes(ax, f"{LABELS[key]}: odo -> estimate")
        ex, ey = E[f"{key}_ex"].to_numpy(), E[f"{key}_ey"].to_numpy()
        ok = np.isfinite(ex) & np.isfinite(ey)
        mag = np.hypot(ex, ey)
        q = ax.quiver(E.truthX[ok], E.truthY[ok], ex[ok], ey[ok], mag[ok], angles="xy", scale_units="xy", scale=1,
                      cmap="plasma", clim=(0, 20), width=0.003)
        std_ellipse(ax, ex[ok], ey[ok], 20, 20, COLORS[key])
        ax.text(20, 8, "1σ error ellipse", ha="center", fontsize=7)
        plt.colorbar(q, ax=ax, label="|error| (in)", fraction=0.046)
    fig.tight_layout(); fig.savefig(out / "02_field_error_vectors.png"); plt.close(fig)

    # 3 spatial heatmaps --------------------------------------------------------------------
    edges = np.arange(0, 145, 12)
    fig, axs = plt.subplots(2, 3, figsize=(16, 10))
    for r, key in enumerate(("current", "locked")):
        ex, ey = E[f"{key}_ex"].to_numpy(), E[f"{key}_ey"].to_numpy()
        mag = np.hypot(ex, ey)
        for c, (nm, fn, cmap, clim) in enumerate((("mean |error| (in)", lambda v: np.mean(v), "magma", (0, 15)),
                                                  ("error std (in)", lambda v: np.std(v) if len(v) > 2 else np.nan, "viridis", (0, 8)),
                                                  ("frames per cell", lambda v: len(v), "Blues", None))):
            grid = np.full((len(edges) - 1, len(edges) - 1), np.nan)
            for i in range(len(edges) - 1):
                for j in range(len(edges) - 1):
                    m = (E.truthX >= edges[i]) & (E.truthX < edges[i + 1]) & (E.truthY >= edges[j]) & (E.truthY < edges[j + 1]) & np.isfinite(mag)
                    if m.sum() >= 3:
                        grid[j, i] = fn(mag[m])
            ax = axs[r, c]
            im = ax.imshow(grid, origin="lower", extent=(0, 144, 0, 144), cmap=cmap, vmin=clim[0] if clim else None, vmax=clim[1] if clim else None)
            ax.axhline(PIVOT_Y, color="w", ls="--", lw=1)
            ax.set_title(f"{LABELS[key]}\n{nm}", fontsize=9); ax.set_xlabel("Pedro x"); ax.set_ylabel("Pedro y")
            plt.colorbar(im, ax=ax, fraction=0.046)
    fig.tight_layout(); fig.savefig(out / "03_field_error_heatmaps.png"); plt.close(fig)

    # 4 time series -------------------------------------------------------------------------
    fig, axs = plt.subplots(5, 1, figsize=(15, 15), sharex=True)
    for ax, (nm, tru, keys) in zip(axs[:2], (("X (in)", "truthX", "x"), ("Y (in)", "truthY", "y"))):
        ax.plot(t, E[tru], color=COLORS["odo"], lw=1.5, label="odo (at capture)")
        ax.plot(t, E[f"raw_{keys}"], ".", ms=2, color=COLORS["raw"], label="raw")
        ax.plot(t, E[f"current_{keys}"], ".", ms=3, color=COLORS["current"], label="current")
        ax.plot(t, E[f"locked_{keys}"], ".", ms=3, color=COLORS["locked"], label="new")
        ax.set_ylabel(nm); ax.legend(ncol=4, loc="upper right")
    ax = axs[2]
    ax.plot(t, np.degrees(E.truthH), color=COLORS["odo"], label="odo heading")
    ax.plot(t, np.degrees(E.visionHeading), ".", ms=2, color=COLORS["raw"], label="vision heading")
    ax.set_ylabel("heading (deg)"); ax.legend(ncol=2)
    for ax, (nm, a) in zip(axs[3:], (("X error (in)", "ex"), ("Y error (in)", "ey"))):
        for key in ("current", "locked"):
            e = pd.Series(E[f"{key}_{a}"].to_numpy(), index=t)
            ax.plot(t, e, ".", ms=2, color=COLORS[key], alpha=0.5)
            mu, sd = e.rolling(25, min_periods=8, center=True).mean(), e.rolling(25, min_periods=8, center=True).std()
            ax.plot(t, mu, color=COLORS[key], lw=1.5, label=LABELS[key] + " (rolling mean ±1σ)")
            ax.fill_between(t, mu - sd, mu + sd, color=COLORS[key], alpha=0.15)
        ax.axhline(0, color="k", lw=0.5); ax.set_ylabel(nm); ax.set_ylim(-20, 20); ax.legend(ncol=2, loc="upper right")
    axs[-1].set_xlabel("time (s)")
    fig.tight_layout(); fig.savefig(out / "04_timeseries.png"); plt.close(fig)

    # 5 error distributions -----------------------------------------------------------------
    fig, axs = plt.subplots(1, 3, figsize=(17, 5))
    for ax, (i, nm, rng) in zip(axs, ((0, "X error (in)", (-20, 20)), (1, "Y error (in)", (-25, 25)), (2, "heading error (deg)", (-15, 15)))):
        for key in ("raw", "current", "physics", "locked") if i < 2 else ("raw", "physics", "locked_visionheading"):
            e = err[key][i]
            e = e[np.isfinite(e)]
            c = COLORS.get(key, COLORS["locked"])
            ax.hist(e, bins=60, range=rng, histtype="step", lw=2, color=c, density=True,
                    label=f"{LABELS.get(key, 'tilt-rotated yaw')}: μ={e.mean():+.1f} σ={e.std():.1f}")
        ax.axvline(0, color="k", lw=0.5); ax.set_xlabel(nm); ax.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(out / "05_error_distributions.png"); plt.close(fig)

    # 6 error vs factors --------------------------------------------------------------------
    sp = E.speed.to_numpy()
    factors = [("avgDist (in)", E.avgDist.to_numpy(), np.arange(30, 90, 6)), ("tag count", E.tagCount.to_numpy(), np.arange(2.5, 8.5, 1)),
               ("speed (in/s)", sp, np.array([0, 2, 8, 15, 25, 40, 70])), ("|omega| (rad/s)", np.abs(E.odoOmega.to_numpy()), np.array([0, 0.1, 0.3, 0.7, 1.5, 4])),
               ("odo heading (deg)", np.degrees(E.truthH.to_numpy()), np.arange(-180, 181, 30)), ("true tilt (deg)", tilt_true, np.arange(15, 50, 4))]
    fig, axs = plt.subplots(2, 6, figsize=(24, 8))
    for c, (nm, xv, bins) in enumerate(factors):
        for r, (a, lab) in enumerate((("ex", "X error"), ("ey", "Y error"))):
            for key in ("current", "locked"):
                binned(axs[r, c], xv, E[f"{key}_{a}"].to_numpy(), bins, COLORS[key], LABELS[key])
            axs[r, c].axhline(0, color="k", lw=0.5); axs[r, c].set_xlabel(nm); axs[r, c].set_ylabel(lab + " mean±σ (in)")
    axs[0, 0].legend(fontsize=7)
    fig.tight_layout(); fig.savefig(out / "06_error_vs_factors.png"); plt.close(fig)

    # 7 tilt ---------------------------------------------------------------------------------
    fig, axs = plt.subplots(2, 2, figsize=(13, 10))
    ax = axs[0, 0]; ax.scatter(tilt_true, tilt_cur, s=5, c=COLORS["current"], alpha=0.5, label="current distance-solver")
    ax.scatter(tilt_true, tilt_ori, s=5, c=COLORS["locked"], alpha=0.5, label="orientation up-vector")
    ax.plot([10, 50], [10, 50], "k--"); ax.set_ylim(-50, 60); ax.set_xlabel("tilt implied by odo y (deg)"); ax.set_ylabel("estimated tilt (deg)")
    ax.legend(); ax.set_title("Tilt estimators vs truth")
    ax = axs[0, 1]; ax.plot(t, tilt_true, color=COLORS["odo"], label="truth (odo)")
    ax.plot(t, tilt_cur, ".", ms=3, color=COLORS["current"], label="distance-solver"); ax.plot(t, tilt_ori, ".", ms=3, color=COLORS["locked"], label="orientation")
    ax.set_ylim(-50, 60); ax.set_xlabel("time (s)"); ax.set_ylabel("tilt (deg)"); ax.legend(); ax.set_title("Hive tilt over the run (constant ~28°)")
    ax = axs[1, 0]; ax.hist(tilt_cur[ok] - tilt_true[ok], bins=60, range=(-60, 60), alpha=0.6, color=COLORS["current"], label="distance-solver error")
    ax.hist(tilt_ori - tilt_true, bins=60, range=(-60, 60), alpha=0.6, color=COLORS["locked"], label="orientation error"); ax.legend(); ax.set_xlabel("tilt error (deg)")
    ax = axs[1, 1]; ax.scatter(np.degrees(E.visionPitch), tilt_true, s=5, c=E.avgDist, cmap="viridis")
    ax.set_xlabel("raw Limelight pitch (deg)"); ax.set_ylabel("true tilt (deg)"); ax.set_title("raw pitch ≈ -tilt when facing perpendicular to hinge")
    fig.tight_layout(); fig.savefig(out / "07_tilt_estimators.png"); plt.close(fig)

    # 8 heading coupling ---------------------------------------------------------------------
    fig = plt.figure(figsize=(16, 5.5))
    ax = fig.add_subplot(1, 3, 1)
    sc = ax.scatter(np.degrees(eh), err["physics"][0], s=6, c=E.avgDist, cmap="viridis")
    xs = np.linspace(-10, 12, 10); ax.plot(xs, k_fit * np.radians(xs) * E.avgDist.mean(), "r-", label=f"x = {k_fit:.2f}·dist·Δθ")
    ax.set_xlabel("vision heading - odo heading (deg)"); ax.set_ylabel("X error of tilt-rotation fixer (in)"); ax.legend(); plt.colorbar(sc, ax=ax, label="avgDist")
    ax.set_title(f"X error is heading error (corr {corr:+.2f})")
    ax = fig.add_subplot(1, 3, 2)
    ax.scatter(np.degrees(eh), err["locked"][0], s=6, c="#188038", alpha=0.6, label="after heading lock")
    ax.set_xlabel("vision heading - odo heading (deg)"); ax.set_ylabel("X error (in)"); ax.legend(); ax.set_title(f"after heading lock: corr {np.corrcoef(err['locked'][0], err['physics'][2])[0, 1]:+.2f}, x std {err['locked'][0].std():.1f} (was {err['physics'][0].std():.1f})")
    ax = fig.add_subplot(1, 3, 3, projection="polar")
    h = np.histogram(d.odoHeading, bins=36, range=(-np.pi, np.pi))
    ax.bar((h[1][:-1] + h[1][1:]) / 2, h[0], width=2 * np.pi / 36, color="#1a73e8"); ax.set_title("heading coverage of this run\n(camera offset un-identifiable)")
    fig.tight_layout(); fig.savefig(out / "08_heading_coupling.png"); plt.close(fig)

    # 9 sigma calibration -------------------------------------------------------------------
    fig, axs = plt.subplots(1, 3, figsize=(17, 5))
    ax = axs[0]
    ax.scatter(E.stdX, np.abs(err["locked"][0]), s=5, alpha=0.4, label="x"); ax.scatter(E.stdY, np.abs(err["locked"][1]), s=5, alpha=0.4, label="y")
    ax.plot([0, 40], [0, 40], "k--"); ax.set_xlabel("Limelight reported std (in)"); ax.set_ylabel("|actual error| (in)"); ax.legend(); ax.set_title("LL stdMt1 vs reality (no relation)")
    ax = axs[1]
    for a, nm, c in (("locked_ex", "x", "#1a73e8"), ("locked_ey", "y", "#e8710a")):
        binned(ax, E.avgDist.to_numpy(), np.abs(E[a].to_numpy()), np.arange(30, 90, 8), c, f"|{nm} err| mean±σ")
    ax.set_xlabel("avgDist (in)"); ax.set_ylabel("|error| (in)"); ax.legend(); ax.set_title("new fixer error vs distance")
    ax = axs[2]
    for a, nm, c in (("locked_ex", "x", "#1a73e8"), ("locked_ey", "y", "#e8710a")):
        binned(ax, E.tagCount.to_numpy(), np.abs(E[a].to_numpy()), np.arange(2.5, 8.5, 1), c, f"|{nm} err| mean±σ")
    ax.set_xlabel("tag count"); ax.legend(); ax.set_title("new fixer error vs tags")
    fig.tight_layout(); fig.savefig(out / "09_sigma_calibration.png"); plt.close(fig)

    # 10 latency + 11 correlation --------------------------------------------------------------
    fig, axs = plt.subplots(1, 2, figsize=(16, 6.5), gridspec_kw={"width_ratios": [1, 1.6]})
    axs[0].plot(ls.lag_s * 1000, ls.rms2d, "o-"); axs[0].axvline(lag * 1000, color="r", ls="--")
    axs[0].set_xlabel("assumed vision latency (ms)"); axs[0].set_ylabel("rms 2D error (in)"); axs[0].set_title(f"Latency scan: best {lag * 1000:.0f} ms")
    cols = ["avgDist", "tagCount", "stdX", "stdY", "speed", "odoOmega", "visionPitch", "visionRoll", "visionZ"]
    C = E[cols].copy()
    C["tilt_true"] = tilt_true; C["tilt_ori"] = tilt_ori; C["hdg_err"] = err["physics"][2]
    C["x_err_phys"] = err["physics"][0]; C["y_err_phys"] = err["physics"][1]; C["x_err_cur"] = E.current_ex; C["y_err_cur"] = E.current_ey
    cm = C.corr()
    im = axs[1].imshow(cm, cmap="coolwarm", vmin=-1, vmax=1)
    axs[1].set_xticks(range(len(cm))); axs[1].set_xticklabels(cm.columns, rotation=60, ha="right"); axs[1].set_yticks(range(len(cm))); axs[1].set_yticklabels(cm.columns)
    for i in range(len(cm)):
        for j in range(len(cm)):
            axs[1].text(j, i, f"{cm.iloc[i, j]:.1f}", ha="center", va="center", fontsize=6)
    plt.colorbar(im, ax=axs[1], fraction=0.046); axs[1].set_title("Correlation matrix")
    fig.tight_layout(); fig.savefig(out / "10_latency_and_correlations.png"); plt.close(fig)

    # 12 rejection funnel --------------------------------------------------------------------
    fig, axs = plt.subplots(1, 2, figsize=(14, 5))
    vc = d.status.value_counts(); axs[0].barh(vc.index[::-1], vc.values[::-1], color="#1a73e8"); axs[0].set_title("Why current fixer drops frames (of %d)" % len(d))
    for i, v in enumerate(vc.values[::-1]): axs[0].text(v + 5, i, str(v), va="center")
    tb = d.groupby("tagCount").apply(lambda x: (x.status == "accepted").mean(), include_groups=False)
    axs[1].bar(tb.index, tb.values * 100, color="#188038"); axs[1].set_xlabel("tag count"); axs[1].set_ylabel("% accepted"); axs[1].set_title("Acceptance vs tag count")
    fig.tight_layout(); fig.savefig(out / "11_rejections.png"); plt.close(fig)

    (out / "summary.md").write_text("\n".join(summary), encoding="utf-8")
    print("wrote", out)


if __name__ == "__main__":
    main(sys.argv[1])
