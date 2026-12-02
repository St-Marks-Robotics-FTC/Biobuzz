"""
Turn VisionTuner CSV(s) into a training table for a "raw vision -> corrected pose" model.

USAGE:  python limelight/build_ml_dataset.py vision_data/vision_tuner_*.csv  [--lag 0.12]
OUTPUT: vision_data/ml/vision_ml_dataset.csv  and  vision_data/ml/schema.json

One row per Limelight frame (rejected frames included; filter with `label_valid` and `usable`).
Column groups (see schema.json for the exact lists):
  meta      - run, row_id, timeMs, segment, cv_fold, status, flags
  features  - ONLY what the robot knows at runtime when the frame arrives
  baselines - outputs of the current fixer and of the physics fixer (learn the residual on top of these)
  labels    - odo interpolated at capture time (NOT ground truth; odo origin/drift is baked in)
  targets   - label - baseline, in robot-friendly units (inches, radians)

Rules that keep the model honest:
  * Never put odoX/odoY in the features of a model that is meant to REPLACE odo: it would learn y = odo.
    They live in `prior_*` columns for a fusion-style model only.
  * Split by `run` then by `cv_fold` (contiguous time blocks). Random row splits leak: neighbouring
    frames are near-duplicates.
"""
import argparse
import json
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).parent))
from vision_model import (FixParams, contiguous_folds, current_fix, fit_physics, good_frames, heading_offset_deg,  # noqa: E402
                          load, odo_at_capture, physics_fix, tilt_from_orientation, wrap)

PIVOT_H = 43.95
SEGMENT_GAP_MS = 1000  # a pause in logging this long starts a new segment (robot was out of view / not recording)


def build_run(path, lag_s):
    d = load(path)
    run = Path(path).stem
    tx, ty, th, valid = odo_at_capture(d, lag_s)
    g = good_frames(d)
    in_good = d.index.isin(g.index)

    # runtime features ---------------------------------------------------------------------------------
    f = pd.DataFrame(index=d.index)
    f["vis_x"], f["vis_y"], f["vis_z"] = d.visionX, d.visionY, d.visionZ
    f["vis_heading"], f["vis_pitch"], f["vis_roll"] = d.visionHeading, d.visionPitch, d.visionRoll
    f["vis_sin_h"], f["vis_cos_h"] = np.sin(d.visionHeading), np.cos(d.visionHeading)
    f["tag_count"], f["avg_dist"] = d.tagCount, d.avgDist
    f["ll_std_x"], f["ll_std_y"] = d.stdX, d.stdY
    f["tilt_ori_deg"] = np.degrees(tilt_from_orientation(d))
    f["tilt_solver_deg"] = d.hiveTiltDeg          # current distance solver; NaN if it bailed out early
    f["pitch_err_deg"] = d.pitchErrDeg
    f["odo_heading"] = d.odoHeading               # now-heading (what Pedro reports when the frame arrives)
    f["odo_vx"], f["odo_vy"], f["odo_omega"], f["odo_speed"] = d.odoVx, d.odoVy, d.odoOmega, d.speed
    f["hdg_diff"] = wrap(d.visionHeading - d.odoHeading)  # vision-minus-odo yaw: drives the x error (corr -0.93)
    f["alliance_blue"] = (d.alliance == "BLUE").astype(int)

    # labels -----------------------------------------------------------------------------------------
    lab = pd.DataFrame({"label_x": tx, "label_y": ty, "label_heading": th}, index=d.index)
    lab.loc[~valid, :] = np.nan

    # baselines: fit the physics fixer on this run's valid good frames --------------------------------
    m = in_good & valid
    base = FixParams(pivot_z=PIVOT_H, fwd=0, left=0)
    p, _ = fit_physics(d[m], tx[m], ty[m], base, ("bx", "by"), heading=th[m], lock_k=1.0)
    p = replace(p, heading_off_deg=-heading_offset_deg(d[m], tx[m], th[m], p))
    ph = physics_fix(d, p, heading=th, lock_k=1.0)   # label-time heading: a training-time simplification
    ph.loc[~valid, :] = np.nan
    cur = current_fix(d)
    cur_acc = d.status == "accepted"
    b = pd.DataFrame({
        "base_phys_x": ph.x, "base_phys_y": ph.y, "base_phys_heading": ph.heading, "base_phys_zcheck": ph.z_check,
        "base_cur_x": d.fixedX, "base_cur_y": d.fixedY, "base_cur_full_x": d.fullX,
    }, index=d.index)

    t = pd.DataFrame({
        "target_res_raw_x": lab.label_x - d.visionX, "target_res_raw_y": lab.label_y - d.visionY,
        "target_res_raw_heading": wrap(lab.label_heading - d.visionHeading),
        "target_res_phys_x": lab.label_x - b.base_phys_x, "target_res_phys_y": lab.label_y - b.base_phys_y,
    }, index=d.index)

    seg = (d.timeMs.diff().fillna(0) > SEGMENT_GAP_MS).cumsum()
    meta = pd.DataFrame({
        "run": run, "row_id": np.arange(len(d)), "timeMs": d.timeMs, "segment": seg,
        "status": d.status, "accepted_by_current": cur_acc.astype(int),
        "good_frame": in_good.astype(int),          # >=3 tags, sane pose: the frames worth fitting
        "label_valid": valid.astype(int),           # capture-time odo is bracketed by log rows <=250ms apart
        "stationary": (d.speed < 2).astype(int),
    }, index=d.index)
    meta["usable"] = (meta.good_frame & meta.label_valid).astype(int)
    meta["cv_fold"] = -1
    u = meta.usable == 1
    meta.loc[u, "cv_fold"] = contiguous_folds(int(u.sum()))
    prior = pd.DataFrame({"prior_odo_x": d.odoX, "prior_odo_y": d.odoY}, index=d.index)
    return pd.concat([meta, f, prior, b, lab, t], axis=1), p


def schema(df):
    cols = list(df.columns)
    pick = lambda pre: [c for c in cols if c.startswith(pre)]
    meta = ["run", "row_id", "timeMs", "segment", "status", "accepted_by_current", "good_frame", "label_valid",
            "stationary", "usable", "cv_fold"]
    feats = [c for c in cols if c not in meta and not c.startswith(("prior_", "base_", "label_", "target_"))]
    return {
        "meta": meta,
        "features_vision_only": [c for c in feats if not c.startswith("odo_") and c not in ("hdg_diff",)],
        "features_runtime_all": feats,
        "prior_columns_do_not_use_in_odo_replacement_model": pick("prior_"),
        "baselines": pick("base_"),
        "labels": pick("label_"),
        "targets": pick("target_"),
        "recommended_task": {
            "inputs": "features_runtime_all", "targets": ["target_res_phys_x", "target_res_phys_y"],
            "filter": "usable == 1", "split": "leave one cv_fold out (and leave one run out when >1 run)",
            "prediction": "label ~ base_phys + model(features)",
            "note": "On the first run a ridge model cut x residual rms 1.8->1.2 in but did NOT help y: more runs needed.",
        },
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csvs", nargs="+")
    ap.add_argument("--lag", type=float, default=0.12, help="vision latency in s (analyze_vision_tuner.py finds it)")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    parts = []
    for path in a.csvs:
        df, p = build_run(path, a.lag)
        print(f"{Path(path).name}: {len(df)} rows, usable {int(df.usable.sum())}, fit bx={p.bx:+.2f} by={p.by:+.2f} "
              f"heading_off={p.heading_off_deg:+.2f}")
        parts.append(df)
    out = pd.concat(parts, ignore_index=True)
    out_dir = Path(a.out) if a.out else Path(a.csvs[0]).parent / "ml"
    out_dir.mkdir(exist_ok=True)
    out.to_csv(out_dir / "vision_ml_dataset.csv", index=False, float_format="%.6g")
    json.dump(schema(out), open(out_dir / "schema.json", "w"), indent=2)
    print("wrote", out_dir / "vision_ml_dataset.csv", out.shape)


if __name__ == "__main__":
    main()
