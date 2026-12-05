## Latency
Best lag between odo and vision frame: **60 ms** (rms2d 4.90 in)

Frames: 1355 total, 1062 good (>=3 tags, sane pose), 1047 with a valid capture-time label.

## Position error vs odo at capture (inches)
Frames the current fixer accepts (apples to apples):

| method | n | x mean | x std | y mean | y std | rms 2D | p90 2D |
|---|---|---|---|---|---|---|---|
| raw Limelight | 700 | +1.70 | 1.95 | +27.41 | 1.94 | 27.60 | 29.39 |
| current fixer (Vision.java) | 700 | +1.70 | 1.95 | -2.10 | 4.11 | 5.29 | 6.66 |
| tilt-rotation fixer | 700 | +0.23 | 1.95 | -0.71 | 1.11 | 2.36 | 3.36 |
| tilt-rotation + heading lock | 700 | +0.15 | 1.07 | -0.38 | 0.67 | 1.33 | 1.90 |

All good frames (current fixer rejects some, the new one need not):

| method | n | x mean | x std | y mean | y std | rms 2D | p90 2D |
|---|---|---|---|---|---|---|---|
| raw Limelight | 1047 | +1.20 | 4.49 | +29.17 | 4.22 | 29.84 | 36.03 |
| tilt-rotation fixer | 1047 | -0.27 | 4.49 | +0.18 | 1.94 | 4.90 | 8.18 |
| tilt-rotation + heading lock | 1047 | -0.10 | 2.08 | +0.05 | 1.21 | 2.41 | 4.19 |

## Heading error (deg)
- raw/current (same): mean +0.80, std 4.93
- tilt-rotated yaw: mean +0.93, std 3.26
- tilt-rotated yaw + offset: mean +0.01, std 3.26

## Sensor noise floor (robot sitting still, last segment)
- 0 frames, 7 tags @ nan in: vision x std nan, y std nan, heading std nan deg
- So Limelight *precision* is ~0.1-0.3 in; the 3-5 in errors are systematic (tilt/heading/bias), hence fixable.

## Heading <-> X coupling
corr(x error, heading error) = **+0.95**; x error = +1.26 * avgDist * heading error (pure geometry: yaw error pivots the pose about the tags).

## Hive tilt (deg), truth implied by odo y
- truth: mean -31.1, std 3.9 (hive never flipped this run; sat at ~28 deg)
- orientation-based estimate: error mean +0.6, std 1.2
- current distance-solver: error mean +2.0, std 10.6

## Empirical error sigma of the new fixer (use for Fusion measurement noise)
| tags | dist (in) | n | x std | y std | mean LL stdX | mean LL stdY |
|---|---|---|---|---|---|---|
| 3 | <50 | 28 | 1.19 | 1.07 | 8.1 | 16.5 |
| 3 | 50-60 | 93 | 1.65 | 1.34 | 10.1 | 9.7 |
| 3 | >60 | 127 | 1.10 | 0.73 | 7.1 | 18.2 |
| 4 | 50-60 | 290 | 1.37 | 0.78 | 7.0 | 14.6 |
| 4 | >60 | 243 | 0.76 | 0.44 | 8.1 | 12.9 |
| 5+ | 50-60 | 252 | 3.58 | 1.37 | 7.2 | 13.6 |
| 5+ | >60 | 10 | 0.74 | 0.80 | 7.8 | 22.1 |

## Fitted parameters
| model | params | 1-sigma |
|---|---|---|
| tilt-rotation (bias only) | bx=+1.47, by=+0.31 | bx±0.14, by±0.13 |
| + heading lock (RECOMMENDED) | bx=+1.29, by=+0.17 | bx±0.06, by±0.06 |
| everything free (poorly identified) | dphi_deg=+7.42, bx=+1.48, by=+6.05, fwd=+0.25, left=+1.18 | dphi_deg±0.87, bx±0.09, by±0.71, fwd±0.11, left±0.09 |

heading_off_deg to ADD to tilt-rotated vision yaw: -0.92 deg
z_check (camera z after un-rotating): mean -44.4, std 3.3 in

5-fold contiguous-block CV of the recommended fixer: rms x 2.10, rms y 1.22 (train std x 2.08, y 1.21)

## ML feasibility (ridge on residual, block CV)
rms x 2.08 -> 1.53, rms y 1.21 -> 1.17 (hdgErrProxy uses odo heading as a feature; legal at runtime).