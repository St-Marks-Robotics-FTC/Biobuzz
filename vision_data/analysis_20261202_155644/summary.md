## Latency
Best lag between odo and vision frame: **120 ms** (rms2d 4.68 in)

Frames: 1533 total, 1134 good (>=3 tags, sane pose), 1071 with a valid capture-time label.

## Position error vs odo at capture (inches)
Frames the current fixer accepts (apples to apples):

| method | n | x mean | x std | y mean | y std | rms 2D | p90 2D |
|---|---|---|---|---|---|---|---|
| raw Limelight | 884 | -2.87 | 3.62 | -25.31 | 3.80 | 26.00 | 30.22 |
| current fixer (Vision.java) | 884 | -2.87 | 3.62 | -0.29 | 9.96 | 10.98 | 10.70 |
| tilt-rotation fixer | 884 | +0.03 | 3.62 | -0.19 | 2.60 | 4.46 | 5.31 |
| tilt-rotation + heading lock | 884 | +0.13 | 1.38 | -0.29 | 2.75 | 3.09 | 4.10 |

All good frames (current fixer rejects some, the new one need not):

| method | n | x mean | x std | y mean | y std | rms 2D | p90 2D |
|---|---|---|---|---|---|---|---|
| raw Limelight | 1071 | -2.89 | 3.77 | -25.61 | 4.87 | 26.50 | 31.00 |
| tilt-rotation fixer | 1071 | +0.01 | 3.77 | -0.00 | 2.78 | 4.68 | 6.26 |
| tilt-rotation + heading lock | 1071 | +0.01 | 1.62 | -0.12 | 2.88 | 3.30 | 4.34 |

## Heading error (deg)
- raw/current (same): mean +1.65, std 4.49
- tilt-rotated yaw: mean +1.29, std 3.05
- tilt-rotated yaw + offset: mean +0.48, std 3.05

## Sensor noise floor (robot sitting still, last segment)
- 159 frames, 7 tags @ 50 in: vision x std 0.10, y std 0.27, heading std 0.11 deg
- So Limelight *precision* is ~0.1-0.3 in; the 3-5 in errors are systematic (tilt/heading/bias), hence fixable.

## Heading <-> X coupling
corr(x error, heading error) = **-0.93**; x error = -1.06 * avgDist * heading error (pure geometry: yaw error pivots the pose about the tags).

## Hive tilt (deg), truth implied by odo y
- truth: mean 28.1, std 3.8 (hive never flipped this run; sat at ~28 deg)
- orientation-based estimate: error mean +2.0, std 3.3
- current distance-solver: error mean -4.7, std 14.9

## Empirical error sigma of the new fixer (use for Fusion measurement noise)
| tags | dist (in) | n | x std | y std | mean LL stdX | mean LL stdY |
|---|---|---|---|---|---|---|
| 3 | <50 | 78 | 1.16 | 2.57 | 11.1 | 26.0 |
| 3 | 50-60 | 48 | 1.24 | 2.63 | 12.2 | 23.9 |
| 3 | >60 | 60 | 1.61 | 1.70 | 11.6 | 29.1 |
| 4 | <50 | 25 | 3.94 | 3.05 | 11.7 | 25.3 |
| 4 | 50-60 | 326 | 1.35 | 2.68 | 12.8 | 19.2 |
| 4 | >60 | 233 | 1.22 | 2.20 | 14.9 | 17.6 |
| 5+ | <50 | 10 | 3.03 | 2.20 | 10.2 | 24.0 |
| 5+ | 50-60 | 291 | 1.91 | 2.65 | 11.1 | 15.1 |

## Fitted parameters
| model | params | 1-sigma |
|---|---|---|
| tilt-rotation (bias only) | bx=-2.90, by=+2.02 | bx±0.14, by±0.13 |
| + heading lock (RECOMMENDED) | bx=-2.49, by=+2.45 | bx±0.08, by±0.10 |
| everything free (poorly identified) | dphi_deg=+6.76, bx=-2.84, by=+8.36, fwd=+1.20, left=+1.27 | dphi_deg±2.13, bx±0.19, by±1.58, fwd±0.23, left±0.19 |

heading_off_deg to ADD to tilt-rotated vision yaw: -0.82 deg
z_check (camera z after un-rotating): mean -43.5, std 3.6 in

5-fold contiguous-block CV of the recommended fixer: rms x 1.65, rms y 3.51 (train std x 1.62, y 2.88)

## ML feasibility (ridge on residual, block CV)
rms x 1.62 -> 1.20, rms y 2.88 -> 4.55 (hdgErrProxy uses odo heading as a feature; legal at runtime).