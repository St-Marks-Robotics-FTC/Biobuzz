## Latency
Best lag between odo and vision frame: **180 ms** (rms2d 4.88 in)

Frames: 1476 total, 1249 good (>=3 tags, sane pose), 1209 with a valid capture-time label.

## Position error vs odo at capture (inches)
Frames the current fixer accepts (apples to apples):

| method | n | x mean | x std | y mean | y std | rms 2D | p90 2D |
|---|---|---|---|---|---|---|---|
| raw Limelight | 1186 | -1.56 | 4.31 | -27.78 | 4.16 | 28.46 | 34.89 |
| current fixer (Vision.java) | 1186 | -1.56 | 4.31 | +1.67 | 6.01 | 7.74 | 11.74 |
| tilt-rotation fixer | 1186 | -0.48 | 4.31 | -0.15 | 1.97 | 4.76 | 8.53 |
| tilt-rotation + heading lock | 1186 | -0.07 | 2.16 | -0.08 | 1.61 | 2.69 | 4.30 |

All good frames (current fixer rejects some, the new one need not):

| method | n | x mean | x std | y mean | y std | rms 2D | p90 2D |
|---|---|---|---|---|---|---|---|
| raw Limelight | 1209 | -1.58 | 4.43 | -27.85 | 4.30 | 28.57 | 34.97 |
| tilt-rotation fixer | 1209 | -0.49 | 4.43 | -0.16 | 1.98 | 4.88 | 8.57 |
| tilt-rotation + heading lock | 1209 | -0.10 | 2.26 | -0.09 | 1.64 | 2.79 | 4.40 |

## Heading error (deg)
- raw/current (same): mean +3.28, std 4.22
- tilt-rotated yaw: mean +2.49, std 3.27
- tilt-rotated yaw + offset: mean +0.48, std 3.27

## Sensor noise floor (robot sitting still, last segment)
- 585 frames, 7 tags @ 58 in: vision x std 23.03, y std 13.35, heading std 45.95 deg
- So Limelight *precision* is ~0.1-0.3 in; the 3-5 in errors are systematic (tilt/heading/bias), hence fixable.

## Heading <-> X coupling
corr(x error, heading error) = **-0.90**; x error = -0.79 * avgDist * heading error (pure geometry: yaw error pivots the pose about the tags).

## Hive tilt (deg), truth implied by odo y
- truth: mean 30.1, std 3.7 (hive never flipped this run; sat at ~28 deg)
- orientation-based estimate: error mean -0.5, std 1.0
- current distance-solver: error mean -0.6, std 5.5

## Empirical error sigma of the new fixer (use for Fusion measurement noise)
| tags | dist (in) | n | x std | y std | mean LL stdX | mean LL stdY |
|---|---|---|---|---|---|---|
| 3 | <50 | 29 | 1.41 | 1.26 | 5.1 | 9.7 |
| 3 | 50-60 | 309 | 1.45 | 1.41 | 5.9 | 5.2 |
| 3 | >60 | 81 | 2.04 | 1.44 | 10.1 | 12.0 |
| 4 | <50 | 10 | 2.04 | 1.46 | 5.6 | 10.6 |
| 4 | 50-60 | 253 | 1.95 | 1.40 | 8.4 | 10.1 |
| 4 | >60 | 222 | 1.38 | 0.98 | 9.4 | 11.3 |
| 5+ | 50-60 | 292 | 3.08 | 1.48 | 7.2 | 10.4 |

## Fitted parameters
| model | params | 1-sigma |
|---|---|---|
| tilt-rotation (bias only) | bx=-1.09, by=-0.01 | bx±0.14, by±0.12 |
| + heading lock (RECOMMENDED) | bx=-1.05, by=-0.07 | bx±0.07, by±0.06 |
| everything free (poorly identified) | dphi_deg=-10.13, bx=-1.28, by=-7.12, fwd=+1.72, left=+1.64 | dphi_deg±0.80, bx±0.10, by±0.68, fwd±0.11, left±0.10 |

heading_off_deg to ADD to tilt-rotated vision yaw: -2.01 deg
z_check (camera z after un-rotating): mean -44.5, std 3.3 in

5-fold contiguous-block CV of the recommended fixer: rms x 2.36, rms y 1.75 (train std x 2.26, y 1.64)

## ML feasibility (ridge on residual, block CV)
rms x 2.26 -> 2.16, rms y 1.64 -> 1.34 (hdgErrProxy uses odo heading as a feature; legal at runtime).