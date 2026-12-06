---
name: ftc-loop-time
description: "Biobuzz FTC OpMode loop too slow (BozoAuto/BozoTeleOp): telemetry cost, I/O write budget, expensive reads; not general FTC."
---

Context: on branch testing/hardware-scheduler all hardware writes go through `hwScheduler/HWScheduler` on the loop thread (skill ftc-hw-scheduler); the loop calls `robot.scheduler.update(loopTimer.nanoseconds())` once per iteration. Telemetry shows "loop time" and "scheduler time"; `scheduler.getStatus()` (debug) lists per-device update totals and staleness.

## Slow loop from hardware

- Find the costly device in `scheduler.getStatus()` "total update time". Every non-bulk read (motor current, hub voltage, I2C color) is >= 2 ms per call on the loop thread: gate or cache it.
- Lower `HWScheduler.TELE_TARGET_LOOP_LENGTH` to defer low-score writes; devices past max staleness (and the drivetrain, max staleness 0) still write while `SOFT_SCHEDULING` is on.

## Slow loop compute (historical recipe, BozoAuto 2026-10)

1. **Throttle telemetry** — likeliest culprit (Panels + driver station). Gate `telemetryM.update(telemetry)` behind a `Timer` and `Tunables.telemetryIntervalMillis` (100). `Tunables.isDebugging` defaults true.
2. **Flywheel**: `getVelocity()` comes from the hub's bulk read; no caching needed in `Flywheel`.
3. **Pose**: call `follower.pose()` once per telemetry push; don't write `HandoffState.pose` every loop, only in `stop()`.
4. **Loop-time metric**: read the timer *before* reset so it includes telemetry cost; reset in `start()` so init time isn't reported.
5. Pinpoint I2C is read inside `follower.update()` on the loop thread.

## Verify

`./gradlew :TeamCode:compileDebugJavaWithJavac --offline -q` (~3s). On-robot timing must be checked by the user.
