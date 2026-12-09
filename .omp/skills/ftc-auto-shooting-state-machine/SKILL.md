---
name: ftc-auto-shooting-state-machine
description: "Changing how BozoAuto shoots (flywheel spin-up, margin gate, turret aim, launch feed timing) or adding hardware to the auto loop; not teleop aiming."
---

## Context

Autos extend `auto/AutoOpMode.java` (lifecycle) via `auto/BozoAuto.java` (route). The robot has TWO launchers: `robot.pollenLaunch` (flywheel, intake, transfer, **turret**) and `robot.nectarLaunch` (flywheel, intake, transfer, fixed: aimed by robot heading). Each owns its own `startLaunch()/updateLaunch()/isLaunching()` state machine (intake stop -> transfer open -> feed timer), so auto does not time the feed itself.

## How auto drives it

1. `AutoOpMode.loop()` order: `io.awaitNewCycle()`, `vision.update`, `follower.update()`, `ctx.update()`, `sequencer.update()`.
2. `AutoContext.update()` computes `Field.ScoringData` from `follower.localizer.state()` and, while `flywheelsOn`, calls `robot.updateAutoShoot(scoringData)` (turret angle, both flywheels at their ideal RPM for the pose, both launch machines, flower shake). When off it commands 0 RPM but still aims the turret and advances launch/flower. There is no fixed shoot RPM tunable any more.
3. `RobotSteps.spinUpFlywheels()` flips `flywheelsOn` (do it at the start so RPM converges while driving); `ShootStep` waits for `ctx.areFlywheelsWithinMargin()` (both flywheels: last commanded RPM > 0 and within `BozoAuto.FLYWHEEL_RPM_MARGIN`), then `startLaunch()` on both and finishes when neither `isLaunching()`.
4. Pickup steps use `ctx.intakeForward()` (both intakes); `ctx.shutOff()` closes both transfers, stops both intakes, flywheelsOn=false.
5. Nectar has no turret: shoot poses' HEADING must face the goal for it. Pollen shoots at any heading.

## Gotchas

- `Robot` has no aggregate loop except `updateAutoShoot`; anything that must run each loop goes through `AutoContext.update()`.
- `stopLaunch()` leaves the intake FORWARD; follow with `shutOff()` when parking.
- A shoot step has no timeout: a dead flywheel stalls the route until the 30 s cutoff.

## Verify

`JAVA_HOME=/usr/lib/jvm/java-21-openjdk ./gradlew -q --offline :TeamCode:compileDebugJavaWithJavac`. No hardware here: flag on-robot RPM/turret/timing as untested.
