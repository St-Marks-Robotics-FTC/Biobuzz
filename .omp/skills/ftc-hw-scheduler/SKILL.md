---
name: ftc-hw-scheduler
description: "Adding/changing hardware access in Biobuzz TeamCode (motors, servos, sensors, Pedro drivetrain) through hwScheduler/HWScheduler; loop/write-budget rules. Branch testing/hardware-scheduler uses only this (no IoThread)."
---

All hardware writes go through `teamcode/hwScheduler/HWScheduler`, on the OpMode loop thread. There is no I/O thread. Reads (encoders, current, voltage, digital sensors, color sensor, Pinpoint) happen directly where they are needed.

## Devices

- `SMotor(name, priority, hw)`, `SDualMotor`, `SServo`, `SDualServo`: `setPower/setPosition` only record the command; the scheduler writes it. Raw hardware is `motor.m` / `servo.s` (one-time config such as direction, zero-power behavior, run mode, and reads like `m.getVelocity()`).
- `SMecanum` (Pedro `Drivetrain` wrapping Pedro's `Mecanum`) is how the follower's wheel powers are scheduled; max staleness 0, so with soft scheduling a changed drive command is written every update. `Constants.create(scheduler)` builds the follower: `PinpointLocalizer` is read directly by `follower.update()`.
- New device type: subclass `Device` in the `hwScheduler` package: `getChange()` in [0,1] (0 = nothing to write), `write()`, set `estimatedUpdateLength` (ns). Subsystems construct it, then `scheduler.addDevice(device)`.
- Sensors that only read (`subsys/ProximitySensor`, `RevColorSensorV3`) are not scheduled.

## OpMode lifecycle

```java
robot = new Robot(hardwareMap);                 // hubs -> BulkCachingMode.AUTO, builds subsystems, scheduler.forceUpdate() writes init positions
robot.scheduler.setAutoLoopLength();            // autos only
follower = Constants.create(robot.scheduler);   // after Robot; its drivetrain is not part of the init forceUpdate
// loop(): logic first, then robot.scheduler.update(loopTimer.nanoseconds()) with the time already spent (ns)
// stop(): final commands, then robot.scheduler.forceUpdate() (writes every device now, ignores the budget)
```

`update()` writes by score = `priority * change * (1 + staleness / STALENESS_REDUCTION)` in what is left of `TELE_TARGET_LOOP_LENGTH` (20 ms) / `AUTO_TARGET_LOOP_LENGTH` (25 ms); devices past `maxStaleness` (default 100 ms) are forced through while `SOFT_SCHEDULING` is on (always in auto). A device whose `getChange()` is 0 is never written, so initial positions need `forceUpdate()` (Robot's constructor does it). `scheduler.update` returns its own duration in ms; `scheduler.getStatus()` is a per-device report (debug only).

## Cost rules

- Every read the hub cannot answer from the bulk cache (motor current, hub voltage, I2C color sensor) is >= 1 Lynx command (~2 ms) per call. Cache or gate them: `Robot.getExpansionHubVoltage()` re-reads at most every 100 ms; intakes read current only on their power-save check interval; `IntakePollen.ballCount()` reads current once.
- Encoder velocity/position and digital inputs come from the bulk read (AUTO mode) and are cheap.
- No write deadbands: any nonzero change is a write candidate (matches old master).

## Verify

`JAVA_HOME=/usr/lib/jvm/java-21-openjdk ./gradlew :TeamCode:compileDebugJavaWithJavac --offline -q` (system JDK 27 breaks Gradle 9.1 build-script compilation). On-robot timing must be checked by the user.
