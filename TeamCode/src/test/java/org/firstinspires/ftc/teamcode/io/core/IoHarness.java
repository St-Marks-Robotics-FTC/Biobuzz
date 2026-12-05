package org.firstinspires.ftc.teamcode.io.core;

import org.firstinspires.ftc.teamcode.testutil.FakeColorSensor;
import org.firstinspires.ftc.teamcode.testutil.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.testutil.FakeHub;
import org.firstinspires.ftc.teamcode.testutil.FakeMotor;
import org.firstinspires.ftc.teamcode.testutil.FakePin;
import org.firstinspires.ftc.teamcode.testutil.FakeServo;

/**
 * An {@link IoThread} over fake hardware that is never started: build subsystems on {@link #io}, then call
 * {@link #cycle()} to run one I/O cycle (reads, then writes) on the test thread.
 */
public final class IoHarness {
    public final FakeHardwareMap hardware = FakeHardwareMap.create();
    public final IoThread io = new IoThread(hardware);

    /** runs every due read and every pending write once, like one I/O cycle */
    public void cycle() { io.runFirstCycle(); }

    public FakeMotor motor(String name) { return hardware.fake(FakeMotor.class, name); }

    public FakeServo servo(String name) { return hardware.fake(FakeServo.class, name); }

    public FakePin pin(String name) { return hardware.fake(FakePin.class, name); }

    public FakeColorSensor color(String name) { return hardware.fake(FakeColorSensor.class, name); }

    public FakeHub hub(String name) { return hardware.fake(FakeHub.class, name); }
}
