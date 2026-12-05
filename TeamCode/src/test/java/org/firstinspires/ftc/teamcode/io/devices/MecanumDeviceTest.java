package org.firstinspires.ftc.teamcode.io.devices;

import org.firstinspires.ftc.teamcode.io.core.IoDevice;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

public class MecanumDeviceTest {
    private static final double EPS = 1e-12;

    /** a drivetrain that records the last thing the device told it */
    private static final class FakeDrivetrain {
        final List<String> calls = new ArrayList<>();
        DrivePowers lastPowers = null;
        boolean lastBrake = false;

        final Drivetrain drivetrain = (Drivetrain) Proxy.newProxyInstance(
                Drivetrain.class.getClassLoader(), new Class<?>[]{Drivetrain.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "drive":
                            calls.add("drive");
                            lastPowers = (DrivePowers) args[0];
                            lastBrake = (Boolean) args[1];
                            return null;
                        case "stop":
                            calls.add("stop");
                            lastBrake = args.length == 1 ? (Boolean) args[0] : false;
                            return null;
                        default:
                            throw new UnsupportedOperationException(method.getName());
                    }
                });
    }

    private final List<IoDevice> devices = new ArrayList<>();
    private final FakeDrivetrain hw = new FakeDrivetrain();

    private MecanumDevice mecanum(boolean manualBrakeMode) {
        return new MecanumDevice(devices::add, hw.drivetrain, manualBrakeMode);
    }

    private MecanumDevice mecanum() {
        return mecanum(false);
    }

    // If this fails: a robot that has not been commanded wastes a write, or the device is not registered as the drivetrain
    @Test
    public void startsStoppedWithNothingToWriteAndNoHardwareCalls() {
        MecanumDevice d = mecanum();
        assertEquals(0, d.pendingChange(), 0);
        assertEquals(MecanumDevice.NAME, d.name());
        assertEquals(1, devices.size());
        assertEquals(0, hw.calls.size());
    }

    // If this fails: drive() touches hardware from the loop thread, or the powers/brake flag are lost on the way
    @Test
    public void driveIsPendingUntilWrittenThenReachesTheDrivetrain() {
        MecanumDevice d = mecanum();
        DrivePowers powers = new DrivePowers(0.5, -0.25, 0.1);
        d.drive(powers, true);
        assertEquals(0, hw.calls.size());
        assertEquals(1, d.pendingChange(), 0); // leaving the stopped state is always a full-score change
        d.write();
        assertEquals(1, hw.calls.size());
        assertEquals("drive", hw.calls.get(0));
        assertSame(powers, hw.lastPowers);
        assertEquals(true, hw.lastBrake);
        assertEquals(0, d.pendingChange(), 0);
    }

    // If this fails: stopping after driving is scored as a tiny change, so the wheels keep spinning past the write budget
    @Test
    public void stopAfterDrivingIsAFullScoreChangeAndCallsStop() {
        MecanumDevice d = mecanum();
        d.drive(new DrivePowers(0.01, 0, 0), false);
        d.write();
        d.stop(true);
        assertEquals(1, d.pendingChange(), 0);
        d.write();
        assertEquals("stop", hw.calls.get(hw.calls.size() - 1));
        assertEquals(true, hw.lastBrake);
        assertEquals(0, d.pendingChange(), 0);
    }

    // If this fails: stop() without an argument ignores the configured manual brake mode
    @Test
    public void plainStopUsesTheConfiguredBrakeMode() {
        for (boolean manual : new boolean[]{false, true}) {
            hw.calls.clear();
            MecanumDevice d = mecanum(manual);
            d.drive(new DrivePowers(1, 0, 0), false);
            d.write();
            d.stop();
            d.write();
            assertEquals("brake, manual " + manual, manual, hw.lastBrake);
            devices.clear();
        }
    }

    // If this fails: repeating the same stop every loop costs a four-motor write each time
    @Test
    public void repeatingTheSameStopIsFree() {
        MecanumDevice d = mecanum();
        d.stop(false);
        assertEquals(0, d.pendingChange(), 0);
        d.stop(false);
        assertEquals(0, d.pendingChange(), 0);
    }

    // If this fails: switching between brake and float while stopped never reaches the motors
    @Test
    public void brakeFlagChangeAloneIsAFullScoreChange() {
        MecanumDevice d = mecanum();
        d.stop(true);
        assertEquals(1, d.pendingChange(), 0);
    }

    // If this fails: the write score is not the biggest axis change halved, so reversal does not score 1
    @Test
    public void pendingChangeIsLargestAxisChangeHalved() {
        MecanumDevice d = mecanum();
        d.drive(new DrivePowers(0, 0, 0), false);
        d.write();
        d.drive(new DrivePowers(0.2, -0.6, 0.4), false);
        assertEquals(0.3, d.pendingChange(), EPS);
        d.write();
        d.drive(new DrivePowers(-0.2, 0.6, 0.4), false);
        assertEquals(0.6, d.pendingChange(), EPS);
        d.write();
        d.drive(new DrivePowers(1, 0, 0), false);
        d.write();
        d.drive(new DrivePowers(-1, 0, 0), false);
        assertEquals(1, d.pendingChange(), EPS);
    }

    // If this fails: driving at the same powers again costs a write, or a change below the lowest score is lost
    @Test
    public void identicalPowersAreNotRewritten() {
        MecanumDevice d = mecanum();
        d.drive(new DrivePowers(0.3, 0.3, 0.3), false);
        d.write();
        d.drive(new DrivePowers(0.3, 0.3, 0.3), false);
        assertEquals(0, d.pendingChange(), 0);
    }

    // If this fails: a null command is stored and crashes later on the I/O thread
    @Test(expected = IllegalArgumentException.class)
    public void driveRejectsNullPowers() {
        mecanum().drive(null, false);
    }

    // If this fails: telemetry shows what the motors got instead of the newest command (or drops a field)
    @Test
    public void debugShowsTheNewestCommandNotTheWrittenOne() {
        MecanumDevice d = mecanum();
        d.drive(new DrivePowers(0.1, 0.2, 0.3), true);
        Map<String, Object> debug = d.debug();
        assertEquals(false, debug.get("stop"));
        assertEquals(true, debug.get("brake"));
        assertEquals(0.1, (Double) debug.get("forward"), 0);
        assertEquals(0.2, (Double) debug.get("strafe"), 0);
        assertEquals(0.3, (Double) debug.get("turn"), 0);
    }
}
