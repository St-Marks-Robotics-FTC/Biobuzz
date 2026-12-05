package org.firstinspires.ftc.teamcode.io.devices;

import org.firstinspires.ftc.teamcode.io.core.IoDevice;
import org.firstinspires.ftc.teamcode.io.core.ReadPeriod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

public class MotorDeviceTest {
    private static final long MS = 1_000_000L;
    private static final double EPS = 1e-12;

    /** a motor that records every call the device makes; the test sets what encoder and current reads return */
    private static final class FakeMotor {
        DcMotorSimple.Direction direction = null;
        DcMotor.RunMode mode = null;
        DcMotor.ZeroPowerBehavior zeroPower = null;
        double power = Double.NaN;
        int setPowerCalls = 0;
        int setZeroPowerCalls = 0;
        int position = 0;
        double velocity = 0;
        double amps = 0;
        int encoderReads = 0;
        int currentReads = 0;

        final DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setDirection":
                            direction = (DcMotorSimple.Direction) args[0];
                            return null;
                        case "setMode":
                            mode = (DcMotor.RunMode) args[0];
                            return null;
                        case "setZeroPowerBehavior":
                            setZeroPowerCalls++;
                            zeroPower = (DcMotor.ZeroPowerBehavior) args[0];
                            return null;
                        case "setPower":
                            setPowerCalls++;
                            power = (Double) args[0];
                            return null;
                        case "getCurrentPosition":
                            encoderReads++;
                            return position;
                        case "getVelocity":
                            return velocity;
                        case "getCurrent":
                            currentReads++;
                            return amps;
                        default:
                            throw new UnsupportedOperationException(method.getName());
                    }
                });
    }

    private final List<IoDevice> devices = new ArrayList<>();
    private final FakeMotor hw = new FakeMotor();

    private MotorDevice motor(MotorDevice.Config config) {
        return new MotorDevice(devices::add, hw.motor, "motor", config);
    }

    private MotorDevice motor() {
        return motor(new MotorDevice.Config());
    }

    // If this fails: the motor is left with the wrong direction or in a run mode that runs the hub's own PID
    @Test
    public void constructionAppliesDirectionAndRunWithoutEncoderAndWritesNoPower() {
        motor(new MotorDevice.Config().direction(DcMotorSimple.Direction.REVERSE));
        assertEquals(DcMotorSimple.Direction.REVERSE, hw.direction);
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, hw.mode);
        assertEquals(0, hw.setPowerCalls);
        assertEquals(0, hw.setZeroPowerCalls);
    }

    // If this fails: a motor commanded to 0 never gets its first write, so it keeps whatever the hub had
    @Test
    public void owesOneWriteBeforeAnyCommand() {
        assertEquals(1, motor().pendingChange(), 0);
    }

    // If this fails: the init write skips the configured zero power behavior or the power, or leaves the motor pending
    @Test
    public void firstWriteSendsZeroPowerBehaviorAndPowerThenGoesIdle() {
        MotorDevice m = motor(new MotorDevice.Config().zeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE));
        m.write();
        assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, hw.zeroPower);
        assertEquals(0, hw.power, 0);
        assertEquals(1, hw.setPowerCalls);
        assertEquals(0, m.pendingChange(), 0);
    }

    // If this fails: setPower touches hardware from the loop thread, or the written power is reported early
    @Test
    public void setPowerOnlyRecordsUntilWritten() {
        MotorDevice m = motor();
        m.write();
        int before = hw.setPowerCalls;
        m.setPower(0.5);
        assertEquals(before, hw.setPowerCalls);
        assertEquals(0.5, m.commandedPower(), EPS);
        assertEquals(0, m.writtenPower(), EPS);
        m.write();
        assertEquals(0.5, hw.power, EPS);
        assertEquals(0.5, m.writtenPower(), EPS);
    }

    // If this fails: the write score is not scaled so a full reversal is 1 and a half step is 0.5
    @Test
    public void pendingChangeIsHalfThePowerDistance() {
        MotorDevice m = motor();
        m.write();
        m.setPower(1);
        assertEquals(0.5, m.pendingChange(), EPS);
        m.write();
        m.setPower(-1);
        assertEquals(1, m.pendingChange(), EPS);
    }

    // If this fails: toggling and un-toggling inside one loop costs a Lynx command for no change
    @Test
    public void returningToWrittenPowerCancelsTheChange() {
        MotorDevice m = motor();
        m.write();
        m.setPower(0.7);
        m.setPower(0);
        assertEquals(0, m.pendingChange(), 0);
    }

    // If this fails: a power-only change also resends the zero power behavior (an extra Lynx command every write)
    @Test
    public void powerOnlyChangeDoesNotResendZeroPowerBehavior() {
        MotorDevice m = motor();
        m.write();
        m.setPower(0.4);
        m.write();
        assertEquals(1, hw.setZeroPowerCalls);
        assertEquals(2, hw.setPowerCalls);
    }

    // If this fails: a zero power behavior change is never written, or it also resends an unchanged power
    @Test
    public void zeroPowerBehaviorChangeIsPendingWrittenAndDoesNotResendPower() {
        MotorDevice m = motor();
        m.write();
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        assertEquals(1, m.pendingChange(), 0);
        m.write();
        assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, hw.zeroPower);
        assertEquals(1, hw.setPowerCalls);
        assertEquals(0, m.pendingChange(), 0);
    }

    // If this fails: powers at the ends of the range are rejected, or one past them (or NaN) is accepted
    @Test
    public void powerBoundariesAreMinusOneToOneInclusive() {
        MotorDevice m = motor();
        m.setPower(1);
        m.setPower(-1);
        for (double bad : new double[]{1.0001, -1.0001, Double.NaN, Double.POSITIVE_INFINITY}) {
            try {
                m.setPower(bad);
                fail("accepted " + bad);
            } catch (IllegalArgumentException expected) {
                // rejected as required
            }
        }
        assertEquals("a rejected command must not replace the last good one", -1, m.commandedPower(), 0);
    }

    // If this fails: a null behavior is stored and crashes later on the I/O thread
    @Test(expected = IllegalArgumentException.class)
    public void setZeroPowerBehaviorRejectsNull() {
        motor().setZeroPowerBehavior(null);
    }

    // If this fails: encoder() returns null before the first cycle instead of failing loudly
    @Test(expected = IllegalStateException.class)
    public void encoderThrowsBeforeFirstRead() {
        motor(new MotorDevice.Config().readEncoder()).encoder();
    }

    // If this fails: a motor that did not ask for encoder reads hands out a reading or spends bulk-read work
    @Test
    public void encoderIsNotReadUnlessEnabled() {
        MotorDevice m = motor();
        m.readIfDue(0);
        assertEquals(0, hw.encoderReads);
        try {
            m.encoder();
            fail("encoder() must throw when reads are off");
        } catch (IllegalStateException expected) {
            assertTrue(expected.getMessage(), expected.getMessage().contains("readEncoder"));
        }
    }

    // If this fails: position or velocity is swapped, stale, or not refreshed every cycle
    @Test
    public void encoderReportsPositionAndVelocityEveryCycle() {
        MotorDevice m = motor(new MotorDevice.Config().readEncoder());
        hw.position = 120;
        hw.velocity = 345.5;
        m.readIfDue(0);
        assertEquals(120, m.encoder().position());
        assertEquals(345.5, m.encoder().velocityTps(), 0);
        hw.position = -30;
        hw.velocity = -2;
        m.readIfDue(1 * MS);
        assertEquals(-30, m.encoder().position());
        assertEquals(-2, m.encoder().velocityTps(), 0);
    }

    // If this fails: current() returns null before it was ever read instead of failing loudly
    @Test(expected = IllegalStateException.class)
    public void currentThrowsWhenNeverRead() {
        MotorDevice m = motor();
        m.readIfDue(0);
        m.current();
    }

    // If this fails: current reads happen every cycle (each is a ~2 ms Lynx command) or never repeat
    @Test
    public void currentIsReadOnlyWhenDue() {
        MotorDevice m = motor(new MotorDevice.Config().readCurrent(ReadPeriod.millis(100)));
        hw.amps = 1.5;
        m.readIfDue(0);
        m.readIfDue(50 * MS);
        assertEquals(1, hw.currentReads);
        assertEquals(1.5, m.current().value(), 0);
        hw.amps = 2.5;
        m.readIfDue(100 * MS);
        assertEquals(2, hw.currentReads);
        assertEquals(2.5, m.current().value(), 0);
    }

    // If this fails: current reads cannot be turned on or off while running
    @Test
    public void setCurrentReadsTakesEffectNextCycle() {
        MotorDevice m = motor();
        m.readIfDue(0);
        assertEquals(0, hw.currentReads);
        m.setCurrentReads(ReadPeriod.everyCycle());
        m.readIfDue(1 * MS);
        assertEquals(1, hw.currentReads);
        m.setCurrentReads(ReadPeriod.never());
        m.readIfDue(2 * MS);
        assertEquals(1, hw.currentReads);
    }

    // If this fails: a null period is stored and crashes later on the I/O thread
    @Test(expected = IllegalArgumentException.class)
    public void setCurrentReadsRejectsNull() {
        motor().setCurrentReads(null);
    }

    // If this fails: a motor without a write policy is accepted and never ranks correctly
    @Test(expected = IllegalArgumentException.class)
    public void constructionRejectsNullWritePolicy() {
        motor(new MotorDevice.Config().writePolicy(null));
    }
}
