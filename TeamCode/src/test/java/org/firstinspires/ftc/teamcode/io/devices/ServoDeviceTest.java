package org.firstinspires.ftc.teamcode.io.devices;

import org.firstinspires.ftc.teamcode.io.core.IoDeviceHooks;
import org.firstinspires.ftc.teamcode.io.core.IoDevice;
import org.firstinspires.ftc.teamcode.io.core.WritePolicy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.qualcomm.robotcore.hardware.Servo;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

public class ServoDeviceTest {
    private static final double EPS = 1e-12;

    /** a servo that records every position the device sends it */
    private static final class FakeServo {
        double position = Double.NaN;
        int setPositionCalls = 0;

        final Servo servo = (Servo) Proxy.newProxyInstance(
                Servo.class.getClassLoader(), new Class<?>[]{Servo.class},
                (proxy, method, args) -> {
                    if (method.getName().equals("setPosition")) {
                        setPositionCalls++;
                        position = (Double) args[0];
                        return null;
                    }
                    throw new UnsupportedOperationException(method.getName());
                });
    }

    private final List<IoDevice> devices = new ArrayList<>();
    private final FakeServo hw = new FakeServo();

    private ServoDevice servo(double initial) {
        return new ServoDevice(devices::add, hw.servo, "servo", initial, WritePolicy.DEFAULT);
    }

    // If this fails: the init position reaches the servo before the I/O thread starts, or is never scheduled
    @Test
    public void constructionWritesNothingButOwesTheInitialPosition() {
        ServoDevice s = servo(0.3);
        assertEquals(0, hw.setPositionCalls);
        assertEquals(1, s.pendingChange(), 0);
        assertTrue(Double.isNaN(s.writtenPosition()));
        assertEquals(0.3, s.commandedPosition(), EPS);
    }

    // If this fails: the init write sends the wrong position or leaves the servo pending after the write
    @Test
    public void firstWriteSendsInitialPositionThenGoesIdle() {
        ServoDevice s = servo(0.3);
        s.write();
        assertEquals(0.3, hw.position, EPS);
        assertEquals(0.3, s.writtenPosition(), EPS);
        assertEquals(0, s.pendingChange(), 0);
    }

    // If this fails: a servo at position 0 skips its init write because 0 looks like "nothing changed"
    @Test
    public void initialPositionZeroIsStillWrittenOnce() {
        ServoDevice s = servo(0);
        assertEquals(1, s.pendingChange(), 0);
        s.write();
        assertEquals(1, hw.setPositionCalls);
        assertEquals(0, s.pendingChange(), 0);
    }

    // If this fails: the change score is not the distance moved, so big moves do not outrank small ones
    @Test
    public void pendingChangeIsDistanceFromWrittenPosition() {
        ServoDevice s = servo(0.25);
        s.write();
        s.setPosition(0.75);
        assertEquals(0.5, s.pendingChange(), EPS);
        s.setPosition(1.0);
        assertEquals(0.75, s.pendingChange(), EPS);
    }

    // If this fails: setPosition touches hardware from the loop thread, or the written position is reported early
    @Test
    public void setPositionOnlyRecordsUntilWritten() {
        ServoDevice s = servo(0);
        s.write();
        int before = hw.setPositionCalls;
        s.setPosition(0.6);
        assertEquals(before, hw.setPositionCalls);
        assertEquals(0, s.writtenPosition(), EPS);
        s.write();
        assertEquals(0.6, hw.position, EPS);
        assertEquals(0.6, s.writtenPosition(), EPS);
    }

    // If this fails: moving and moving back inside one loop costs a Lynx command for no change
    @Test
    public void returningToWrittenPositionCancelsTheChange() {
        ServoDevice s = servo(0.5);
        s.write();
        s.setPosition(0.9);
        s.setPosition(0.5);
        assertEquals(0, s.pendingChange(), 0);
    }

    // If this fails: several commands between writes each cost a write, or an old command wins over the newest
    @Test
    public void writeSendsOnlyTheNewestPositionOnce() {
        ServoDevice s = servo(0);
        s.write();
        int before = hw.setPositionCalls;
        s.setPosition(0.2);
        s.setPosition(0.8);
        s.write();
        assertEquals(1, hw.setPositionCalls - before);
        assertEquals(0.8, hw.position, EPS);
    }

    // If this fails: positions at the ends of the range are rejected, or one past them is accepted
    @Test
    public void positionBoundariesAreZeroToOneInclusive() {
        ServoDevice s = servo(0);
        s.setPosition(1);
        s.setPosition(0);
        for (double bad : new double[]{-0.0001, 1.0001, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            try {
                s.setPosition(bad);
                fail("accepted " + bad);
            } catch (IllegalArgumentException expected) {
                // rejected as required
            }
        }
        assertEquals("a rejected command must not replace the last good one", 0, s.commandedPosition(), EPS);
    }

    // If this fails: a bad init position crashes later (at write time) instead of at construction
    @Test(expected = IllegalArgumentException.class)
    public void constructionRejectsOutOfRangeInitialPosition() {
        servo(1.5);
    }

    // If this fails: a servo without a write policy is accepted and never ranks correctly
    @Test(expected = IllegalArgumentException.class)
    public void constructionRejectsNullWritePolicy() {
        new ServoDevice(devices::add, hw.servo, "servo", 0, null);
    }

    // If this fails: the servo is registered under the wrong name, so the I/O thread's duplicate-name check is blind
    @Test
    public void registersItselfUnderItsName() {
        ServoDevice s = servo(0);
        assertEquals(1, devices.size());
        assertEquals("servo", devices.get(0).name());
        assertEquals("servo", s.name());
    }

    // If this fails: a servo never reads hardware, so reading it must not touch the servo (it has no getter)
    @Test
    public void readIfDueDoesNotTouchTheServo() {
        ServoDevice s = servo(0);
        IoDeviceHooks.readIfDue(s, 0);
        assertEquals(0, hw.setPositionCalls);
    }
}
