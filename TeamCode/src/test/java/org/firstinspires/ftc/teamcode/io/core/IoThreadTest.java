package org.firstinspires.ftc.teamcode.io.core;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.io.devices.ServoDevice;
import org.junit.Test;

public class IoThreadTest {
    private final IoHarness h = new IoHarness();

    // If this fails: two devices on one name are accepted, so telemetry and hardware lookups silently collide
    @Test(expected = IllegalStateException.class)
    public void registeringTwoDevicesWithOneNameThrows() {
        new ServoDevice(h.io, "dup", 0, WritePolicy.DEFAULT);
        new ServoDevice(h.io, "dup", 0, WritePolicy.DEFAULT);
    }

    // If this fails: a device added after the I/O thread is gone is silently never serviced
    @Test(expected = IllegalStateException.class)
    public void registeringAfterStopThrows() {
        h.io.stop();
        new ServoDevice(h.io, "late", 0, WritePolicy.DEFAULT);
    }

    // If this fails: stop() on a thread that never started crashes or blocks instead of being a no-op
    @Test
    public void stopBeforeStartIsSafeAndIdempotent() {
        h.io.stop();
        h.io.stop();
    }

    // If this fails: a loop waiting for a cycle on a thread that is not running hangs instead of failing loudly
    @Test(expected = IllegalStateException.class)
    public void awaitNewCycleBeforeStartThrows() {
        h.io.awaitNewCycle();
    }

    // If this fails: setAutoScheduling is accepted after stop, where it can no longer take effect
    @Test(expected = IllegalStateException.class)
    public void setAutoSchedulingAfterStopThrows() {
        h.io.stop();
        h.io.setAutoScheduling();
    }

    // If this fails: init positions never reach the hardware, so servos do not move during init
    @Test
    public void firstCycleWritesInitialPositions() {
        new ServoDevice(h.io, "s", 0.25, WritePolicy.DEFAULT);
        h.cycle();
        assertEquals(0.25, h.servo("s").position, 0);
    }
}
