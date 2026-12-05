package org.firstinspires.ftc.teamcode.io.devices;

import org.firstinspires.ftc.teamcode.io.core.IoDeviceHooks;
import org.firstinspires.ftc.teamcode.io.core.IoDevice;
import org.firstinspires.ftc.teamcode.io.core.ReadPeriod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

public class ProximitySensorDeviceTest {
    private static final long MS = 1_000_000L;

    /** a pin the test drives; records the mode and how often the device reads it */
    private static final class FakePin {
        DigitalChannel.Mode mode = null;
        boolean level = true; // HIGH = nothing in range
        int getStateCalls = 0;

        final DigitalChannel channel = (DigitalChannel) Proxy.newProxyInstance(
                DigitalChannel.class.getClassLoader(), new Class<?>[]{DigitalChannel.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setMode":
                            mode = (DigitalChannel.Mode) args[0];
                            return null;
                        case "getState":
                            getStateCalls++;
                            return level;
                        default:
                            throw new UnsupportedOperationException(method.getName());
                    }
                });
    }

    private final List<IoDevice> devices = new ArrayList<>();
    private final FakePin pin = new FakePin();

    private ProximitySensorDevice sensor(ReadPeriod reads) {
        return new ProximitySensorDevice(devices::add, pin.channel, "prox", reads);
    }

    // If this fails: the pin is left in the wrong mode, so the sensor's output fights the pin
    @Test
    public void constructionSetsInputMode() {
        sensor(ReadPeriod.everyCycle());
        assertEquals(DigitalChannel.Mode.INPUT, pin.mode);
    }

    // If this fails: a LOW pin (object in range) is reported as "no object", or the polarity is not inverted
    @Test
    public void lowPinMeansObjectDetected() {
        ProximitySensorDevice s = sensor(ReadPeriod.everyCycle());
        pin.level = false;
        s.readIfDue(0);
        assertTrue(s.detection().objectDetected());
    }

    // If this fails: a HIGH pin (nothing in range) is reported as an object, so the intake counts phantom balls
    @Test
    public void highPinMeansNoObject() {
        ProximitySensorDevice s = sensor(ReadPeriod.everyCycle());
        pin.level = true;
        s.readIfDue(0);
        assertFalse(s.detection().objectDetected());
    }

    // If this fails: the detection is stale; a later read does not replace the earlier one
    @Test
    public void newestReadReplacesTheOldDetection() {
        ProximitySensorDevice s = sensor(ReadPeriod.everyCycle());
        pin.level = false;
        s.readIfDue(0);
        pin.level = true;
        s.readIfDue(1 * MS);
        assertFalse(s.detection().objectDetected());
    }

    // If this fails: detection() returns null or garbage before the first cycle instead of failing loudly
    @Test(expected = IllegalStateException.class)
    public void detectionThrowsBeforeFirstRead() {
        sensor(ReadPeriod.everyCycle()).detection();
    }

    // If this fails: interval reads happen every cycle (wasted bulk-read work) or never repeat (stale detection)
    @Test
    public void intervalReadsOnlyWhenDue() {
        ProximitySensorDevice s = sensor(ReadPeriod.millis(100));
        s.readIfDue(0);
        s.readIfDue(99 * MS);
        assertEquals(1, pin.getStateCalls);
        s.readIfDue(100 * MS);
        assertEquals(2, pin.getStateCalls);
    }

    // If this fails: a sensor that never reads is accepted and detection() throws forever
    @Test(expected = IllegalArgumentException.class)
    public void constructionRejectsNeverReading() {
        sensor(ReadPeriod.never());
    }

    // If this fails: the scheduler spends a Lynx command on a read-only sensor
    @Test
    public void hasNothingToWrite() {
        assertEquals(0, IoDeviceHooks.pendingChange(sensor(ReadPeriod.everyCycle())), 0);
    }

    // If this fails: a bad schedule that writes a read-only sensor is silently accepted instead of crashing
    @Test(expected = IllegalStateException.class)
    public void writingThrows() {
        IoDeviceHooks.write(sensor(ReadPeriod.everyCycle()));
    }
}
