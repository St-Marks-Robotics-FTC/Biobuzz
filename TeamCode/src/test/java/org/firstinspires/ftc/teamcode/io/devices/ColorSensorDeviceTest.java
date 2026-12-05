package org.firstinspires.ftc.teamcode.io.devices;

import org.firstinspires.ftc.teamcode.io.core.IoDeviceHooks;
import org.firstinspires.ftc.teamcode.io.core.IoDevice;
import org.firstinspires.ftc.teamcode.io.core.ReadPeriod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

public class ColorSensorDeviceTest {
    private static final long MS = 1_000_000L;

    /** a sensor the test drives; never constructed through RevColorSensorV3's own constructor */
    public static class FakeSensor extends RevColorSensorV3 {
        NormalizedRGBA rgba; // set by sensor(): allocate() skips field initializers
        double distanceMm = 0;
        float gain = Float.NaN;
        int setGainCalls = 0;
        int colorReads = 0;
        int distanceReads = 0;
        DistanceUnit unitAsked = null;

        private FakeSensor() { super(null, false); } // never run: see FakeHardware.allocate

        @Override
        public NormalizedRGBA getNormalizedColors() {
            colorReads++;
            NormalizedRGBA copy = new NormalizedRGBA();
            copy.red = rgba.red;
            copy.green = rgba.green;
            copy.blue = rgba.blue;
            copy.alpha = rgba.alpha;
            return copy;
        }

        @Override
        public double getDistance(DistanceUnit unit) {
            distanceReads++;
            unitAsked = unit;
            return distanceMm;
        }

        @Override
        public void setGain(float newGain) {
            setGainCalls++;
            gain = newGain;
        }
    }

    private final List<IoDevice> devices = new ArrayList<>();
    private final FakeSensor hw = fakeSensor();

    private static FakeSensor fakeSensor() {
        FakeSensor fake = FakeHardware.allocate(FakeSensor.class);
        fake.rgba = new NormalizedRGBA();
        return fake;
    }

    private ColorSensorDevice sensor(ColorSensorDevice.Config config) {
        return new ColorSensorDevice(devices::add, hw, "color", config);
    }

    // If this fails: a configured gain never reaches the sensor, so readings stay too dim
    @Test
    public void configuredGainIsAppliedAtConstruction() {
        sensor(new ColorSensorDevice.Config().gain(4));
        assertEquals(1, hw.setGainCalls);
        assertEquals(4, hw.gain, 0);
    }

    // If this fails: the sensor's default gain is overwritten when the team never asked for one
    @Test
    public void defaultConfigLeavesGainAlone() {
        sensor(new ColorSensorDevice.Config());
        assertEquals(0, hw.setGainCalls);
    }

    // If this fails: a zero, negative or NaN gain is accepted and silently blacks out or inverts the readings
    @Test
    public void gainMustBePositive() {
        for (float bad : new float[]{0, -1, Float.NaN}) {
            try {
                new ColorSensorDevice.Config().gain(bad);
                fail("accepted gain " + bad);
            } catch (IllegalArgumentException expected) {
                // rejected as required
            }
        }
    }

    // If this fails: a color sensor that never reads is accepted and both getters throw forever
    @Test(expected = IllegalArgumentException.class)
    public void constructionRejectsNeitherColorNorDistance() {
        sensor(new ColorSensorDevice.Config().colorReads(ReadPeriod.never()).distanceReads(ReadPeriod.never()));
    }

    // If this fails: channels are swapped or dropped between the sensor and the reading
    @Test
    public void colorReportsEveryChannel() {
        ColorSensorDevice s = sensor(new ColorSensorDevice.Config());
        hw.rgba.red = 0.1f;
        hw.rgba.green = 0.2f;
        hw.rgba.blue = 0.3f;
        hw.rgba.alpha = 0.4f;
        s.readIfDue(0);
        ColorSensorDevice.ColorReading c = s.color();
        assertEquals(0.1f, c.red(), 0);
        assertEquals(0.2f, c.green(), 0);
        assertEquals(0.3f, c.blue(), 0);
        assertEquals(0.4f, c.alpha(), 0);
    }

    // If this fails: a published reading changes after the fact, so one loop sees two different colors
    @Test
    public void publishedColorDoesNotChangeWhenTheSensorDoes() {
        ColorSensorDevice s = sensor(new ColorSensorDevice.Config());
        hw.rgba.red = 0.5f;
        s.readIfDue(0);
        ColorSensorDevice.ColorReading first = s.color();
        hw.rgba.red = 0.9f;
        assertEquals(0.5f, first.red(), 0);
    }

    // If this fails: color() returns null before the first cycle instead of failing loudly
    @Test(expected = IllegalStateException.class)
    public void colorThrowsBeforeFirstRead() {
        sensor(new ColorSensorDevice.Config()).color();
    }

    // If this fails: the error for disabled color reads blames the I/O thread instead of the missing config
    @Test
    public void colorThrowsPointingAtConfigWhenColorReadsAreOff() {
        ColorSensorDevice s = sensor(new ColorSensorDevice.Config().colorReads(ReadPeriod.never()).distanceReads(ReadPeriod.everyCycle()));
        s.readIfDue(0);
        try {
            s.color();
            fail("color() must throw when color reads are off");
        } catch (IllegalStateException expected) {
            assertTrue(expected.getMessage(), expected.getMessage().contains("colorReads"));
        }
        assertEquals(0, hw.colorReads);
    }

    // If this fails: distance is read by default (an extra I2C transaction) or in the wrong unit
    @Test
    public void distanceIsOffByDefault() {
        ColorSensorDevice s = sensor(new ColorSensorDevice.Config());
        s.readIfDue(0);
        assertEquals(0, hw.distanceReads);
        try {
            s.distanceMm();
            fail("distanceMm() must throw when distance reads are off");
        } catch (IllegalStateException expected) {
            assertTrue(expected.getMessage(), expected.getMessage().contains("distanceReads"));
        }
    }

    // If this fails: distance comes back in the wrong unit or is dropped
    @Test
    public void distanceIsReadInMillimeters() {
        ColorSensorDevice s = sensor(new ColorSensorDevice.Config().distanceReads(ReadPeriod.everyCycle()));
        hw.distanceMm = 37.5;
        s.readIfDue(0);
        assertEquals(37.5, s.distanceMm().value(), 0);
        assertEquals(DistanceUnit.MM, hw.unitAsked);
    }

    // If this fails: color and distance share one timer, so a slow distance period starves color reads or vice versa
    @Test
    public void colorAndDistanceKeepSeparatePeriods() {
        ColorSensorDevice s = sensor(new ColorSensorDevice.Config()
                .colorReads(ReadPeriod.everyCycle())
                .distanceReads(ReadPeriod.millis(100)));
        s.readIfDue(0);
        s.readIfDue(50 * MS);
        assertEquals(2, hw.colorReads);
        assertEquals(1, hw.distanceReads);
        s.readIfDue(100 * MS);
        assertEquals(3, hw.colorReads);
        assertEquals(2, hw.distanceReads);
    }

    // If this fails: the scheduler spends a Lynx command on a read-only sensor
    @Test
    public void hasNothingToWrite() {
        assertEquals(0, IoDeviceHooks.pendingChange(sensor(new ColorSensorDevice.Config())), 0);
    }
}
