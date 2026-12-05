package org.firstinspires.ftc.teamcode.testutil;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** A color sensor the test drives; build with {@link #create()}. */
public class FakeColorSensor extends RevColorSensorV3 {
    public NormalizedRGBA rgba;
    public double distanceMm = 0;
    public float gain = Float.NaN;

    private FakeColorSensor() { super(null, false); } // never run: see Allocator

    public static FakeColorSensor create() {
        FakeColorSensor fake = Allocator.allocate(FakeColorSensor.class);
        fake.rgba = new NormalizedRGBA();
        return fake;
    }

    @Override
    public NormalizedRGBA getNormalizedColors() {
        NormalizedRGBA copy = new NormalizedRGBA();
        copy.red = rgba.red;
        copy.green = rgba.green;
        copy.blue = rgba.blue;
        copy.alpha = rgba.alpha;
        return copy;
    }

    @Override public double getDistance(DistanceUnit unit) { return distanceMm; }

    @Override public void setGain(float newGain) { gain = newGain; }
}
