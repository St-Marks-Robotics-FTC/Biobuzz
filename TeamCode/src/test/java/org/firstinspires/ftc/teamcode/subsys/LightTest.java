package org.firstinspires.ftc.teamcode.subsys;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.io.core.IoHarness;
import org.firstinspires.ftc.teamcode.testutil.FakeServo;
import org.junit.Test;

public class LightTest {
    private final IoHarness h = new IoHarness();
    private final Light light = new Light(h.io);
    private final FakeServo servo = h.servo("light");

    private double position() {
        h.cycle();
        return servo.position;
    }

    // If this fails: the light is on during init instead of off
    @Test
    public void startsOff() {
        assertEquals(0.0, position(), 0);
    }

    // If this fails: a color method sends a position that is not the GoBilda PWM value for that color
    @Test
    public void everyColorSendsItsGoBildaPwmValue() {
        light.red();
        assertEquals(0.279, position(), 0);
        light.orange();
        assertEquals(0.333, position(), 0);
        light.yellow();
        assertEquals(0.388, position(), 0);
        light.green();
        assertEquals(0.5, position(), 0);
        light.blue();
        assertEquals(0.611, position(), 0);
        light.violet();
        assertEquals(0.721, position(), 0);
        light.white();
        assertEquals(1.0, position(), 0);
        light.off();
        assertEquals(0.0, position(), 0);
    }
}
