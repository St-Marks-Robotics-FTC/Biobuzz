package org.firstinspires.ftc.teamcode.subsys;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.core.IoHarness;
import org.firstinspires.ftc.teamcode.testutil.FakeServo;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Test;

public class FlowerTest {
    private static final double EPS = 1e-9;
    private final Statics saved = Statics.snapshot(Flower.class);
    private final IoHarness h = new IoHarness();
    private final Flower flower = new Flower(h.io);
    private final FakeServo servo = h.servo("flowerServo");

    @After
    public void restoreTunables() { saved.restore(); }

    private double position() {
        h.cycle();
        return servo.position;
    }

    private double shakeHigh() { return Flower.POS_DOWN - Flower.SHAKE_AMOUNT; }

    // If this fails: the flower is not up during init, or isUp disagrees with the servo
    @Test
    public void startsUp() {
        assertTrue(flower.isUp());
        assertEquals(Flower.POS_UP, position(), 0);
    }

    // If this fails: goDown/goUp send the wrong positions or leave isUp stale
    @Test
    public void goDownAndGoUpMoveTheServo() {
        flower.goDown();
        assertFalse(flower.isUp());
        assertEquals(Flower.POS_DOWN, position(), 0);
        flower.goUp();
        assertTrue(flower.isUp());
        assertEquals(Flower.POS_UP, position(), 0);
    }

    // If this fails: a shake does not start at the raised end of its amplitude
    @Test
    public void startShakeMovesToTheHighShakePosition() {
        flower.startShake();
        assertEquals(shakeHigh(), position(), EPS);
        assertFalse(flower.isUp());
    }

    // If this fails: the shake never flips, or flips before SHAKE_MILLIS has passed
    @Test
    public void shakeFlipsOnlyAfterTheShakeInterval() {
        Flower.SHAKE_MILLIS = 1_000_000;
        flower.startShake();
        flower.update();
        assertEquals(shakeHigh(), position(), EPS);
        Flower.SHAKE_MILLIS = -1;
        flower.update();
        assertEquals(Flower.POS_DOWN, position(), EPS);
    }

    // If this fails: the shake gets stuck on one side instead of alternating high / low
    @Test
    public void shakeAlternatesBetweenHighAndLow() {
        Flower.SHAKE_MILLIS = -1;
        flower.startShake();
        flower.update();
        assertEquals(Flower.POS_DOWN, position(), EPS);
        flower.update();
        assertEquals(shakeHigh(), position(), EPS);
        flower.update();
        assertEquals(Flower.POS_DOWN, position(), EPS);
    }

    // If this fails: update() moves the flower when it is not shaking
    @Test
    public void updateDoesNothingWhenNotShaking() {
        Flower.SHAKE_MILLIS = -1;
        flower.goDown();
        flower.update();
        assertEquals(Flower.POS_DOWN, position(), 0);
        flower.goUp();
        flower.update();
        assertEquals(Flower.POS_UP, position(), 0);
    }

    // If this fails: goUp/goDown mid-shake do not end the shake, so it keeps wiggling afterwards
    @Test
    public void goUpOrGoDownEndsTheShake() {
        Flower.SHAKE_MILLIS = -1;
        flower.startShake();
        flower.goUp();
        flower.update();
        assertEquals(Flower.POS_UP, position(), 0);
        flower.startShake();
        flower.goDown();
        flower.update();
        assertEquals(Flower.POS_DOWN, position(), 0);
    }

    // If this fails: tuners cannot set the servo directly
    @Test
    public void setServoRawSendsThePosition() {
        flower.setServoRaw(0.33);
        assertEquals(0.33, position(), 0);
    }
}
