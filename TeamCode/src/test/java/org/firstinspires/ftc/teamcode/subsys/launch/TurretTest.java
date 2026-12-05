package org.firstinspires.ftc.teamcode.subsys.launch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.core.IoHarness;
import org.firstinspires.ftc.teamcode.testutil.FakeServo;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Test;

public class TurretTest {
    private static final double EPS = 1e-9;
    private final Statics saved = Statics.snapshot(Turret.class);
    private final IoHarness h = new IoHarness();
    private final Turret turret = new Turret(h.io);
    private final FakeServo servo = h.servo("turretServo");

    @After
    public void restoreTunables() { saved.restore(); }

    private double positionAfterAngle(double angle) {
        turret.updateAngle(angle);
        h.cycle();
        return servo.position;
    }

    // If this fails: the turret does not start centered during init
    @Test
    public void startsCentered() {
        h.cycle();
        assertEquals(0.5, servo.position, 0);
    }

    // If this fails: the angle-to-servo range is mapped the wrong way round or to the wrong end stops
    @Test
    public void endAnglesMapToTheServoEndStops() {
        assertEquals(Turret.SERVO_MAX_LEFT, positionAfterAngle(Turret.TURRET_MAX_LEFT), EPS);
        assertEquals(Turret.SERVO_MAX_RIGHT, positionAfterAngle(Turret.TURRET_MAX_RIGHT), EPS);
    }

    // If this fails: straight ahead is not the middle of the servo range
    @Test
    public void zeroAngleMapsToTheMiddleOfTheServoRange() {
        assertEquals((Turret.SERVO_MAX_LEFT + Turret.SERVO_MAX_RIGHT) / 2, positionAfterAngle(0), EPS);
    }

    // If this fails: the mapping is not linear, so aim error depends on where the turret points
    @Test
    public void mappingIsLinearInAngle() {
        double quarter = positionAfterAngle(Math.PI / 2);
        double zero = positionAfterAngle(0);
        double minusQuarter = positionAfterAngle(-Math.PI / 2);
        assertEquals(quarter - zero, zero - minusQuarter, EPS);
    }

    // If this fails: an aim angle past a limit (angle to goal minus heading reaches +-2pi) drives the servo beyond its end stops or crashes
    @Test
    public void anglesPastTheLimitsStopAtTheEndStops() {
        for (double angle = -2 * Math.PI; angle <= 2 * Math.PI; angle += 0.1) {
            double pos = positionAfterAngle(angle);
            assertTrue("angle " + angle + " -> " + pos, pos >= Turret.SERVO_MAX_RIGHT - EPS && pos <= Turret.SERVO_MAX_LEFT + EPS);
        }
        assertEquals(Turret.SERVO_MAX_LEFT, positionAfterAngle(Turret.TURRET_MAX_LEFT + 0.5), EPS);
        assertEquals(Turret.SERVO_MAX_RIGHT, positionAfterAngle(Turret.TURRET_MAX_RIGHT - 0.5), EPS);
    }

    // If this fails: vision's turret-translation correction gets a different angle than the one commanded
    @Test
    public void lastAngleIsTheCommandedAngle() {
        turret.updateAngle(0.75);
        assertEquals(0.75, turret.getLastAngle(), 0);
    }

    // If this fails: raw positions outside [0, 1] reach the servo, which throws
    @Test
    public void rawPositionIsClippedToTheServoRange() {
        turret.updateRawPos(1.5);
        h.cycle();
        assertEquals(1, servo.position, 0);
        turret.updateRawPos(-0.5);
        h.cycle();
        assertEquals(0, servo.position, 0);
        turret.updateRawPos(0.3);
        h.cycle();
        assertEquals(0.3, servo.position, 0);
    }

    // If this fails: lock/unlock do not toggle the flag the aiming code checks
    @Test
    public void lockAndUnlockToggleTheFlag() {
        assertFalse(turret.isLocked());
        turret.lock();
        assertTrue(turret.isLocked());
        turret.unlock();
        assertFalse(turret.isLocked());
    }
}
