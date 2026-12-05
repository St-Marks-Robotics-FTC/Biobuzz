package org.firstinspires.ftc.teamcode.subsys.launch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.core.IoHarness;
import org.firstinspires.ftc.teamcode.testutil.FakeMotor;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class IntakeNectarTest {
    private final Statics saved = Statics.snapshot(IntakeNectar.class);
    private final IoHarness h = new IoHarness();
    private final IntakeNectar intake = new IntakeNectar(h.io);
    private final FakeMotor motor = h.motor("nectarIntakeMotor");

    @Before
    public void firstCycleWithNothingDetectedAndTheMotorTurning() {
        motor.velocity = 100; // above POWER_SAVE_TRIGGER_VELOCITY, so only the trigger a test sets can fire
        h.cycle();
    }

    @After
    public void restoreTunables() { saved.restore(); }

    /** runs one I/O cycle and returns the power the motor was last told */
    private double power() {
        h.cycle();
        return motor.power;
    }

    /** reads the proximity sensors with objects in front of the given ones (index = sensor number) */
    private void detect(boolean... objects) {
        for (int i = 0; i < objects.length; i++) h.pin("nectarSensor" + i).setObjectDetected(objects[i]);
        h.cycle();
    }

    /** every power-save check runs every update, and current is read every cycle (its read period is this interval) */
    private void checkEveryUpdate() { IntakeNectar.POWER_SAVE_CHECK_INTERVAL = 0; }

    // If this fails: the intake is running (or in a power-save state) when the OpMode starts
    @Test
    public void startsOffAndUnpowered() {
        assertTrue(intake.isOff());
        assertEquals(0, motor.power, 0);
    }

    // If this fails: a mode sends the wrong power or leaves the state flags stale
    @Test
    public void forwardReverseOffAndHoldSendTheirPowers() {
        IntakeNectar.HOLD_POWER = 0.2;
        intake.forward();
        assertEquals(1, power(), 0);
        assertTrue(intake.isForward());
        intake.reverse();
        assertEquals(-1, power(), 0);
        assertTrue(intake.isReverse());
        intake.hold();
        assertEquals(0.2, power(), 0);
        assertTrue(intake.isHold());
        intake.off();
        assertEquals(0, power(), 0);
        assertTrue(intake.isOff());
    }

    // If this fails: toggle does not alternate between forward and off
    @Test
    public void toggleAlternatesForwardAndOff() {
        intake.toggle();
        assertTrue(intake.isForward());
        intake.toggle();
        assertTrue(intake.isOff());
    }

    // If this fails: toggleReverse does not alternate between reverse and forward
    @Test
    public void toggleReverseAlternatesReverseAndForward() {
        intake.forward();
        intake.toggleReverse();
        assertTrue(intake.isReverse());
        intake.toggleReverse();
        assertTrue(intake.isForward());
    }

    // If this fails: update() in a steady mode changes the mode (an OFF intake turns itself on, say)
    @Test
    public void updateKeepsOffAndReverseModes() {
        intake.update(false);
        assertTrue(intake.isOff());
        intake.reverse();
        intake.update(false);
        assertTrue(intake.isReverse());
    }

    // If this fails: a retuned HOLD_POWER is not sent while holding
    @Test
    public void holdingFollowsTheHoldPowerTunable() {
        intake.hold();
        IntakeNectar.HOLD_POWER = 0.3;
        intake.update(false);
        assertEquals(0.3, power(), 0);
    }

    // If this fails: a full intake keeps driving the motor against a ball stack instead of saving power
    @Test
    public void fullIntakeEntersPowerSaveBecauseOfTheSensors() {
        IntakeNectar.HOLD_POWER = 0.1;
        intake.forward();
        detect(true, true, true);
        intake.update(false);
        assertEquals(IntakeNectar.State.POWER_SAVE, intake.getState());
        assertEquals(IntakeNectar.PowerSaveTrigger.SENSORS, intake.getPowerSaveTrigger());
        assertEquals(0.1, power(), 0);
    }

    // If this fails: the sensors trigger is overwritten by the timed check in the same update (a missing return)
    @Test
    public void sensorTriggerSurvivesAnElapsedCheckTimer() {
        checkEveryUpdate();
        intake.forward();
        detect(true, true, true);
        intake.update(false);
        assertEquals(IntakeNectar.PowerSaveTrigger.SENSORS, intake.getPowerSaveTrigger());
        assertEquals(IntakeNectar.State.POWER_SAVE, intake.getState());
    }

    // If this fails: launching (override) is interrupted by power save, so balls stop feeding
    @Test
    public void overrideSuppressesPowerSave() {
        intake.forward();
        detect(true, true, true);
        intake.update(true);
        assertTrue(intake.isForward());
    }

    // If this fails: USE_POWER_SAVE = false is ignored
    @Test
    public void powerSaveCanBeDisabled() {
        IntakeNectar.USE_POWER_SAVE = false;
        intake.forward();
        detect(true, true, true);
        intake.update(false);
        assertTrue(intake.isForward());
    }

    // If this fails: a stalled intake (high current) is not detected, so the motor burns out
    @Test
    public void highCurrentTriggersPowerSaveAtTheThreshold() {
        checkEveryUpdate();
        intake.forward();
        motor.amps = IntakeNectar.POWER_SAVE_TRIGGER_AMPS;
        h.cycle();
        intake.update(false);
        assertEquals(IntakeNectar.PowerSaveTrigger.CURRENT, intake.getPowerSaveTrigger());
        assertEquals(IntakeNectar.State.POWER_SAVE, intake.getState());
    }

    // If this fails: current just under the threshold counts as a stall
    @Test
    public void currentBelowTheThresholdDoesNotTrigger() {
        checkEveryUpdate();
        intake.forward();
        motor.amps = IntakeNectar.POWER_SAVE_TRIGGER_AMPS - 0.01;
        h.cycle();
        intake.update(false);
        assertTrue(intake.isForward());
        assertEquals(IntakeNectar.PowerSaveTrigger.NOT_TRIGGERED, intake.getPowerSaveTrigger());
    }

    // If this fails: a high-current reading taken before forward() (a previous stall) re-triggers power save at once
    @Test
    public void currentReadBeforeGoingForwardIsIgnored() {
        checkEveryUpdate();
        motor.amps = 10;
        h.cycle(); // read while OFF
        intake.forward();
        intake.update(false);
        assertTrue(intake.isForward());
        assertEquals(IntakeNectar.PowerSaveTrigger.NOT_TRIGGERED, intake.getPowerSaveTrigger());
    }

    // If this fails: a stopped intake (velocity at or under the trigger) is not detected
    @Test
    public void lowVelocityTriggersPowerSave() {
        checkEveryUpdate();
        intake.forward();
        motor.velocity = IntakeNectar.POWER_SAVE_TRIGGER_VELOCITY;
        h.cycle();
        intake.update(false);
        assertEquals(IntakeNectar.PowerSaveTrigger.VELOCITY, intake.getPowerSaveTrigger());
        assertEquals(IntakeNectar.State.POWER_SAVE, intake.getState());
    }

    // If this fails: the stall checks run on every update instead of every POWER_SAVE_CHECK_INTERVAL
    @Test
    public void checksWaitForTheCheckInterval() {
        IntakeNectar.POWER_SAVE_CHECK_INTERVAL = 1_000_000;
        intake.forward();
        motor.velocity = 0;
        h.cycle();
        intake.update(false);
        assertTrue(intake.isForward());
    }

    // If this fails: after power save the intake never comes back on, or comes back before the wait is over
    @Test
    public void powerSaveEndsAfterTheWaitOrOnOverride() {
        intake.forward();
        detect(true, true, true);
        intake.update(false);
        assertEquals(IntakeNectar.State.POWER_SAVE, intake.getState());
        IntakeNectar.POWER_SAVE_WAIT_INTERVAL = 1_000_000;
        intake.update(false);
        assertEquals(IntakeNectar.State.POWER_SAVE, intake.getState());
        intake.update(true);
        assertTrue(intake.isForward());
        assertEquals(1, power(), 0);
    }

    // If this fails: power save waits forever even when the wait interval is zero
    @Test
    public void powerSaveEndsOnceTheWaitHasPassed() {
        IntakeNectar.POWER_SAVE_WAIT_INTERVAL = 0;
        intake.forward();
        detect(true, true, true);
        intake.update(false);
        intake.update(false);
        assertTrue(intake.isForward());
    }

    // If this fails: going forward does not clear the last power-save reason
    @Test
    public void goingForwardClearsTheTrigger() {
        intake.forward();
        detect(true, true, true);
        intake.update(false);
        intake.off();
        intake.forward();
        assertEquals(IntakeNectar.PowerSaveTrigger.NOT_TRIGGERED, intake.getPowerSaveTrigger());
    }

    // If this fails: getters report something other than the newest reading
    @Test
    public void currentAndVelocityGettersReportTheNewestReadings() {
        checkEveryUpdate(); // current is only re-read when the check interval has passed
        motor.amps = 3.5;
        motor.velocity = 42;
        h.cycle();
        assertEquals(3.5, intake.getCurrent(), 0);
        assertEquals(42, intake.getVelocity(), 0);
    }

    // If this fails: isFull is true with a missing ball
    @Test
    public void isFullNeedsAllThreeSensors() {
        detect(true, true, true);
        assertTrue(intake.isFull());
        detect(true, false, true);
        assertFalse(intake.isFull());
        detect(false, true, true);
        assertFalse(intake.isFull());
    }

    /** puts a ball of the given color (rgb channels) in front of the color sensor and runs one I/O cycle */
    private void ballInFront(float red, float blue, double distanceMm) {
        h.color("colorSensor").rgba.red = red;
        h.color("colorSensor").rgba.blue = blue;
        h.color("colorSensor").distanceMm = distanceMm;
        h.cycle();
    }

    // If this fails: a wrong-color ball is kept instead of spat out
    @Test
    public void blueTeamEjectsARedBallByReversing() {
        intake.acceptOnly(IntakeNectar.Alliance.BLUE);
        intake.forward();
        ballInFront(1f, 0.1f, 10);
        intake.update(false);
        assertEquals(IntakeNectar.State.EJECT, intake.getState());
        assertEquals(-1, power(), 0);
    }

    // If this fails: red team ejects its own balls (or the filter is inverted)
    @Test
    public void redTeamKeepsARedBall() {
        intake.acceptOnly(IntakeNectar.Alliance.RED);
        intake.forward();
        ballInFront(1f, 0.1f, 10);
        intake.update(false);
        assertTrue(intake.isForward());
    }

    // If this fails: red team lets blue balls in
    @Test
    public void redTeamEjectsABlueBall() {
        intake.acceptOnly(IntakeNectar.Alliance.RED);
        intake.forward();
        ballInFront(0.1f, 1f, 10);
        intake.update(false);
        assertEquals(IntakeNectar.State.EJECT, intake.getState());
    }

    // If this fails: the sensor's background color (no ball in front) triggers ejects
    @Test
    public void noBallInFrontNeverEjects() {
        intake.acceptOnly(IntakeNectar.Alliance.BLUE);
        intake.forward();
        ballInFront(1f, 0.1f, IntakeNectar.BALL_PRESENT_MM + 1);
        intake.update(false);
        assertTrue(intake.isForward());
    }

    // If this fails: an ambiguous reading is guessed at and a good ball is ejected
    @Test
    public void ambiguousColorIsNotEjected() {
        intake.acceptOnly(IntakeNectar.Alliance.BLUE);
        intake.forward();
        ballInFront(0.5f, 0.5f, 10);
        intake.update(false);
        assertTrue(intake.isForward());
    }

    // If this fails: launching ejects our own balls as they pass the sensor
    @Test
    public void noEjectWhileLaunching() {
        intake.acceptOnly(IntakeNectar.Alliance.BLUE);
        intake.forward();
        ballInFront(1f, 0.1f, 10);
        intake.update(true);
        assertTrue(intake.isForward());
    }

    // If this fails: the intake stays reversed forever after an eject
    @Test
    public void ejectEndsBackInForward() {
        intake.acceptOnly(IntakeNectar.Alliance.BLUE);
        IntakeNectar.EJECT_TIME_MS = 0;
        intake.forward();
        ballInFront(1f, 0.1f, 10);
        intake.update(false);
        ballInFront(0f, 0f, 100);
        intake.update(false);
        assertTrue(intake.isForward());
    }

    // If this fails: tuners/tests without an alliance start ejecting
    @Test
    public void noAllianceAcceptsEverything() {
        intake.forward();
        ballInFront(1f, 0.1f, 10);
        intake.update(false);
        assertTrue(intake.isForward());
    }
}
