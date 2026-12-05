package org.firstinspires.ftc.teamcode.subsys.launch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.core.IoHarness;
import org.firstinspires.ftc.teamcode.subsys.Field;
import org.firstinspires.ftc.teamcode.subsys.Prescience;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class LaunchPollenTest {
    private static final double NEVER = 1_000_000_000; // ms
    private final Statics saved = Statics.snapshot(LaunchPollen.class, IntakePollen.class, Flywheel.class, Transfer.class, Prescience.class);
    private final IoHarness h = new IoHarness();
    private final LaunchPollen launch = new LaunchPollen(h.io);

    @Before
    public void firstCycleWithTheMotorTurning() {
        h.motor("pollenIntakeMotor").velocity = 100; // keeps the velocity power-save trigger quiet
        h.cycle();
    }

    @After
    public void restoreTunables() { saved.restore(); }

    /** each phase waits NEVER unless a test shortens it */
    private void allPhasesNever() {
        LaunchPollen.INTAKE_STOP_TIME = NEVER;
        LaunchPollen.TRANSFER_OPENING_TIME = NEVER;
        LaunchPollen.SHOOTING_TIME = NEVER;
    }

    private void fillIntakeSensors() {
        h.pin("pollenSensor0").setObjectDetected(false);
        h.pin("pollenSensor1").setObjectDetected(true);
        h.pin("pollenSensor2").setObjectDetected(true);
        h.pin("pollenSensor3").setObjectDetected(true);
        h.cycle();
    }

    private static Field.ScoringData scoring(double turretAngle, double pollenRpm, double nectarRpm) {
        return new Field.ScoringData(true, 50, 0, turretAngle, pollenRpm, nectarRpm);
    }

    // If this fails: the launch starts by itself or an idle updateLaunch moves the intake or transfer
    @Test
    public void startsLockedAndIdleUpdatesChangeNothing() {
        allPhasesNever();
        assertFalse(launch.isLaunching());
        launch.updateLaunch();
        assertFalse(launch.isLaunching());
        assertFalse(launch.transfer.isOpen());
        assertTrue(launch.intake.isOff());
    }

    // If this fails: the auto shoot gate reads "not launching" in the gap between the request and the first update
    @Test
    public void startLaunchIsLaunchingImmediately() {
        launch.startLaunch();
        assertTrue(launch.isLaunching());
    }

    // If this fails: the transfer opens while the intake is still spinning (it jams the servo)
    @Test
    public void firstUpdateStopsTheIntakeAndWaitsBeforeOpeningTheTransfer() {
        allPhasesNever();
        launch.intake.forward();
        launch.startLaunch();
        launch.updateLaunch();
        assertTrue(launch.intake.isOff());
        assertFalse(launch.transfer.isOpen());
        assertTrue(launch.isLaunching());
    }

    // If this fails: the transfer never opens after the intake has had INTAKE_STOP_TIME to stop
    @Test
    public void transferOpensAfterTheIntakeStopTime() {
        allPhasesNever();
        LaunchPollen.INTAKE_STOP_TIME = 0;
        launch.startLaunch();
        launch.updateLaunch();
        assertTrue(launch.transfer.isOpen());
        assertTrue("intake must stay off until the transfer has opened", launch.intake.isOff());
    }

    // If this fails: the intake feeds before the transfer had TRANSFER_OPENING_TIME to open
    @Test
    public void intakeRestartsOnlyAfterTheTransferOpeningTime() {
        allPhasesNever();
        LaunchPollen.INTAKE_STOP_TIME = 0;
        launch.startLaunch();
        launch.updateLaunch();
        launch.updateLaunch();
        assertTrue(launch.intake.isOff());
        LaunchPollen.TRANSFER_OPENING_TIME = 0;
        launch.updateLaunch();
        assertTrue(launch.intake.isForward());
        assertTrue(launch.isLaunching());
        assertTrue(launch.transfer.isOpen());
    }

    // If this fails: the launch never ends, or ends before SHOOTING_TIME has passed
    @Test
    public void launchEndsAfterTheShootingTimeAndRestoresTheRobot() {
        allPhasesNever();
        LaunchPollen.INTAKE_STOP_TIME = 0;
        LaunchPollen.TRANSFER_OPENING_TIME = 0;
        launch.startLaunch();
        launch.updateLaunch();
        launch.updateLaunch();
        launch.updateLaunch();
        assertTrue("still shooting", launch.isLaunching());
        LaunchPollen.SHOOTING_TIME = 0;
        launch.updateLaunch();
        assertFalse(launch.isLaunching());
        assertFalse(launch.transfer.isOpen());
        assertTrue(launch.intake.isForward());
    }

    // If this fails: aborting a launch leaves the transfer open or the intake off
    @Test
    public void stopLaunchClosesTheTransferAndRestartsTheIntake() {
        allPhasesNever();
        LaunchPollen.INTAKE_STOP_TIME = 0;
        launch.startLaunch();
        launch.updateLaunch();
        assertTrue(launch.transfer.isOpen());
        launch.stopLaunch();
        assertFalse(launch.isLaunching());
        assertFalse(launch.transfer.isOpen());
        assertTrue(launch.intake.isForward());
    }

    // If this fails: a full intake power-saves in the middle of a launch and stops feeding balls
    @Test
    public void powerSaveIsSuppressedWhileLaunching() {
        allPhasesNever();
        LaunchPollen.INTAKE_STOP_TIME = 0;
        LaunchPollen.TRANSFER_OPENING_TIME = 0;
        launch.startLaunch();
        launch.updateLaunch();
        launch.updateLaunch();
        assertTrue(launch.intake.isForward());
        fillIntakeSensors();
        launch.updateLaunch();
        assertTrue(launch.intake.isForward());
    }

    // If this fails: an idle launch with a full intake never power-saves (override leaks outside a launch)
    @Test
    public void powerSaveWorksWhenNotLaunching() {
        launch.intake.forward();
        fillIntakeSensors();
        launch.updateLaunch();
        assertEquals(IntakePollen.State.POWER_SAVE, launch.intake.getState());
    }

    // If this fails: update() sends the wrong RPM to the flywheel or the wrong angle to the turret
    @Test
    public void updateAimsTheTurretAndSpinsTheFlywheelToThePollenRpm() {
        Flywheel.FLYWHEEL_kP = 0;
        Flywheel.FLYWHEEL_kS = 0.1;
        Flywheel.FLYWHEEL_kV = 0.001;
        launch.update(scoring(0, 600, 999), Prescience.CALIBRATION_VOLTAGE); // 600 rpm = 280 tps
        h.cycle();
        assertEquals(0.38, h.motor("pollenFlywheelMotor").power, 1e-9);
        assertEquals((Turret.SERVO_MAX_LEFT + Turret.SERVO_MAX_RIGHT) / 2, h.servo("turretServo").position, 1e-9);
    }

    // If this fails: update() does not advance a started launch
    @Test
    public void updateAlsoRunsTheLaunchStateMachine() {
        allPhasesNever();
        LaunchPollen.INTAKE_STOP_TIME = 0;
        launch.startLaunch();
        launch.update(scoring(0, 0, 0), Prescience.CALIBRATION_VOLTAGE);
        assertTrue(launch.transfer.isOpen());
    }
}
