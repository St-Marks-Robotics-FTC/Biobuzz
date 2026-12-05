package org.firstinspires.ftc.teamcode.auto.steps;

import static com.pedropathing.api.Paths.line;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.BozoAuto;
import org.firstinspires.ftc.teamcode.auto.core.Sequencer;
import org.firstinspires.ftc.teamcode.auto.core.Step;
import org.firstinspires.ftc.teamcode.io.core.IoHarness;
import org.firstinspires.ftc.teamcode.subsys.Prescience;
import org.firstinspires.ftc.teamcode.subsys.launch.Flywheel;
import org.firstinspires.ftc.teamcode.subsys.launch.LaunchPollen;
import org.firstinspires.ftc.teamcode.testutil.FakeFollower;
import org.firstinspires.ftc.teamcode.testutil.StepsRig;
import org.firstinspires.ftc.teamcode.testutil.FakeLLResult;
import org.firstinspires.ftc.teamcode.testutil.FakeLimelight;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;

public class RobotStepsTest {
    private final Statics saved = Statics.snapshot(BozoAuto.class, Flywheel.class, Prescience.class, LaunchPollen.class);
    private final StepsRig rig = new StepsRig();
    private final IoHarness h = rig.h;
    private final FakeFollower follower = rig.follower;
    private final FakeLimelight camera = rig.camera;
    private final AutoContext ctx = rig.ctx;
    private final RobotSteps steps = rig.steps;
    private final Robot robot = rig.robot;

    private static Path path(double fromX, double toX) {
        return line(new Pose(fromX, 0, 0), new Pose(toX, 0, 0)).linear(new Pose(fromX, 0, 0), new Pose(toX, 0, 0));
    }

    private final Path a = path(0, 10);
    private final Path b = path(10, 20);
    private final Path c = path(20, 30);

    @Before
    public void buildSteps() {
        // timers that would make tests wait are off unless a test turns them on
        BozoAuto.FLOWER_REFUEL_DURATION_MILLIS = 0;
        BozoAuto.REFUEL_DURATION_MILLIS = 0;
        BozoAuto.MAX_TRAVEL_TO_REFUEL_TIME = 1_000_000;
        LaunchPollen.INTAKE_STOP_TIME = 0;
        LaunchPollen.TRANSFER_OPENING_TIME = 0;
        LaunchPollen.SHOOTING_TIME = 0;
    }

    @After
    public void restoreTunables() { saved.restore(); }

    private void flywheelAtShootSpeed() {
        BozoAuto.SHOOT_RPM = 3100;
        ctx.spinUpFlywheel();
        h.motor("pollenFlywheelMotor").velocity = 3100 * Flywheel.MOTOR_TICKS_PER_MOTOR_REV / 60.0;
        h.cycle();
    }

    /** runs the step to the end with the follower finishing every path at once; fails if it never ends */
    private void runToEnd(Step step) {
        Sequencer sequencer = new Sequencer(Arrays.asList(step));
        sequencer.start();
        for (int i = 0; i < 100; i++) {
            if (sequencer.update() == Sequencer.Status.FINISHED) return;
            follower.busy = false;
            robot.pollenLaunch.updateLaunch();
        }
        throw new AssertionError("step never finished: " + sequencer.currentName());
    }

    // If this fails: a drive step follows the wrong path, finishes while the follower is busy, or never finishes
    @Test
    public void driveFollowsItsPathAndFinishesWhenTheFollowerIsIdle() {
        Step drive = steps.drive("go", a);
        drive.start();
        assertSame(a, follower.followed.get(0));
        assertFalse(drive.update());
        follower.busy = false;
        assertTrue(drive.update());
    }

    // If this fails: abandoning a drive (timeout, abort) leaves the robot still driving
    @Test
    public void cancellingADriveStopsTheFollower() {
        Step drive = steps.drive("go", a);
        drive.start();
        drive.cancel();
        assertEquals(1, follower.stopCalls);
    }

    // If this fails: a drive with no path is accepted and crashes later in the follower
    @Test(expected = IllegalArgumentException.class)
    public void driveRejectsANullPath() {
        steps.drive("nowhere", null);
    }

    // If this fails: a creep that gets stuck on a ball never gives up, so the route stalls
    @Test
    public void creepGivesUpAfterTheTravelTimeoutAndStopsTheFollower() {
        BozoAuto.MAX_TRAVEL_TO_REFUEL_TIME = 0;
        Step creep = steps.creep("creep", a);
        creep.start();
        assertTrue(creep.update());
        assertEquals(1, follower.stopCalls);
    }

    // If this fails: a creep ends early while the robot is still driving
    @Test
    public void creepFinishesWhenTheFollowerDoes() {
        Step creep = steps.creep("creep", a);
        creep.start();
        assertFalse(creep.update());
        follower.busy = false;
        assertTrue(creep.update());
        assertEquals(0, follower.stopCalls);
    }

    // If this fails: spin-up does not command the shoot RPM, or is not an instant step
    @Test
    public void spinUpFlywheelStepCommandsTheShootRpm() {
        BozoAuto.SHOOT_RPM = 2800;
        runToEnd(steps.spinUpFlywheel());
        assertEquals(2800, ctx.targetRPM(), 0);
    }

    // If this fails: the flower is not lowered by the flowerDown step
    @Test
    public void flowerDownLowersTheFlower() {
        runToEnd(steps.flowerDown());
        assertFalse(robot.flower.isUp());
    }

    // If this fails: the hive branch reads the tag count with >= instead of > (an exactly-threshold count means tipped)
    @Test
    public void hiveTagsVisibleNeedsMoreThanTheThreshold() {
        FakeLLResult result = FakeLLResult.create();
        camera.result = result;
        result.tagCount = (int) BozoAuto.TAG_THRESHOLD;
        assertFalse(steps.hiveTagsVisible());
        result.tagCount = (int) BozoAuto.TAG_THRESHOLD + 1;
        assertTrue(steps.hiveTagsVisible());
    }

    // If this fails: the robot feeds balls before the flywheel is at speed
    @Test
    public void shootWaitsForFlywheelSpeedBeforeLaunching() {
        ctx.spinUpFlywheel();
        h.motor("pollenFlywheelMotor").velocity = 0;
        h.cycle();
        Step shoot = steps.shoot();
        shoot.start();
        for (int i = 0; i < 5; i++) {
            assertFalse(shoot.update());
            assertFalse(robot.pollenLaunch.isLaunching());
        }
    }

    // If this fails: shoot launches more than once, ends while the launch runs, or never ends
    @Test
    public void shootLaunchesOnceAtSpeedAndFinishesWhenTheLaunchEnds() {
        LaunchPollen.SHOOTING_TIME = 1_000_000_000;
        flywheelAtShootSpeed();
        Step shoot = steps.shoot();
        shoot.start();
        assertFalse(shoot.update());
        assertTrue("launch started on the first update at speed", robot.pollenLaunch.isLaunching());
        assertFalse("launch still running", shoot.update());
        robot.pollenLaunch.stopLaunch();
        assertTrue(shoot.update());
    }

    // If this fails: cancelling a shot mid-feed leaves the transfer open and the intake feeding
    @Test
    public void cancellingAShotEndsTheLaunch() {
        LaunchPollen.SHOOTING_TIME = 1_000_000_000;
        flywheelAtShootSpeed();
        Step shoot = steps.shoot();
        shoot.start();
        shoot.update();
        robot.pollenLaunch.updateLaunch();
        shoot.cancel();
        assertFalse(robot.pollenLaunch.isLaunching());
        assertFalse(robot.pollenLaunch.transfer.isOpen());
    }

    // If this fails: a reused shoot step remembers that it already launched, so the second shot never fires
    @Test
    public void shootStartResetsItsLaunchedFlag() {
        LaunchPollen.SHOOTING_TIME = 1_000_000_000;
        flywheelAtShootSpeed();
        Step shoot = steps.shoot();
        shoot.start();
        shoot.update();
        robot.pollenLaunch.stopLaunch();
        shoot.start();
        assertFalse(robot.pollenLaunch.isLaunching());
        shoot.update();
        assertTrue(robot.pollenLaunch.isLaunching());
    }

    // If this fails: travelShoot shoots before arriving, or never shoots after the drive
    @Test
    public void travelShootDrivesThenShoots() {
        flywheelAtShootSpeed();
        Step travel = steps.travelShoot("go and shoot", a);
        Sequencer sequencer = new Sequencer(Arrays.asList(travel));
        sequencer.start();
        sequencer.update();
        sequencer.update();
        assertSame(a, follower.followed.get(0));
        assertFalse("still driving: no launch yet", robot.pollenLaunch.isLaunching());
        follower.busy = false;
        for (int i = 0; i < 20 && sequencer.update() != Sequencer.Status.FINISHED; i++) robot.pollenLaunch.updateLaunch();
        assertEquals(Sequencer.Status.FINISHED, sequencer.status());
        assertFalse(robot.pollenLaunch.isLaunching());
    }

    // If this fails: the refuel step does not creep to the refuel pose and then turn the intake on
    @Test
    public void refuelCreepsThenRunsTheIntake() {
        runToEnd(steps.refuel(a));
        assertEquals(Arrays.asList(a), follower.followed);
        assertTrue(robot.pollenLaunch.intake.isForward());
    }

    // If this fails: parking leaves the intake running, the transfer open or the flywheel targeted
    @Test
    public void parkShutsEverythingOffThenDrivesToThePark() {
        ctx.spinUpFlywheel();
        robot.pollenLaunch.intake.forward();
        robot.pollenLaunch.transfer.open();
        runToEnd(steps.park(c));
        assertEquals(Arrays.asList(c), follower.followed);
        assertEquals(0, ctx.targetRPM(), 0);
        assertTrue(robot.pollenLaunch.intake.isOff());
        assertFalse(robot.pollenLaunch.transfer.isOpen());
    }
}
