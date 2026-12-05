package org.firstinspires.ftc.teamcode.auto.steps;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.BozoAuto;
import org.firstinspires.ftc.teamcode.io.core.IoHarness;
import org.firstinspires.ftc.teamcode.subsys.Prescience;
import org.firstinspires.ftc.teamcode.subsys.launch.Flywheel;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.firstinspires.ftc.teamcode.testutil.StepsRig;
import org.junit.After;
import org.junit.Test;

public class AutoContextTest {
    private final Statics saved = Statics.snapshot(BozoAuto.class, Flywheel.class, Prescience.class);
    private final StepsRig rig = new StepsRig();
    private final IoHarness h = rig.h;
    private final AutoContext ctx = rig.ctx;

    @After
    public void restoreTunables() { saved.restore(); }

    /** makes the pollen flywheel measure this many RPM, then reads it */
    private void flywheelSpinsAt(double rpm) {
        h.motor("pollenFlywheelMotor").velocity = rpm * Flywheel.MOTOR_TICKS_PER_MOTOR_REV / 60.0 * Flywheel.LAUNCH_RATIO;
        h.cycle();
    }

    // If this fails: the flywheel is commanded to spin before the auto asks for it
    @Test
    public void startsWithTheFlywheelOff() {
        assertEquals(0, ctx.targetRPM(), 0);
    }

    // If this fails: spinning up commands something other than the tuned shoot RPM
    @Test
    public void spinUpCommandsTheShootRpm() {
        BozoAuto.SHOOT_RPM = 2500;
        ctx.spinUpFlywheel();
        assertEquals(2500, ctx.targetRPM(), 0);
    }

    // If this fails: after the auto ends the transfer stays open, the intake keeps running or the flywheel keeps its target
    @Test
    public void shutOffClosesTheTransferStopsTheIntakeAndClearsTheTarget() {
        ctx.spinUpFlywheel();
        ctx.robot.pollenLaunch.transfer.open();
        ctx.robot.pollenLaunch.intake.forward();
        ctx.shutOff();
        assertFalse(ctx.robot.pollenLaunch.transfer.isOpen());
        assertTrue(ctx.robot.pollenLaunch.intake.isOff());
        assertEquals(0, ctx.targetRPM(), 0);
    }

    // If this fails: the flywheel PIDF gets the wrong target RPM or the wrong battery voltage
    @Test
    public void updateFlywheelDrivesTheFlywheelToTheTargetWithTheHubVoltage() {
        Flywheel.FLYWHEEL_kP = 0;
        Flywheel.FLYWHEEL_kS = 0.1;
        Flywheel.FLYWHEEL_kV = 0.001;
        BozoAuto.SHOOT_RPM = 600; // 280 tps
        ctx.spinUpFlywheel();
        ctx.updateFlywheel();
        h.cycle();
        assertEquals(0.38, h.motor("pollenFlywheelMotor").power, 1e-9);
    }

    // If this fails: a flywheel that is off reports itself ready, so the auto feeds balls into a stopped wheel
    @Test
    public void notWithinMarginWhileTheTargetIsZero() {
        flywheelSpinsAt(0);
        assertFalse(ctx.isFlywheelWithinMargin());
    }

    // If this fails: the speed gate opens too early, too late, or only on one side of the target
    @Test
    public void withinMarginMeansCloseToTheTargetOnEitherSide() {
        BozoAuto.SHOOT_RPM = 3100;
        BozoAuto.FLYWHEEL_RPM_MARGIN = 75;
        ctx.spinUpFlywheel();
        flywheelSpinsAt(3100 - 74);
        assertTrue(ctx.isFlywheelWithinMargin());
        flywheelSpinsAt(3100 + 74);
        assertTrue(ctx.isFlywheelWithinMargin());
        flywheelSpinsAt(3100 - 76);
        assertFalse(ctx.isFlywheelWithinMargin());
        flywheelSpinsAt(3100 + 76);
        assertFalse(ctx.isFlywheelWithinMargin());
    }

    // If this fails: step timeouts run on a clock that is not milliseconds
    @Test
    public void clockIsMonotonicMilliseconds() {
        long before = System.nanoTime() / 1_000_000L;
        long now = ctx.clockMillis.getAsLong();
        assertTrue(now >= before && now - before < 1000);
    }
}
