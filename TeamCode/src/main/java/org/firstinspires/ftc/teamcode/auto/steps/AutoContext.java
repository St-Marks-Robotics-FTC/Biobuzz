package org.firstinspires.ftc.teamcode.auto.steps;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.BozoAuto;
import org.firstinspires.ftc.teamcode.subsys.Field;
import org.firstinspires.ftc.teamcode.subsys.Vision;
import org.firstinspires.ftc.teamcode.subsys.launch.Flywheel;

import java.util.function.LongSupplier;

/** Robot, follower, camera, field model, clock, and whether the flywheels are spun up; one instance shared by all steps. **/
public final class AutoContext {
    public final Robot robot;
    public final Follower follower;
    public final Vision vision;
    public final Field field;
    /** monotonic milliseconds **/
    public final LongSupplier clockMillis = () -> System.nanoTime() / 1_000_000L;

    /** true while both flywheels should follow the auto-computed RPM for the current pose; false means idle **/
    private boolean flywheelsOn = false;

    public AutoContext(Robot robot, Follower follower, Vision vision, Field field) {
        this.robot = robot;
        this.follower = follower;
        this.vision = vision;
        this.field = field;
    }

    public boolean flywheelsOn() {
        return flywheelsOn;
    }

    /** Both flywheels follow the auto RPM for wherever the robot is. **/
    public void spinUpFlywheels() {
        flywheelsOn = true;
    }

    /** Closes both transfers, stops both intakes and flywheels. **/
    public void shutOff() {
        robot.pollenLaunch.transfer.close();
        robot.nectarLaunch.transfer.close();
        robot.pollenLaunch.intake.off();
        robot.nectarLaunch.intake.off();
        flywheelsOn = false;
    }

    /** Both intakes on. **/
    public void intakeForward() {
        robot.pollenLaunch.intake.forward();
        robot.nectarLaunch.intake.forward();
    }

    /**
     * Once per loop, after {@code follower.update()}: aims the turret, sets each flywheel (0 when off),
     * advances both launch state machines and the flower shake. Must be called every loop or the PIDF never applies power.
     */
    public void update() {
        Field.ScoringData scoringData = field.getScoringData(follower.localizer.state());
        if (flywheelsOn) {
            robot.updateAutoShoot(scoringData);
        } else {
            double voltage = robot.getExpansionHubVoltage();
            robot.pollenLaunch.flywheel.update(0, voltage);
            robot.nectarLaunch.flywheel.update(0, voltage);
            robot.pollenLaunch.turret.updateAngle(scoringData.turretAngle());
            robot.pollenLaunch.updateLaunch();
            robot.nectarLaunch.updateLaunch();
            robot.flower.update();
        }
    }

    /** true when both flywheels are commanded above 0 and within {@link BozoAuto#FLYWHEEL_RPM_MARGIN} of their commanded RPM **/
    public boolean areFlywheelsWithinMargin() {
        return isWithinMargin(robot.pollenLaunch.flywheel) && isWithinMargin(robot.nectarLaunch.flywheel);
    }

    private static boolean isWithinMargin(Flywheel flywheel) {
        double target = flywheel.getLastSetRPM();
        return target > 0 && Math.abs(flywheel.getRPM() - target) <= BozoAuto.FLYWHEEL_RPM_MARGIN;
    }
}
