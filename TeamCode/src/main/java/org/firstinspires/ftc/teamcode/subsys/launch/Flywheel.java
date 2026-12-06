package org.firstinspires.ftc.teamcode.subsys.launch;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.hwScheduler.HWScheduler;
import org.firstinspires.ftc.teamcode.hwScheduler.SMotor;
import org.firstinspires.ftc.teamcode.subsys.Prescience;

public class Flywheel {
    /** configurables **/
    public static double PRIORITY_MULTIPLIER = 1; // PIDF makes small power changes, so boost them to keep up with bigger changes

    public static double FLYWHEEL_kP = 0.0; // FIXME tune dis
    public static double FLYWHEEL_kS = 0.000184399;
    public static double FLYWHEEL_kV = 0.0330001;

    /** end configurables **/

    public static final int MOTOR_TICKS_PER_MOTOR_REV = 28; // encoder ticks per motor revolution
    public static final double LAUNCH_RATIO = 1; // motor->flywheel ratio (output rotations / motor rotations)


    /** hardware **/
    private final SMotor launchMotor; // writes go through the scheduler, reads go straight to launchMotor.m

    /** stuff that changes **/
    private final Prescience prescience;
    private double lastSetRPM = 0;

    public Flywheel(HWScheduler scheduler, String ballType) {
        launchMotor = new SMotor(ballType + "FlywheelMotor", PRIORITY_MULTIPLIER, scheduler.hw());
        scheduler.addDevice(launchMotor);

        // one-time config, so it doesn't need to be scheduled
        launchMotor.m.setDirection(DcMotorEx.Direction.REVERSE);
        launchMotor.m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT); // don't brake when we turn off the motor
        launchMotor.m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER); // we run our own control loop

        prescience = new Prescience(FLYWHEEL_kP, FLYWHEEL_kS, FLYWHEEL_kV);
    }

    public void update(double RPM, double voltage) {
        lastSetRPM = RPM;
        prescience.updateTerms(FLYWHEEL_kP, FLYWHEEL_kS, FLYWHEEL_kV);
        double currentTPS = getTPS();
        double setpointTPS = RPMToTPS(RPM);
        double newPower;

        if (setpointTPS == 0) {
            newPower = 0.0;
        } else {
            newPower = prescience.calc(setpointTPS, currentTPS, voltage);
        }

        double clippedPower = Range.clip(newPower, -1.0, 1.0);

        launchMotor.setPower(clippedPower);
    }

    public void powerUpdate(double newPower) {
        double clippedPower = Range.clip(newPower, 0.0, 1.0);

        launchMotor.setPower(clippedPower);
    }

    public double getTPS() {
        return Math.abs(launchMotor.m.getVelocity());
    }

    /** getter methods **/

    public double getRPM() {
        return TPSToRPM(launchMotor.m.getVelocity());
    }

    public double getLastSetRPM() { return lastSetRPM; }

    // these should only be used for tuning
    public double getPower() {
        return launchMotor.getPower(); // last power the scheduler actually wrote to the motor
    }

    /** amps; every call is its own Lynx command, so only use it for tuning **/
    public double getCurrent() {
        return launchMotor.m.getCurrent(CurrentUnit.AMPS);
    }

    private static double getMotorTicksPerOutputRev() {
        return MOTOR_TICKS_PER_MOTOR_REV / LAUNCH_RATIO;
    }

    public double TPSToRPM(double TPS) {
        double ticksPerOutputRev = getMotorTicksPerOutputRev();
        return TPS * 60.0 / ticksPerOutputRev;
    }

    public double RPMToTPS(double outputRPM) {
        double ticksPerOutputRev = getMotorTicksPerOutputRev();
        return outputRPM * ticksPerOutputRev / 60.0;
    }
}
