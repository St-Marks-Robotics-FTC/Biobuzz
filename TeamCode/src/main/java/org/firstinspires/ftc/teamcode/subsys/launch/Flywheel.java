package org.firstinspires.ftc.teamcode.subsys.launch;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.io.core.IoThread;
import org.firstinspires.ftc.teamcode.io.devices.MotorDevice;
import org.firstinspires.ftc.teamcode.io.core.ReadPeriod;
import org.firstinspires.ftc.teamcode.io.core.WritePolicy;
import org.firstinspires.ftc.teamcode.subsys.Prescience;

@Configurable
public class Flywheel {
    /** configurables **/
    public static double PRIORITY_MULTIPLIER = 1; // PIDF makes small power changes, so boost them to keep up with bigger changes

    public static double POLLEN_FLYWHEEL_kP = 0.01; // tuned: 12-8-2026
    public static double NECTAR_FLYWHEEL_kP = 0.0025; // tuned: 12-11-2026
    public static double FLYWHEEL_kS = 0.0310886;
    public static double FLYWHEEL_kV = 0.000193816;

    /** end configurables **/

    public static final int MOTOR_TICKS_PER_MOTOR_REV = 28; // encoder ticks per motor revolution
    public static final double LAUNCH_RATIO = 1; // motor->flywheel ratio (output rotations / motor rotations)


    /** hardware **/
    private final MotorDevice launchMotor; // writes and encoder reads run on the I/O thread

    /** stuff that changes **/
    private final Prescience prescience;
    private double lastSetRPM = 0;
    private boolean isPollen;

    public Flywheel(IoThread io, boolean isPollen) {
        this.isPollen = isPollen;
        String ballType = isPollen ? "pollen" : "nectar";
        launchMotor = new MotorDevice(io, ballType + "FlywheelMotor", new MotorDevice.Config()
                .direction(isPollen ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD)
                .zeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT) // don't brake when we turn off the motor
                .readEncoder()
                .writePolicy(new WritePolicy(PRIORITY_MULTIPLIER, 100)));

        prescience = new Prescience(isPollen ? POLLEN_FLYWHEEL_kP : NECTAR_FLYWHEEL_kP, FLYWHEEL_kS, FLYWHEEL_kV);
    }

    /** read current draw (tuning only: each read costs the I/O thread a Lynx command) **/
    public void readCurrent(ReadPeriod period) {
        launchMotor.setCurrentReads(period);
    }

    public void update(double RPM, double voltage) {
        lastSetRPM = RPM;
        prescience.updateTerms(isPollen ? POLLEN_FLYWHEEL_kP : NECTAR_FLYWHEEL_kP, FLYWHEEL_kS, FLYWHEEL_kV);
        MotorDevice.EncoderReading reading = launchMotor.encoder();
        double currentRPM = TPSToRPM(Math.abs(reading.velocityTps()));
        double newPower;

        if (RPM == 0) {
            newPower = 0.0;
        } else {
            newPower = prescience.calc(RPM, currentRPM, voltage);
        }

        double clippedPower = Range.clip(newPower, -1.0, 1.0);

        launchMotor.setPower(clippedPower);
    }

    public void powerUpdate(double newPower) {
        double clippedPower = Range.clip(newPower, 0.0, 1.0);

        launchMotor.setPower(clippedPower);
    }

    /** speed from the newest I/O reading **/
    public double getTPS() {
        return Math.abs(launchMotor.encoder().velocityTps());
    }

    /** getter methods **/

    public double getRPM() {
        return TPSToRPM(launchMotor.encoder().velocityTps());
    }

    public double getLastSetRPM() { return lastSetRPM; }

    // these should only be used for tuning
    public double getPower() {
        return launchMotor.writtenPower(); // last power the I/O thread actually wrote to the motor
    }

    /** amps; requires {@link #readCurrent} **/
    public double getCurrent() {
        return launchMotor.current().value();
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
