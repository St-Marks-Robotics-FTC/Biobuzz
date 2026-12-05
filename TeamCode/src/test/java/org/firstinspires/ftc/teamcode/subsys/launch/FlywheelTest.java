package org.firstinspires.ftc.teamcode.subsys.launch;

import static org.junit.Assert.assertEquals;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.io.core.IoHarness;
import org.firstinspires.ftc.teamcode.subsys.Prescience;
import org.firstinspires.ftc.teamcode.testutil.FakeMotor;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Test;

public class FlywheelTest {
    private static final double EPS = 1e-9;
    private final Statics saved = Statics.snapshot(Flywheel.class, Prescience.class);
    private final IoHarness h = new IoHarness();
    private final Flywheel flywheel = new Flywheel(h.io, "pollen");
    private final FakeMotor motor = h.motor("pollenFlywheelMotor");

    @After
    public void restoreTunables() { saved.restore(); }

    /** reports `tps` from the motor, then runs update; returns the power the I/O thread wrote */
    private double updateAt(double rpm, double voltage, double tps) {
        motor.velocity = tps;
        h.cycle();
        flywheel.update(rpm, voltage);
        h.cycle();
        return motor.power;
    }

    // If this fails: the flywheel runs the wrong way, brakes when off, or runs the hub's own velocity PID
    @Test
    public void motorIsConfiguredReverseFloatAndWithoutEncoderMode() {
        assertEquals(DcMotorSimple.Direction.REVERSE, motor.direction);
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.mode);
        h.cycle();
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, motor.zeroPower);
    }

    // If this fails: RPM and ticks per second are converted with the wrong ratio, so every shot RPM is off
    @Test
    public void rpmAndTpsConvertWithTheEncoderResolution() {
        assertEquals(280, flywheel.RPMToTPS(600), EPS); // 28 ticks per revolution
        assertEquals(600, flywheel.TPSToRPM(280), EPS);
        assertEquals(1234.5, flywheel.TPSToRPM(flywheel.RPMToTPS(1234.5)), EPS);
    }

    // If this fails: the measured speed reported to the auto shoot gate is not the encoder velocity in RPM
    @Test
    public void getRpmAndTpsComeFromTheNewestEncoderReading() {
        motor.velocity = 280;
        h.cycle();
        assertEquals(600, flywheel.getRPM(), EPS);
        assertEquals(280, flywheel.getTPS(), EPS);
    }

    // If this fails: a negative encoder velocity gives a negative measured TPS
    @Test
    public void getTpsIsAbsolute() {
        motor.velocity = -280;
        h.cycle();
        assertEquals(280, flywheel.getTPS(), EPS);
    }

    // If this fails: feedforward + proportional is wrong; kS/kV/kP applied to the wrong quantity
    @Test
    public void powerIsFeedforwardPlusProportionalAtCalibrationVoltage() {
        Flywheel.FLYWHEEL_kP = 0.001;
        Flywheel.FLYWHEEL_kS = 0.1;
        Flywheel.FLYWHEEL_kV = 0.001;
        // setpoint 280 tps, measured 100: (0.1 + 0.28) + (280 - 100) * 0.001
        assertEquals(0.56, updateAt(600, Prescience.CALIBRATION_VOLTAGE, 100), 1e-9);
    }

    // If this fails: the battery voltage is not what compensates the output (the encoder timestamp was passed instead)
    @Test
    public void lowerBatteryVoltageRaisesPowerInProportion() {
        Flywheel.FLYWHEEL_kP = 0;
        Flywheel.FLYWHEEL_kS = 0.1;
        Flywheel.FLYWHEEL_kV = 0.001;
        double atCalibration = updateAt(600, Prescience.CALIBRATION_VOLTAGE, 280);
        assertEquals(0.38, atCalibration, 1e-9);
        assertEquals(0.76, updateAt(600, Prescience.CALIBRATION_VOLTAGE / 2, 280), 1e-9);
    }

    // If this fails: spin direction of the encoder changes the control output
    @Test
    public void controlUsesMeasuredSpeedMagnitude() {
        Flywheel.FLYWHEEL_kP = 0.001;
        Flywheel.FLYWHEEL_kS = 0;
        Flywheel.FLYWHEEL_kV = 0;
        assertEquals(0.18, updateAt(600, Prescience.CALIBRATION_VOLTAGE, -100), 1e-9);
    }

    // If this fails: an off flywheel (0 RPM) still gets static-friction power and creeps
    @Test
    public void zeroRpmCommandsZeroPowerEvenWithStaticFriction() {
        Flywheel.FLYWHEEL_kS = 0.5;
        assertEquals(0, updateAt(0, Prescience.CALIBRATION_VOLTAGE, 100), 0);
    }

    // If this fails: output outside [-1, 1] reaches the motor, which throws on the I/O thread
    @Test
    public void outputIsClippedToTheMotorRange() {
        Flywheel.FLYWHEEL_kS = 5;
        assertEquals(1, updateAt(600, Prescience.CALIBRATION_VOLTAGE, 0), 0);
        Flywheel.FLYWHEEL_kS = 0;
        Flywheel.FLYWHEEL_kP = 1;
        assertEquals(-1, updateAt(600, Prescience.CALIBRATION_VOLTAGE, 100000), 0);
    }

    // If this fails: the last commanded RPM is not remembered for telemetry
    @Test
    public void lastSetRpmIsTheNewestCommand() {
        updateAt(1500, Prescience.CALIBRATION_VOLTAGE, 0);
        assertEquals(1500, flywheel.getLastSetRPM(), 0);
    }

    // If this fails: raw power is not limited to [0, 1], so a tuner can spin the flywheel backwards
    @Test
    public void powerUpdateClipsToZeroToOne() {
        flywheel.powerUpdate(-0.5);
        h.cycle();
        assertEquals(0, motor.power, 0);
        flywheel.powerUpdate(2);
        h.cycle();
        assertEquals(1, motor.power, 0);
        flywheel.powerUpdate(0.4);
        h.cycle();
        assertEquals(0.4, motor.power, 0);
    }
}
