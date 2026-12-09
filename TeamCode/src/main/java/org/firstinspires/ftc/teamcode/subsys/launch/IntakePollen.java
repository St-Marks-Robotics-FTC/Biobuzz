package org.firstinspires.ftc.teamcode.subsys.launch;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.teamcode.io.core.IoThread;
import org.firstinspires.ftc.teamcode.io.devices.MotorDevice;
import org.firstinspires.ftc.teamcode.io.devices.ProximitySensorDevice;
import org.firstinspires.ftc.teamcode.io.core.ReadPeriod;
import org.firstinspires.ftc.teamcode.io.core.TimedValue;
import org.firstinspires.ftc.teamcode.io.core.WritePolicy;

@Configurable
public class IntakePollen {
    /** configurables **/

    public static double PRIORITY_MULTIPLIER = 1;
    public static boolean USE_POWER_SAVE = true;
    public static double FULL_AMPS = 5; // if we are drawing more amps than this, we have the fourth ball
    public static long READ_CURRENT_MILLIS = 30;
    public static double HOLD_POWER = 0.0; // minimum power for balls to not fall out of intake
    public static long READ_MILLIS = 50;
    public static double FULL_DELAY = 200;
    public static double SHOOTING_POWER = 1.0;

    /** end configurables **/

    public enum State {
        OFF, // intake completely unpowered
        FORWARD, // intake full power
        FORWARD_SHOOTING, // lower power while shooting
        HOLD, // intake partially powered, just enough to keep balls in but save power
        REVERSE, // intake full power reverse
    }

    private State state = State.OFF;
    private Timer fullTimer;
    double lastIntakeHoldPower = HOLD_POWER;

    private final MotorDevice motor; // writes and reads run on the I/O thread
    public final ProximitySensorDevice sensor0, sensor1, sensor2, sensor3;

    public IntakePollen(IoThread io) {
        motor = new MotorDevice(io, "pollenIntakeMotor", new MotorDevice.Config()
                .direction(DcMotorSimple.Direction.FORWARD)
                .zeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT) // don't brake when we turn off the motor
                .readEncoder() // velocity power-save trigger; free from the bulk read
                .readCurrent(ReadPeriod.millis(() -> READ_CURRENT_MILLIS)) // one read per power-save check
                .writePolicy(new WritePolicy(PRIORITY_MULTIPLIER, 100)));

        sensor0 = new ProximitySensorDevice(io, "pollenSensor0", ReadPeriod.millis(READ_MILLIS));
        sensor1 = new ProximitySensorDevice(io, "pollenSensor1", ReadPeriod.millis(READ_MILLIS));
        sensor2 = new ProximitySensorDevice(io, "pollenSensor2", ReadPeriod.millis(READ_MILLIS));
        sensor3 = new ProximitySensorDevice(io, "pollenSensor3", ReadPeriod.millis(READ_MILLIS));

        fullTimer = new Timer();
    }
    public void update(boolean overridePowerSave) { // need to continuously update for power save function and caching
        switch (state) {
            case OFF:
                off();
                break;
            case FORWARD:
                if (isFull() && USE_POWER_SAVE && !overridePowerSave) {
                    off();
                    return;
                } else {
                    forward();
                }
                break;
            case FORWARD_SHOOTING:
                forwardShooting();
                break;
            case HOLD:
                hold();
                if (HOLD_POWER != lastIntakeHoldPower) {
                    motor.setPower(HOLD_POWER);
                    lastIntakeHoldPower = HOLD_POWER;
                }
                break;
            case REVERSE:
                reverse();
                break;
        }
    }

    // we check states to prevent unnecessary writes

    public void off() {
        if (state != State.OFF) {
            motor.setPower(0);
            state = State.OFF;
        }
    }

    public void forward() {
        if (state != State.FORWARD) {
            motor.setPower(1);
            state = State.FORWARD;
        }
    }

    public void forwardShooting() {
        if (state != State.FORWARD_SHOOTING) {
            motor.setPower(SHOOTING_POWER);
            state = State.FORWARD;
        }
    }

    public void toggle() {
        if (state != State.FORWARD) {
            forward();
        } else {
            off();
        }
    }

    public void hold() {
        if (state != State.HOLD) {
            motor.setPower(HOLD_POWER);
            state = State.HOLD;
        }
    }

    public void reverse() {
        if (state != State.REVERSE) {
            motor.setPower(-1);
            state = State.REVERSE;
        }
    }

    public void toggleReverse() {
        if (state == State.REVERSE) {
            forward();
        } else {
            reverse();
        }
    }

    public boolean isFull() {
        if (ballCount() < 4) {
            fullTimer.reset();
            return false;
        }
        if (ballCount() == 4 && fullTimer.milliseconds() >= FULL_DELAY) {
            return true;
        }
        return false;
    }

    public int ballCount() {
        int ballCount = 0;
        if (sensor0.detection().objectDetected()) ballCount++;
        if (sensor1.detection().objectDetected()) ballCount++;
        if (sensor2.detection().objectDetected()) ballCount++;
        if (sensor3.detection().objectDetected()) ballCount++;

        if (ballCount == 3 && getCurrent() >= FULL_AMPS) ballCount = 4;

        return ballCount;
    }

    /** getter methods **/

    public boolean isOff() {
        return state == State.OFF;
    }

    public boolean isForward() {
        return state == State.FORWARD;
    }

    public boolean isHold() {
        return state == State.HOLD;
    }

    public boolean isReverse() {
        return state == State.REVERSE;
    }

    public State getState() { return state; }
    public double getCurrent() { return motor.current().value(); } // newest intake current in amps
    public double getVelocity() { return motor.encoder().velocityTps(); } // newest velocity in tps
}
