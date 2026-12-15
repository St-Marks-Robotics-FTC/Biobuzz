package org.firstinspires.ftc.teamcode.subsys.launch;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.io.devices.ColorSensorDevice;
import org.firstinspires.ftc.teamcode.io.core.IoThread;
import org.firstinspires.ftc.teamcode.io.devices.MotorDevice;
import org.firstinspires.ftc.teamcode.io.devices.ProximitySensorDevice;
import org.firstinspires.ftc.teamcode.io.core.ReadPeriod;
import org.firstinspires.ftc.teamcode.io.core.WritePolicy;

@Configurable
public class IntakeNectar {
    /** configurables **/

    public static double PRIORITY_MULTIPLIER = 1;
    public static boolean USE_POWER_SAVE = false;
    public static int POWER_SAVE_CHECK_INTERVAL = 30; // how often to update intake power/velocity check in millis
    public static double HOLD_POWER = 0.0; // minimum power for balls to not fall out of intake
    public static long READ_MILLIS = 50;
    public static long FULL_DELAY = 800;
    public static long EJECT_HOLD_MILLIS = 400; // keep reversing this long after the wrong-team color is last seen
    public static double SHOOTING_POWER = 0.8;

    /** end configurables **/

    public enum State {
        OFF, // no power
        FORWARD, // full power
        FORWARD_SHOOTING, // lower power while shooting
        HOLD, // intake partially powered, just enough to keep balls in but save power
        REVERSE,
        EJECT, // same as reverse but returns to queueState when done
    }

    private State state = State.OFF;
    private Timer fullTimer;
    private Timer ejectTimer; // time since a wrong-team ball was last seen while ejecting
    double lastIntakeHoldPower = HOLD_POWER;

    private final boolean isBlueTeam;
    private State queueState = State.OFF; // restore to this state after an eject

    private final MotorDevice motor; // writes and reads run on the I/O thread
    public final ColorSensorDevice colorSensor;
    public final ProximitySensorDevice sensor0, sensor1, sensor2;

    public IntakeNectar(IoThread io, boolean isBlueTeam) {
        this.isBlueTeam = isBlueTeam;
        motor = new MotorDevice(io, "nectarIntakeMotor", new MotorDevice.Config()
                .direction(DcMotorSimple.Direction.REVERSE)
                .zeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT) // don't brake when we turn off the motor
                .readEncoder() // velocity power-save trigger; free from the bulk read
                .readCurrent(ReadPeriod.millis(() -> POWER_SAVE_CHECK_INTERVAL)) // one read per power-save check
                .writePolicy(new WritePolicy(PRIORITY_MULTIPLIER, 100)));

        colorSensor = new ColorSensorDevice(io, "colorSensor", new ColorSensorDevice.Config().colorReads(ReadPeriod.millis(50))); // default settings

        sensor0 = new ProximitySensorDevice(io, "nectarSensor0", ReadPeriod.millis(READ_MILLIS));
        sensor1 = new ProximitySensorDevice(io, "nectarSensor1", ReadPeriod.millis(READ_MILLIS));
        sensor2 = new ProximitySensorDevice(io, "nectarSensor2", ReadPeriod.millis(READ_MILLIS));
        fullTimer = new Timer();
        ejectTimer = new Timer();
    }

    public void update(boolean overridePowerSave) { // need to continuously update for power save function and caching
        switch (state) {
            case OFF:
                break; // do nothing
            case REVERSE:
                break; // do nothing
            case FORWARD_SHOOTING:
                break; // don't eject while shooting
            case FORWARD:
                if (!overridePowerSave && checkEject()) break;
                if (isFull() && USE_POWER_SAVE && !overridePowerSave) {
                    off();
                }
                break;
            case HOLD:
                if (!overridePowerSave && checkEject()) break;
                if (HOLD_POWER != lastIntakeHoldPower) {
                    motor.setPower(HOLD_POWER);
                    lastIntakeHoldPower = HOLD_POWER;
                }
                break;
            case EJECT:
                if (isWrongTeamColor()) {
                    ejectTimer.reset(); // keep reversing until the ball has been gone for EJECT_HOLD_MILLIS
                } else if (ejectTimer.milliseconds() >= EJECT_HOLD_MILLIS) {
                    setState(queueState);
                }
                break;
        }
    }

    // return true if we start ejecting
    private boolean checkEject() {
        if (isWrongTeamColor() && sensor0.detection().objectDetected()) {
            queueState = state;
            ejectTimer.reset();
            setState(State.EJECT);
            return true;
        }
        return false;
    }

    private boolean isWrongTeamColor() {
        ColorSensorDevice.ColorReading c = colorSensor.color();
        return isBlueTeam ? c.red() > c.blue() : c.blue() > c.red();
    }

    // instantly set a state (override wrong color reverse)
    private void setState(State newState) {
        if (state == newState) return;
        switch (newState) {
            case OFF: motor.setPower(0); break;
            case FORWARD: motor.setPower(1); break;
            case FORWARD_SHOOTING: motor.setPower(SHOOTING_POWER); break;
            case HOLD:
                motor.setPower(HOLD_POWER);
                lastIntakeHoldPower = HOLD_POWER;
                break;
            case REVERSE:
            case EJECT:
                motor.setPower(-1);
                break;
        }
        state = newState;
    }

    // queue a state to apply after we're done reversing exiting the ball
    private void queueState(State newState) {
        if (state == State.EJECT) {
            queueState = newState;
        } else {
            setState(newState);
        }
    }

    private State getQueuedState() {
        return state == State.EJECT ? queueState : state;
    }

    public void off() {
        queueState(State.OFF);
    }

    public void forward() {
        queueState(State.FORWARD);
    }

    // shooting forces a state write
    public void forwardShooting() {
        setState(State.FORWARD_SHOOTING);
    }

    public void toggle() {
        if (getQueuedState() != State.FORWARD) {
            forward();
        } else {
            off();
        }
    }

    public void hold() {
        queueState(State.HOLD);
    }

    public void reverse() {
        queueState(State.REVERSE);
    }

    public void toggleReverse() {
        if (getQueuedState() != State.REVERSE) {
            reverse();
        } else {
            forward();
        }
    }

    public boolean isFull() {
        if (ballCount() < 3) {
            fullTimer.reset();
            return false;
        }
        if (ballCount() == 3 && fullTimer.milliseconds() >= FULL_DELAY) {
            return true;
        }
        return false;
    }

    public int ballCount() {
        int ballCount = 0;
        if (sensor0.detection().objectDetected()) ballCount++;
        if (sensor1.detection().objectDetected()) ballCount++;
        if (sensor2.detection().objectDetected()) ballCount++;


        if (ballCount < 3) {
            fullTimer.reset();
        } else if (fullTimer.milliseconds() <= FULL_DELAY) {
            ballCount = 2;
        }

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

    public boolean isEjecting() {
        return state == State.EJECT;
    }

    public State getState() { return state; }
    public double getCurrent() { return motor.current().value(); } // newest intake current in amps
    public double getVelocity() { return motor.encoder().velocityTps(); } // newest velocity in tps
}
