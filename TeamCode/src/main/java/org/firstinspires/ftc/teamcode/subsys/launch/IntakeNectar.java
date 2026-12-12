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
import org.firstinspires.ftc.teamcode.io.core.TimedValue;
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
        OFF, // intake completely unpowered
        FORWARD, // intake full power
        FORWARD_SHOOTING, // lower power while shooting
        HOLD, // intake partially powered, just enough to keep balls in but save power
        REVERSE, // intake full power reverse
    }

    private State state = State.OFF; // what the motor should be doing
    private State appliedState = State.OFF; // what we last wrote to the motor
    private Timer fullTimer;
    private Timer ejectTimer; // time since a wrong-team ball was last seen while ejecting
    double lastIntakeHoldPower = HOLD_POWER;

    private final boolean isBlueTeam;
    private boolean ejecting = false; // true while reversing out a wrong-team ball
    private State resumeState = State.OFF; // while ejecting: the state the robot last asked for, restored when ejecting ends
    private boolean powerSavedOff = false; // true when OFF came from the full-intake power save, not from a command; cleared by any command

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
        sensor1 = new ProximitySensorDevice(io, "nectarSensor1",  ReadPeriod.millis(READ_MILLIS));
        sensor2 = new ProximitySensorDevice(io, "nectarSensor2", ReadPeriod.millis(READ_MILLIS));
        fullTimer = new Timer();
        ejectTimer = new Timer();
    }

    /** Call every loop. Ejects wrong-team balls seen at sensor0, then writes the commanded state to the motor. */
    public void update(boolean overridePowerSave) { // need to continuously update for power save function and caching
        if (overridePowerSave) {
            forwardShooting();
        } else {
            updateEject();

            if (state == State.FORWARD && USE_POWER_SAVE && !overridePowerSave && isFull()) {
                off();
                powerSavedOff = true;
            }

            applyState();
        }
    }

    /** Writes the motor power for {@link #state}, only when it changed (HOLD also when HOLD_POWER changed). */
    private void applyState() {
        if (state == State.HOLD) {
            if (appliedState != State.HOLD || HOLD_POWER != lastIntakeHoldPower) {
                motor.setPower(HOLD_POWER);
                lastIntakeHoldPower = HOLD_POWER;
            }
        } else if (appliedState != state) {
            switch (state) {
                case OFF: motor.setPower(0); break;
                case FORWARD: motor.setPower(1); break;
                case REVERSE: motor.setPower(-1); break;
                default: throw new IllegalStateException("unhandled intake state " + state);
            }
        }
        appliedState = state;
    }


    private void updateEject() {
        boolean wrongTeamBall = isWrongTeamColor();
        if (!ejecting && wrongTeamBall && sensor0.detection().objectDetected()) {
            resumeState = state;
            ejecting = true;
            state = State.REVERSE;
            ejectTimer.reset();
        } else if (ejecting) {
            if (wrongTeamBall) {
                ejectTimer.reset(); // keep reversing until the ball has been gone for EJECT_HOLD_MILLIS
            } else if (ejectTimer.milliseconds() >= EJECT_HOLD_MILLIS) {
                ejecting = false;
                // power save only turned us off because we were full; the eject made room, so resume intake
                state = (resumeState == State.OFF && powerSavedOff) ? State.FORWARD : resumeState;
                fullTimer.reset(); // don't power-save off the instant we resume
            }
        }
    }

    /** True when the sensed ball is the other team's color: more red than blue on blue team, vice versa. */
    private boolean isWrongTeamColor() {
        ColorSensorDevice.ColorReading c = colorSensor.color();
        return isBlueTeam ? c.red() > c.blue() : c.blue() > c.red();
    }

    // we check states to prevent unnecessary writes

    public void off() {
        powerSavedOff = false;
        if (ejecting) {
            resumeState = State.OFF;
        } else {
            state = State.OFF;
        }
    }

    public void forward() {
        powerSavedOff = false;
        if (ejecting) {
            resumeState = State.FORWARD;
        } else {
            state = State.FORWARD;
        }
    }

    public void forwardShooting() {
        if (state != State.FORWARD_SHOOTING) {
            motor.setPower(SHOOTING_POWER);
            state = State.FORWARD_SHOOTING;
        }
    }

    public void toggle() {
        if (ejecting) {
            if (resumeState != State.FORWARD) {
                forward();
            } else {
                off();
            }
        } else {
            if (state != State.FORWARD) {
                forward();
            } else {
                off();
            }
        }
    }

    public void hold() {
        powerSavedOff = false;
        if (ejecting) {
            resumeState = State.HOLD;
        } else {
            state = State.HOLD;
        }
    }

    public void reverse() {
        powerSavedOff = false;
        if (ejecting) {
            resumeState = State.REVERSE;
        } else {
            state = State.REVERSE;
        }
    }

    public void toggleReverse() {
        if (ejecting) {
            if (resumeState != State.REVERSE) {
                reverse();
            } else {
                forward();
            }
        } else {
            if (state != State.REVERSE) {
                reverse();
            } else {
                forward();
            }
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

    public State getState() { return state; }
    public double getCurrent() { return motor.current().value(); } // newest intake current in amps
    public double getVelocity() { return motor.encoder().velocityTps(); } // newest velocity in tps
}
