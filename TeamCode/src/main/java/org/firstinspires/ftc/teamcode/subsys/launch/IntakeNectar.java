package org.firstinspires.ftc.teamcode.subsys.launch;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.io.ColorSensorDevice;
import org.firstinspires.ftc.teamcode.io.IoThread;
import org.firstinspires.ftc.teamcode.io.MotorDevice;
import org.firstinspires.ftc.teamcode.io.ProximitySensorDevice;
import org.firstinspires.ftc.teamcode.io.ReadPeriod;
import org.firstinspires.ftc.teamcode.io.TimedValue;
import org.firstinspires.ftc.teamcode.io.WritePolicy;

@Configurable
public class IntakeNectar {
    /** configurables **/

    public static double PRIORITY_MULTIPLIER = 1;
    public static boolean USE_POWER_SAVE = true;
    public static int POWER_SAVE_CHECK_INTERVAL = 30; // how often to update intake power/velocity check in millis
    public static double HOLD_POWER = 0.0; // minimum power for balls to not fall out of intake
    public static long READ_MILLIS = 50;
    public static long FULL_DELAY = 100;
    public static double WRONG_COLOR_MIN = 0.05; // min normalized brightness of the other team's color channel to count as a ball
    public static double WRONG_COLOR_RATIO = 1.5; // other team's channel must exceed our team's channel by this factor

    /** end configurables **/

    public enum State {
        OFF, // intake completely unpowered
        FORWARD, // intake full power
        HOLD, // intake partially powered, just enough to keep balls in but save power
        REVERSE, // intake full power reverse
    }

    private State state = State.OFF; // what the motor is actually doing
    private Timer fullTimer;
    double lastIntakeHoldPower = HOLD_POWER;

    private final boolean isBlueTeam;
    private boolean ejecting = false; // true while reversing out a wrong-team ball
    private State resumeState = State.OFF; // while ejecting: the state the robot last asked for, restored when ejecting ends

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
    }
    /** Call every loop. Ejects wrong-team balls seen at sensor0, otherwise runs the commanded state. */
    public void update(boolean overridePowerSave) { // need to continuously update for power save function and caching
        if (updateEject()) return; // ejecting owns the motor; the state machine below must not touch it

        switch (state) {
            case OFF:
                off();
                break;
            case FORWARD:
                forward();
                if (USE_POWER_SAVE && !overridePowerSave) {
                    if (isFull()) {
                        off();
                    } else {
                        forward();
                    }
                }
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

    private void updateEject() {
        boolean wrongTeamBall = isWrongTeamColor();
        if (!ejecting && wrongTeamBall && sensor0.detection().objectDetected()) {
            resumeState = state;
            ejecting = true;
            state = State.REVERSE;
        } else if (ejecting && !wrongTeamBall) {
            ejecting = false;
            state = resumeState;
        }
    }

    private boolean isWrongTeamColor() {
        ColorSensorDevice.ColorReading c = colorSensor.color();
        double wrong = isBlueTeam ? c.red() : c.blue();
        double right = isBlueTeam ? c.blue() : c.red();
        return wrong >= WRONG_COLOR_MIN && wrong > right * WRONG_COLOR_RATIO;
    }

    // we check states to prevent unnecessary writes

    public void off() {
        if (ejecting) {
            resumeState = State.OFF;
        } else {
            state = State.OFF;
        }
    }

    public void forward() {
        if (ejecting) {
            resumeState = State.FORWARD;
        } else {
            state = State.FORWARD;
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
        if (ejecting) {
            resumeState = State.HOLD;
        } else {
            state = State.HOLD;
        }
    }

    public void reverse() {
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
