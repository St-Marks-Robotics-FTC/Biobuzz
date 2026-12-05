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
    public static boolean USE_POWER_SAVE = true;
    public static int POWER_SAVE_WAIT_INTERVAL = 30; // how often to check for a stalled intake while running
    public static int POWER_SAVE_CHECK_INTERVAL = 30; // how often to update intake power/velocity check in millis
    public static double POWER_SAVE_TRIGGER_AMPS = 6; // if we are drawing more amps than this, trigger power save
    public static double POWER_SAVE_TRIGGER_VELOCITY = 0; // if we have a tps less than this, trigger power save
    public static double HOLD_POWER = 0.0; // minimum power for balls to not fall out of intake
    public static double BALL_PRESENT_MM = 40; // color sensor proximity under this means a ball is in front of it
    public static double COLOR_DOMINANCE = 1.3; // a channel must exceed the other by this factor to call a color
    public static double EJECT_TIME_MS = 400; // how long to run the intake in reverse to spit out a wrong-color ball

    /** end configurables **/

    public enum State {
        OFF, // intake completely unpowered
        FORWARD, // intake full power
        POWER_SAVE, // saving intake power
        HOLD, // intake partially powered, just enough to keep balls in but save power
        REVERSE, // intake full power reverse
        EJECT, // reversing to spit out a wrong-color ball, then back to FORWARD
    }

    public enum PowerSaveTrigger {
        CURRENT,
        VELOCITY,
        SENSORS,
        NOT_TRIGGERED
    }

    public enum BallColor { RED, BLUE, UNKNOWN }

    public enum Alliance {
        RED(BallColor.RED), BLUE(BallColor.BLUE);

        final BallColor ballColor;

        Alliance(BallColor ballColor) { this.ballColor = ballColor; }

        public static Alliance of(boolean isBlueTeam) { return isBlueTeam ? BLUE : RED; }
    }


    private State state = State.OFF;
    private final Timer powerSaveWaitTimer;
    private final Timer powerSaveCheckTimer;
    private PowerSaveTrigger powerSaveTrigger = PowerSaveTrigger.NOT_TRIGGERED;
    double lastIntakeHoldPower = HOLD_POWER;

    private long forwardSinceNanos = 0; // when FORWARD began; power save ignores current read before this

    private final MotorDevice motor; // writes and reads run on the I/O thread
    public final ColorSensorDevice colorSensor;
    public final ProximitySensorDevice sensor0, sensor1, sensor2;

    public IntakeNectar(IoThread io) {
        motor = new MotorDevice(io, "nectarIntakeMotor", new MotorDevice.Config()
                .direction(DcMotorSimple.Direction.FORWARD)
                .zeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT) // don't brake when we turn off the motor
                .readEncoder() // velocity power-save trigger; free from the bulk read
                .readCurrent(ReadPeriod.millis(() -> POWER_SAVE_CHECK_INTERVAL)) // one read per power-save check
                .writePolicy(new WritePolicy(PRIORITY_MULTIPLIER, 100)));

        colorSensor = new ColorSensorDevice(io, "colorSensor", new ColorSensorDevice.Config()
                .distanceReads(ReadPeriod.everyCycle())); // proximity tells us a ball is in front of the sensor

        sensor0 = new ProximitySensorDevice(io, "nectarSensor0", ReadPeriod.everyCycle());
        sensor1 = new ProximitySensorDevice(io, "nectarSensor1",  ReadPeriod.everyCycle());
        sensor2 = new ProximitySensorDevice(io, "nectarSensor2", ReadPeriod.everyCycle());

        powerSaveWaitTimer = new Timer();
        powerSaveCheckTimer = new Timer();
    }

    private Alliance alliance = null; // null = accept every color (tuners, tests)
    private final Timer ejectTimer = new Timer();

    /** from now on, eject any ball that is not this alliance's color */
    public void acceptOnly(Alliance alliance) {
        if (alliance == null) throw new IllegalArgumentException("alliance must not be null; use acceptAll()");
        this.alliance = alliance;
    }

    /** stop ejecting by color */
    public void acceptAll() { alliance = null; }

    /** RED or BLUE when one channel exceeds the other by {@code dominance}x, otherwise UNKNOWN (never guesses) */
    static BallColor classify(float red, float blue, double dominance) {
        if (red > blue * dominance) return BallColor.RED;
        if (blue > red * dominance) return BallColor.BLUE;
        return BallColor.UNKNOWN;
    }

    /** color of the ball in front of the color sensor, UNKNOWN when none is there or the color is ambiguous */
    public BallColor getBallColor() {
        if (colorSensor.distanceMm().value() > BALL_PRESENT_MM) return BallColor.UNKNOWN;
        ColorSensorDevice.ColorReading c = colorSensor.color();
        return classify(c.red(), c.blue(), COLOR_DOMINANCE);
    }

    private boolean isWrongColor() {
        if (alliance == null) return false;
        BallColor ball = getBallColor();
        if (ball == BallColor.UNKNOWN) return false;
        return ball != alliance.ballColor;
    }

    private void eject() {
        motor.setPower(-1);
        state = State.EJECT;
        ejectTimer.reset();
    }

    public void update(boolean overridePowerSave) { // need to continuously update for power save function and caching
        // while launching, balls passing the sensor are ones we already accepted
        boolean takingBalls = state == State.FORWARD || state == State.POWER_SAVE || state == State.HOLD;
        if (takingBalls && !overridePowerSave && isWrongColor()) {
            eject();
            return;
        }
        switch (state) {
            case EJECT:
                if (ejectTimer.milliseconds() >= EJECT_TIME_MS) forward();
                break;
            case OFF:
                off();
                break;
            case FORWARD:
                forward();
                if (USE_POWER_SAVE && !overridePowerSave) {
                    if (isFull()) {
                        powerSaveTrigger = PowerSaveTrigger.SENSORS;
                        enablePowerSave();
                        return;
                    }
                    if (powerSaveCheckTimer.milliseconds() >= POWER_SAVE_CHECK_INTERVAL) {
                        // now we check which of our power save triggers hit
                        // we should ideally do this in order of what reads are the quickest / most accurate
                        if (isCurrentTrigger()) {
                            powerSaveTrigger = PowerSaveTrigger.CURRENT;
                            enablePowerSave();
                            return;
                        } else if (isVelocityTrigger()) {
                            powerSaveTrigger = PowerSaveTrigger.VELOCITY;
                            enablePowerSave();
                            return;
                        } else {
                            powerSaveTrigger = PowerSaveTrigger.NOT_TRIGGERED;
                            powerSaveCheckTimer.reset(); // wait POWER_SAVE_CHECK_INTERVAL before next reading
                            return;
                        }
                    }
                    // else: don't waste loop time
                }
                break;
            case POWER_SAVE:
                // waiting with intake off and then after a while going back to on
                if (powerSaveWaitTimer.milliseconds() >= POWER_SAVE_WAIT_INTERVAL || overridePowerSave) {
                    // we've waiting long enough, turn intake back on
                    forward();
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
            powerSaveTrigger = PowerSaveTrigger.NOT_TRIGGERED;
            state = State.FORWARD;
            powerSaveCheckTimer.reset();
            forwardSinceNanos = System.nanoTime();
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

    public boolean isCurrentTrigger() { // whether our current amps is over our trigger amps
        TimedValue current = motor.current();
        if (current.nanoTime() < forwardSinceNanos) return false; // read before we went forward: says nothing about a stall now
        return current.value() >= POWER_SAVE_TRIGGER_AMPS;
    }
    public boolean isVelocityTrigger() { // whether our current velocity is under our trigger velocity
        return getVelocity() <= POWER_SAVE_TRIGGER_VELOCITY;
    }
    private void enablePowerSave() {
        state = State.POWER_SAVE;
        powerSaveWaitTimer.reset();
        motor.setPower(HOLD_POWER); // save power
    }

    public boolean isFull() {
        return sensor0.detection().objectDetected()
                && sensor1.detection().objectDetected()
                && sensor2.detection().objectDetected();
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

    public PowerSaveTrigger getPowerSaveTrigger() { return powerSaveTrigger; }
    public State getState() { return state; }
    public double getCurrent() { return motor.current().value(); } // newest intake current in amps
    public double getVelocity() { return motor.encoder().velocityTps(); } // newest velocity in tps
}
