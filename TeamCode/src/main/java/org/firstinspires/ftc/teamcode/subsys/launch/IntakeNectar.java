package org.firstinspires.ftc.teamcode.subsys.launch;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotorEx;


import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.hwScheduler.HWScheduler;
import org.firstinspires.ftc.teamcode.hwScheduler.SMotor;
import org.firstinspires.ftc.teamcode.subsys.ProximitySensor;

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

    /** end configurables **/

    public enum State {
        OFF, // intake completely unpowered
        FORWARD, // intake full power
        POWER_SAVE, // saving intake power
        HOLD, // intake partially powered, just enough to keep balls in but save power
        REVERSE, // intake full power reverse
    }

    public enum PowerSaveTrigger {
        CURRENT,
        VELOCITY,
        SENSORS,
        NOT_TRIGGERED
    }

    private State state = State.OFF;
    private final Timer powerSaveWaitTimer;
    private final Timer powerSaveCheckTimer;
    private PowerSaveTrigger powerSaveTrigger = PowerSaveTrigger.NOT_TRIGGERED;
    double lastIntakeHoldPower = HOLD_POWER;

    private final SMotor motor; // writes go through the scheduler, reads go straight to motor.m
    public final RevColorSensorV3 colorSensor;
    public final ProximitySensor sensor0, sensor1, sensor2;

    public IntakeNectar(HWScheduler scheduler) {
        motor = new SMotor("nectarIntakeMotor", PRIORITY_MULTIPLIER, scheduler.hw());
        scheduler.addDevice(motor);

        // one-time config, so it doesn't need to be scheduled
        motor.m.setDirection(DcMotorEx.Direction.REVERSE);
        motor.m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT); // don't brake when we turn off the motor
        motor.m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER); // we only use the encoder to read velocity

        colorSensor = scheduler.hw().get(RevColorSensorV3.class, "colorSensor"); // default settings

        sensor0 = new ProximitySensor(scheduler.hw(), "nectarSensor0");
        sensor1 = new ProximitySensor(scheduler.hw(), "nectarSensor1");
        sensor2 = new ProximitySensor(scheduler.hw(), "nectarSensor2");

        powerSaveWaitTimer = new Timer();
        powerSaveCheckTimer = new Timer();
    }
    public void update(boolean overridePowerSave) { // need to continuously update for power save function and caching
        switch (state) {
            case OFF:
                off();
                break;
            case FORWARD:
                forward();
                if (USE_POWER_SAVE && !overridePowerSave) {
                    if (isFull()) {
                        powerSaveTrigger = PowerSaveTrigger.SENSORS;
                        enablePowerSave();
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
        return getCurrent() >= POWER_SAVE_TRIGGER_AMPS;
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
        return sensor0.objectDetected()
                && sensor1.objectDetected()
                && sensor2.objectDetected();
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
    public double getCurrent() { return motor.m.getCurrent(CurrentUnit.AMPS); } // intake current in amps; every call is a Lynx command
    public double getVelocity() { return motor.m.getVelocity(); } // velocity in tps
}
