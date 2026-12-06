package org.firstinspires.ftc.teamcode.subsys;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.utils.Timer;

import org.firstinspires.ftc.teamcode.hwScheduler.HWScheduler;
import org.firstinspires.ftc.teamcode.hwScheduler.SServo;

@Configurable
public class Flower {
    /** configurables **/

    public static double PRIORITY_MULTIPLIER = 1.0;
    public static int    SHAKE_MILLIS = 80; // flower shake: time between flips, in ms (real period is rounded up to the loop length)
    public static double POS_DOWN = 1.0;
    public static double POS_UP = 0.569;
    public static double SHAKE_AMOUNT = 0.08; // flower shake: servo position amplitude (NOT a time) around flowerDown

    /** end configurables **/

    private final SServo flowerServo;

    private enum State {
        UP,
        SHAKE_HIGH,
        SHAKE_LOW,
        DOWN
    }

    /** Must match the position commanded in the constructor; goUp/goDown skip the write when the state already matches. */
    private Flower.State state = Flower.State.UP;
    private final Timer shakeTimer;

    public Flower(HWScheduler scheduler) {
        flowerServo = new SServo("flowerServo", PRIORITY_MULTIPLIER, scheduler.hw());
        scheduler.addDevice(flowerServo);
        flowerServo.setPosition(POS_UP); // start up; written when the Robot force-updates at the end of init

        shakeTimer = new Timer();
    }

    public void goUp() {
        if (state != Flower.State.UP) {
            flowerServo.setPosition(POS_UP);
            state = Flower.State.UP;
        }
    }

    public void startShake() {
        if (state != State.SHAKE_HIGH && state != State.SHAKE_LOW) {
            flowerServo.setPosition(shakeHighPosition());
            state = State.SHAKE_HIGH;

            shakeTimer.reset();
        }
    }

    public void update() { // shake n bake
        if (state == State.SHAKE_HIGH && shakeTimer.milliseconds() > SHAKE_MILLIS) {
            flowerServo.setPosition(POS_DOWN);
            state = State.SHAKE_LOW;

            shakeTimer.reset();
        } else if (state == State.SHAKE_LOW && shakeTimer.milliseconds() > SHAKE_MILLIS) {
            flowerServo.setPosition(shakeHighPosition());
            state = State.SHAKE_HIGH;

            shakeTimer.reset();
        }
    }

    private static double shakeHighPosition() {
        return POS_DOWN - (SHAKE_AMOUNT);
    }

    public void goDown() {
        if (state != Flower.State.DOWN) {
            flowerServo.setPosition(POS_DOWN);
            state = Flower.State.DOWN;
        }
    }

    public boolean isUp() {
        return state == Flower.State.UP;
    }

    public void setServoRaw(double pos) {
        flowerServo.setPosition(pos);
    }
}
