package org.firstinspires.ftc.teamcode.subsys.launch;

import org.firstinspires.ftc.teamcode.hwScheduler.HWScheduler;
import org.firstinspires.ftc.teamcode.hwScheduler.SServo;

public class Transfer {
    /** configurables **/

    public static double PRIORITY_MULTIPLIER = 1; // open/close is a small position change, but VITAL
    public static double POLLEN_POS_OPEN = 0.958;
    public static double POLLEN_POS_CLOSED = 0.728;

    public static double NECTAR_POS_OPEN = 0.030;
    public static double NECTAR_POS_CLOSED = 0.400;

    /** end configurables **/

    private final SServo servo;
    private boolean isPollen;

    private enum State {
        OPEN,
        CLOSED
    }

    private State state = State.CLOSED;

    public Transfer(HWScheduler scheduler, boolean isPollen) {
        this.isPollen = isPollen;
        String ballType = isPollen ? "pollen" : "nectar";
        servo = new SServo(ballType + "TransferServo", PRIORITY_MULTIPLIER, scheduler.hw());
        scheduler.addDevice(servo);
        servo.setPosition(isPollen ? POLLEN_POS_CLOSED : NECTAR_POS_CLOSED); // starts closed; written when the Robot force-updates at the end of init
    }

    public void toggle() {
        if (isOpen()) close();
        else open();
    }

    public void open() {
        if (state != State.OPEN) {
            servo.setPosition(isPollen ? POLLEN_POS_OPEN : NECTAR_POS_OPEN);
            state = State.OPEN;
        }
    }

    public void close() {
        if (state != State.CLOSED) {
            servo.setPosition(isPollen ? POLLEN_POS_CLOSED : NECTAR_POS_CLOSED);
            state = State.CLOSED;
        }
    }

    public boolean isOpen() {
        return state == State.OPEN;
    }

    public void setServoRaw(double pos) {
        servo.setPosition(pos);
    }
}
