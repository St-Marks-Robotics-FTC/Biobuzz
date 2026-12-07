package org.firstinspires.ftc.teamcode.subsys.launch;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.io.core.IoThread;
import org.firstinspires.ftc.teamcode.io.devices.ServoDevice;
import org.firstinspires.ftc.teamcode.io.core.WritePolicy;

@Configurable
public class Transfer {
    /** configurables **/

    public static double PRIORITY_MULTIPLIER = 1; // open/close is a small position change, but VITAL
    public static double POLLEN_POS_OPEN = 0.958;
    public static double POLLEN_POS_CLOSED = 0.728;

    public static double NECTAR_POS_OPEN = 0.030;
    public static double NECTAR_POS_CLOSED = 0.400;

    /** end configurables **/

    private final ServoDevice servo;
    private boolean isPollen;

    private enum State {
        OPEN,
        CLOSED
    }

    private State state = State.CLOSED;

    public Transfer(IoThread io, boolean isPollen) {
        this.isPollen = isPollen;
        // starts closed; the I/O thread writes it when it starts, so the servo moves during init
        String ballType = isPollen ? "pollen" : "nectar";
        servo = new ServoDevice(io, ballType + "TransferServo",
                isPollen ? POLLEN_POS_CLOSED : NECTAR_POS_CLOSED,
                new WritePolicy(PRIORITY_MULTIPLIER, 100));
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
