package org.firstinspires.ftc.teamcode.subsys.launch;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.io.core.IoThread;
import org.firstinspires.ftc.teamcode.io.devices.ServoDevice;
import org.firstinspires.ftc.teamcode.io.core.WritePolicy;

@Configurable
public class Turret {
    /** configurables **/

    // servo amounts
    public static double SERVO_MAX_LEFT = 0.863;
    public static double SERVO_OFFSET = 0.03; // servo position where the turret is centered
    public static double SERVO_MAX_RIGHT  = 0.209;
    public static double MAX_RANGE_DEGREES = 375;

    /** end configurables **/

    private final ServoDevice servo;
    private double lastAngle;

    public Turret(IoThread io) {
        servo = new ServoDevice(io, "turretServo", 0.5, WritePolicy.DEFAULT); // centered until the first updateAngle
        servo.setPosition(0.5 + SERVO_OFFSET);
        lastAngle = 0;
    }

    public void updateAngle(double angle) {
        angle = AngleUnit.normalizeRadians(angle);

        double pos = Range.scale(angle, Math.toRadians(-MAX_RANGE_DEGREES / 2.0), Math.toRadians(MAX_RANGE_DEGREES / 2.0), 0, 1);
        pos += SERVO_OFFSET; // TODO: check this

        pos = Range.clip(pos, SERVO_MAX_RIGHT, SERVO_MAX_LEFT);
        servo.setPosition(pos);

        lastAngle = angle;
    }

    public void updateRawPos(double pos) {
        pos = Range.clip(pos, 0.0, 1.0);
        servo.setPosition(pos);
    }

    public double getLastAngle() {
        return lastAngle;
    }
    public boolean canReach() { // whether the servo can reach the angle it is currently set to
        return SERVO_MAX_RIGHT <= lastAngle && lastAngle <= SERVO_MAX_LEFT;
    }
}
