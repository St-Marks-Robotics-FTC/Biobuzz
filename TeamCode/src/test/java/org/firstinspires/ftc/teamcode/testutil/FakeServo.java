package org.firstinspires.ftc.teamcode.testutil;

import com.qualcomm.robotcore.hardware.Servo;

import java.lang.reflect.Proxy;

/** A servo that records every position the device sent it. */
public final class FakeServo {
    public double position = Double.NaN;
    public int setPositionCalls = 0;

    public final Servo servo = (Servo) Proxy.newProxyInstance(
            Servo.class.getClassLoader(), new Class<?>[]{Servo.class},
            (proxy, method, args) -> {
                if (method.getName().equals("setPosition")) {
                    setPositionCalls++;
                    position = (Double) args[0];
                    return null;
                }
                throw new UnsupportedOperationException(method.getName());
            });
}
