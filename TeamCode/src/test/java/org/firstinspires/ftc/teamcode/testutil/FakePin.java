package org.firstinspires.ftc.teamcode.testutil;

import com.qualcomm.robotcore.hardware.DigitalChannel;

import java.lang.reflect.Proxy;

/** A digital pin the test drives. {@code level} defaults to HIGH, which a proximity sensor reads as "no object". */
public final class FakePin {
    public DigitalChannel.Mode mode = null;
    public boolean level = true;

    public final DigitalChannel channel = (DigitalChannel) Proxy.newProxyInstance(
            DigitalChannel.class.getClassLoader(), new Class<?>[]{DigitalChannel.class},
            (proxy, method, args) -> {
                switch (method.getName()) {
                    case "setMode": mode = (DigitalChannel.Mode) args[0]; return null;
                    case "getState": return level;
                    default: throw new UnsupportedOperationException(method.getName());
                }
            });

    /** puts an object in front of a proximity sensor on this pin (its output drives LOW) */
    public void setObjectDetected(boolean detected) { level = !detected; }
}
