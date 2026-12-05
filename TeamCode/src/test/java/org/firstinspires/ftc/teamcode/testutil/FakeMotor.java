package org.firstinspires.ftc.teamcode.testutil;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.lang.reflect.Proxy;

/** A motor that records what the device sent it; the test sets what reads return. */
public final class FakeMotor {
    public DcMotorSimple.Direction direction = null;
    public DcMotor.RunMode mode = null;
    public DcMotor.ZeroPowerBehavior zeroPower = null;
    public double power = Double.NaN;
    public int setPowerCalls = 0;
    public int position = 0;
    public double velocity = 0;
    public double amps = 0;

    public final DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(
            DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
            (proxy, method, args) -> {
                switch (method.getName()) {
                    case "setDirection": direction = (DcMotorSimple.Direction) args[0]; return null;
                    case "setMode": mode = (DcMotor.RunMode) args[0]; return null;
                    case "setZeroPowerBehavior": zeroPower = (DcMotor.ZeroPowerBehavior) args[0]; return null;
                    case "setPower": setPowerCalls++; power = (Double) args[0]; return null;
                    case "getCurrentPosition": return position;
                    case "getVelocity": return velocity;
                    case "getCurrent": return amps;
                    default: throw new UnsupportedOperationException(method.getName());
                }
            });
}
