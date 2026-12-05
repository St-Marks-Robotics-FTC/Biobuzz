package org.firstinspires.ftc.teamcode.testutil;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * A hardware map that hands out fakes by name, creating one on first request for the types the robot uses
 * (motor, servo, digital pin, color sensor, hub). Other objects (a Limelight, say) are added with {@link #register}.
 */
public class FakeHardwareMap extends HardwareMap {
    private Map<String, Object> devices;

    private FakeHardwareMap() { super(null, null); } // never run: see Allocator

    public static FakeHardwareMap create() {
        FakeHardwareMap map = Allocator.allocate(FakeHardwareMap.class);
        map.devices = new HashMap<>();
        return map;
    }

    /** registers hardware under a name before the code under test asks for it */
    public void register(String name, Object device) {
        if (devices.put(name, device) != null) throw new IllegalStateException(name + " is already registered");
    }

    /** the fake registered (or created) under {@code name} @throws IllegalStateException if the name was never requested */
    @SuppressWarnings("unchecked")
    public <T> T fake(Class<T> type, String name) {
        Object device = devices.get(name);
        if (device == null) throw new IllegalStateException("no hardware named " + name + " was requested; have " + devices.keySet());
        return type.cast(device);
    }

    @Override
    @SuppressWarnings("unchecked")
    public <T> T get(Class<? extends T> type, String name) {
        Object existing = devices.get(name);
        if (existing == null) {
            existing = create(type, name);
            devices.put(name, existing);
        }
        Object wrapped = existing;
        // a FakeMotor/FakeServo/FakePin is stored whole so tests reach its recorded state; hand code the hardware inside
        if (wrapped instanceof FakeMotor) wrapped = ((FakeMotor) wrapped).motor;
        else if (wrapped instanceof FakeServo) wrapped = ((FakeServo) wrapped).servo;
        else if (wrapped instanceof FakePin) wrapped = ((FakePin) wrapped).channel;
        if (!type.isInstance(wrapped)) throw new IllegalStateException(name + " is a " + wrapped.getClass() + ", not a " + type);
        return (T) wrapped;
    }

    @Override
    public <T> List<T> getAll(Class<? extends T> type) {
        return Collections.emptyList(); // no real hubs: the IoThread only needs them for bulk-cache control
    }

    private static Object create(Class<?> type, String name) {
        if (type == DcMotorEx.class) return new FakeMotor();
        if (type == Servo.class) return new FakeServo();
        if (type == DigitalChannel.class) return new FakePin();
        if (type == RevColorSensorV3.class) return FakeColorSensor.create();
        if (type == LynxModule.class) return FakeHub.create();
        throw new IllegalStateException("FakeHardwareMap cannot build a " + type.getName() + " for " + name + "; use register()");
    }
}
