package org.firstinspires.ftc.teamcode.io.devices;

import java.lang.reflect.Field;

/** Builds hardware objects for tests when the real class cannot be constructed without a robot. */
final class FakeHardware {
    private FakeHardware() {}

    /**
     * Creates an instance of a test subclass of a hardware class without running any constructor, so the
     * hardware's own constructor (which needs a Lynx or I2C connection) never runs. The subclass must override
     * every method the device under test calls; the rest of the object is uninitialized.
     */
    @SuppressWarnings("unchecked")
    static <T> T allocate(Class<T> type) {
        try {
            Field unsafeField = Class.forName("sun.misc.Unsafe").getDeclaredField("theUnsafe");
            unsafeField.setAccessible(true);
            Object unsafe = unsafeField.get(null);
            return (T) unsafe.getClass().getMethod("allocateInstance", Class.class).invoke(unsafe, type);
        } catch (ReflectiveOperationException e) {
            throw new AssertionError("cannot allocate " + type.getName() + " without a constructor", e);
        }
    }
}
