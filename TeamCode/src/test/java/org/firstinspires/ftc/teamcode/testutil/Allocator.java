package org.firstinspires.ftc.teamcode.testutil;

import java.lang.reflect.Field;

/** Builds instances of hardware classes whose own constructors need a robot connection. */
public final class Allocator {
    private Allocator() {}

    /**
     * Creates an instance of a test subclass without running any constructor or field initializer. The subclass
     * must override every method the code under test calls, and fields must be assigned after allocation.
     */
    @SuppressWarnings("unchecked")
    public static <T> T allocate(Class<T> type) {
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
