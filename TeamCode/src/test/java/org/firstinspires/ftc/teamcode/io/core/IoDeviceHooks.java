package org.firstinspires.ftc.teamcode.io.core;

/**
 * Lets tests in other packages call the I/O-thread hooks that {@link IoDevice} keeps protected. Used for devices
 * that inherit a hook instead of overriding it (e.g. a read-only device's default {@code pendingChange}).
 */
public final class IoDeviceHooks {
    private IoDeviceHooks() {}

    public static void readIfDue(IoDevice device, long nowNanos) { device.readIfDue(nowNanos); }

    public static double pendingChange(IoDevice device) { return device.pendingChange(); }

    public static void write(IoDevice device) { device.write(); }
}
