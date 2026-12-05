package org.firstinspires.ftc.teamcode.io;

import com.qualcomm.robotcore.hardware.DigitalChannel;

/**
 * One raw digital pin on a hub (no inversion, no debouncing), created with {@link #input} or {@link #output}.
 * The mode is fixed at creation, so an input never has a write policy and an output never reads.
 *
 * <ul>
 *   <li>Input: the I/O thread reads the pin per its {@link ReadPeriod}; the loop thread gets {@link #reading()}.
 *       Digital inputs come from the Lynx bulk read, so reading every cycle adds no extra hub command.</li>
 *   <li>Output: the loop thread records the level with {@link #setState}; the I/O thread writes it when it changed.</li>
 * </ul>
 *
 * <p>For a Pololu distance sensor use {@link ProximitySensorDevice}, which inverts the pin for you.
 */
public final class DigitalChannelDevice extends IoDevice {
    private static final double INITIAL_WRITE_ESTIMATE_MILLIS = 2; // one Lynx command over the Control Hub UART

    /** One read of the pin. Immutable. */
    public static final class Reading {
        private final boolean high;
        private final long nanoTime;

        Reading(boolean high, long nanoTime) {
            this.high = high;
            this.nanoTime = nanoTime;
        }

        /** true if the pin read HIGH, false if it read LOW */
        public boolean isHigh() { return high; }

        /** {@link System#nanoTime()} right after the read */
        public long nanoTime() { return nanoTime; }

        /** milliseconds since the read */
        public double ageMillis() { return (System.nanoTime() - nanoTime) / 1e6; }
    }

    private final DigitalChannel pin; // I/O thread only after start
    private final DigitalChannel.Mode mode;
    private final ReadPeriod reads; // never() for an output

    // loop thread -> I/O thread (outputs only)
    private volatile boolean commandedState;

    // I/O thread only
    private boolean hasRead = false;
    private long lastReadNanos = 0;

    // I/O thread -> loop thread
    private volatile Reading reading = null; // inputs only
    private volatile Boolean writtenState = null; // outputs only; null until the first write, so the first write always happens

    /**
     * An input pin, set to INPUT now and read on the I/O thread.
     * @param name  hardware map name of the digital port
     * @param reads how often to read; must be enabled
     * @throws IllegalArgumentException if reads is null or off
     */
    public static DigitalChannelDevice input(IoThread io, String name, ReadPeriod reads) {
        return input(io, io.hw().get(DigitalChannel.class, name), name, reads);
    }

    /**
     * An output pin, set to OUTPUT now; its level is written to the hub when {@link IoThread#start()} runs.
     * @param name         hardware map name of the digital port
     * @param initialState level written in {@link IoThread#start()}: true is HIGH, false is LOW
     * @throws IllegalArgumentException if writePolicy is null
     */
    public static DigitalChannelDevice output(IoThread io, String name, boolean initialState, WritePolicy writePolicy) {
        return output(io, io.hw().get(DigitalChannel.class, name), name, initialState, writePolicy);
    }

    /** {@link #input(IoThread, String, ReadPeriod)} on a given pin; lets tests skip the hardware map */
    static DigitalChannelDevice input(IoRegistry registry, DigitalChannel pin, String name, ReadPeriod reads) {
        if (reads == null) throw new IllegalArgumentException(name + ": read period is null");
        if (!reads.isEnabled()) throw new IllegalArgumentException(name + ": a digital input that never reads does nothing");
        return new DigitalChannelDevice(registry, pin, name, DigitalChannel.Mode.INPUT, reads, WritePolicy.DEFAULT, false);
    }

    /** {@link #output(IoThread, String, boolean, WritePolicy)} on a given pin; lets tests skip the hardware map */
    static DigitalChannelDevice output(IoRegistry registry, DigitalChannel pin, String name, boolean initialState, WritePolicy writePolicy) {
        return new DigitalChannelDevice(registry, pin, name, DigitalChannel.Mode.OUTPUT, ReadPeriod.never(), writePolicy, initialState);
    }

    // an input never writes, so its write policy and write estimate are unused (the same values IoDevice gives a read-only device)
    private DigitalChannelDevice(IoRegistry registry, DigitalChannel pin, String name, DigitalChannel.Mode mode,
                                 ReadPeriod reads, WritePolicy writePolicy, boolean initialState) {
        super(registry, name, writePolicy, mode == DigitalChannel.Mode.OUTPUT ? INITIAL_WRITE_ESTIMATE_MILLIS : 0);
        this.pin = pin;
        this.mode = mode;
        this.reads = reads;
        this.commandedState = initialState;
        pin.setMode(mode);
    }

    public DigitalChannel.Mode mode() { return mode; }

    /**
     * Sets the level the pin should be at; the I/O thread writes it when it differs from what was last written.
     * @param high true for HIGH, false for LOW
     * @throws IllegalStateException if this is an input
     */
    public void setState(boolean high) {
        requireMode(DigitalChannel.Mode.OUTPUT, "setState");
        commandedState = high;
    }

    /** newest level passed to {@link #setState} (or the initial level) @throws IllegalStateException if this is an input */
    public boolean commandedState() {
        requireMode(DigitalChannel.Mode.OUTPUT, "commandedState");
        return commandedState;
    }

    /**
     * level the I/O thread last sent to the hub
     * @throws IllegalStateException if this is an input, or before the first write
     */
    public boolean writtenState() {
        requireMode(DigitalChannel.Mode.OUTPUT, "writtenState");
        Boolean written = writtenState;
        if (written == null) throw new IllegalStateException(name + ": nothing written yet; start the I/O thread first");
        return written;
    }

    /** @throws IllegalStateException if this is an output, or before the I/O thread's first cycle */
    public Reading reading() {
        requireMode(DigitalChannel.Mode.INPUT, "reading");
        Reading newest = reading;
        if (newest == null) throw new IllegalStateException(name + ": no reading; start the I/O thread first");
        return newest;
    }

    @Override
    void readIfDue(long nowNanos) {
        if (!reads.isDue(hasRead, lastReadNanos, nowNanos)) return; // always the case for an output
        reading = new Reading(pin.getState(), System.nanoTime());
        hasRead = true;
        lastReadNanos = nowNanos;
    }

    @Override
    double pendingChange() {
        if (mode == DigitalChannel.Mode.INPUT) return 0;
        Boolean written = writtenState;
        if (written == null) return 1;
        return written.booleanValue() != commandedState ? 1 : 0; // a pin has two levels, so any change is the largest possible
    }

    @Override
    void write() {
        if (mode == DigitalChannel.Mode.INPUT) throw new IllegalStateException(name + ": an input has nothing to write");
        boolean state = commandedState;
        pin.setState(state);
        writtenState = state;
    }

    private void requireMode(DigitalChannel.Mode required, String method) {
        if (mode != required) throw new IllegalStateException(name + ": " + method + " needs a " + required + " pin, this one is an " + mode);
    }
}
