package org.firstinspires.ftc.teamcode.io;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

public class DigitalChannelDeviceTest {
    private static final long MS = 1_000_000L;

    /** a pin that records every call the device makes to it; the test sets the level an input reads */
    private static final class FakePin {
        DigitalChannel.Mode mode = null;
        boolean level = false;
        int setStateCalls = 0;
        int getStateCalls = 0;

        final DigitalChannel channel = (DigitalChannel) Proxy.newProxyInstance(
                DigitalChannel.class.getClassLoader(), new Class<?>[]{DigitalChannel.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setMode":
                            mode = (DigitalChannel.Mode) args[0];
                            return null;
                        case "setState":
                            setStateCalls++;
                            level = (Boolean) args[0];
                            return null;
                        case "getState":
                            getStateCalls++;
                            return level;
                        default:
                            throw new UnsupportedOperationException(method.getName());
                    }
                });
    }

    private final List<IoDevice> devices = new ArrayList<>();
    private final FakePin pin = new FakePin();

    private DigitalChannelDevice output(boolean initialState) {
        return DigitalChannelDevice.output(devices::add, pin.channel, "out", initialState, WritePolicy.DEFAULT);
    }

    private DigitalChannelDevice input(ReadPeriod reads) {
        return DigitalChannelDevice.input(devices::add, pin.channel, "in", reads);
    }

    // If this fails: an output is left in the wrong mode, or its level is sent before the I/O thread starts
    @Test
    public void outputSetsOutputModeAndWritesNothingYet() {
        output(true);
        assertEquals(DigitalChannel.Mode.OUTPUT, pin.mode);
        assertEquals(0, pin.setStateCalls);
    }

    // If this fails: the init level of an output never reaches the hardware, so it floats until the first change
    @Test
    public void outputOwesOneWriteBeforeAnyChangeForBothInitialLevels() {
        for (boolean initial : new boolean[]{false, true}) {
            assertEquals("initial " + initial, 1, output(initial).pendingChange(), 0);
            devices.clear();
        }
    }

    // If this fails: the init write sends the wrong level, or leaves the output still pending after the write
    @Test
    public void firstWriteSendsInitialLevelThenGoesIdleForBothInitialLevels() {
        for (boolean initial : new boolean[]{false, true}) {
            DigitalChannelDevice out = output(initial);
            out.write();
            assertEquals("pin level, initial " + initial, initial, pin.level);
            assertEquals("writtenState, initial " + initial, initial, out.writtenState());
            assertEquals("pending, initial " + initial, 0, out.pendingChange(), 0);
            devices.clear();
        }
    }

    // If this fails: a new commanded level is not scheduled, or reaches the pin before the I/O thread writes it
    @Test
    public void newLevelIsPendingUntilWrittenThenReachesPin() {
        DigitalChannelDevice out = output(false);
        out.write();
        out.setState(true);
        assertEquals(1, out.pendingChange(), 0);
        assertFalse("setState must not touch hardware", pin.level);
        assertFalse(out.writtenState());
        out.write();
        assertTrue(pin.level);
        assertTrue(out.writtenState());
        assertEquals(0, out.pendingChange(), 0);
    }

    // If this fails: toggling and un-toggling inside one loop costs a Lynx command for no change
    @Test
    public void returningToWrittenLevelBeforeWriteCancelsTheChange() {
        DigitalChannelDevice out = output(false);
        out.write();
        out.setState(true);
        out.setState(false);
        assertEquals(0, out.pendingChange(), 0);
    }

    // If this fails: several commands made between writes each cost a write, or an old command wins over the newest
    @Test
    public void writeSendsOnlyTheNewestCommandOnce() {
        DigitalChannelDevice out = output(false);
        out.write();
        int before = pin.setStateCalls;
        out.setState(true);
        out.setState(false);
        out.setState(true);
        out.write();
        assertEquals(1, pin.setStateCalls - before);
        assertTrue(pin.level);
        assertTrue(out.commandedState());
    }

    // If this fails: writtenState() reports a level that was never sent to the hub
    @Test(expected = IllegalStateException.class)
    public void writtenStateThrowsBeforeFirstWrite() {
        output(true).writtenState();
    }

    // If this fails: an output spends a hub read every cycle for a value nobody asked for
    @Test
    public void outputNeverReadsThePin() {
        DigitalChannelDevice out = output(true);
        out.readIfDue(0);
        out.readIfDue(1_000 * MS);
        assertEquals(0, pin.getStateCalls);
    }

    // If this fails: an input is left in the wrong mode, or it is written to
    @Test
    public void inputSetsInputModeAndWritesNothing() {
        DigitalChannelDevice in = input(ReadPeriod.everyCycle());
        in.readIfDue(0);
        assertEquals(DigitalChannel.Mode.INPUT, pin.mode);
        assertEquals(0, pin.setStateCalls);
    }

    // If this fails: the scheduler spends a Lynx command on an input, or an input reports a pending change
    @Test
    public void inputHasNothingToWrite() {
        assertEquals(0, input(ReadPeriod.everyCycle()).pendingChange(), 0);
    }

    // If this fails: a bad schedule that writes an input is silently accepted instead of crashing
    @Test(expected = IllegalStateException.class)
    public void writingAnInputThrows() {
        input(ReadPeriod.everyCycle()).write();
    }

    // If this fails: reading() returns null or garbage before the first I/O cycle instead of failing loudly
    @Test(expected = IllegalStateException.class)
    public void readingThrowsBeforeFirstRead() {
        input(ReadPeriod.everyCycle()).reading();
    }

    // If this fails: the pin level is inverted or stale (a HIGH pin reported as LOW, or the old level kept)
    @Test
    public void readingReportsRawPinLevelWithoutInverting() {
        DigitalChannelDevice in = input(ReadPeriod.everyCycle());
        pin.level = true;
        in.readIfDue(0);
        assertTrue(in.reading().isHigh());
        pin.level = false;
        in.readIfDue(1 * MS);
        assertFalse(in.reading().isHigh());
    }

    // If this fails: interval reads happen every cycle (wasted work) or never repeat (stale readings)
    @Test
    public void intervalReadsOnlyWhenDue() {
        DigitalChannelDevice in = input(ReadPeriod.millis(100));
        in.readIfDue(0);
        in.readIfDue(50 * MS);
        assertEquals(1, pin.getStateCalls);
        in.readIfDue(100 * MS);
        assertEquals(2, pin.getStateCalls);
    }

    // If this fails: an input that never reads is accepted and getting its reading throws forever
    @Test(expected = IllegalArgumentException.class)
    public void inputRejectsNeverReading() {
        input(ReadPeriod.never());
    }

    // If this fails: a null period crashes later with a NullPointerException far from the mistake
    @Test(expected = IllegalArgumentException.class)
    public void inputRejectsNullPeriod() {
        input(null);
    }

    // If this fails: an output created without a write policy is accepted and never ranks correctly
    @Test(expected = IllegalArgumentException.class)
    public void outputRejectsNullWritePolicy() {
        DigitalChannelDevice.output(devices::add, pin.channel, "out", false, null);
    }

    // If this fails: commanding an input is silently ignored instead of pointing at the wiring mistake
    @Test(expected = IllegalStateException.class)
    public void setStateOnInputThrows() {
        input(ReadPeriod.everyCycle()).setState(true);
    }

    // If this fails: reading an output returns nothing useful instead of pointing at the mistake
    @Test(expected = IllegalStateException.class)
    public void readingAnOutputThrows() {
        output(false).reading();
    }

    // If this fails: the real scheduler writes an input, skips an output's init level, or rewrites an unchanged output
    @Test
    public void schedulerWritesOutputInitLevelAndChangesButNeverTheInput() {
        FakePin inputPin = new FakePin();
        DigitalChannelDevice out = output(true);
        DigitalChannelDevice in = DigitalChannelDevice.input(devices::add, inputPin.channel, "in", ReadPeriod.everyCycle());
        WriteScheduler scheduler = new WriteScheduler(devices, () -> 0L);

        assertEquals("init cycle writes only the output", 1, scheduler.runAll());
        assertTrue(pin.level);
        assertEquals("nothing changed", 0, scheduler.runBudgeted(10 * MS, 1, false));

        out.setState(false);
        assertEquals("one changed output", 1, scheduler.runBudgeted(10 * MS, 1, false));
        assertFalse(pin.level);
        assertEquals("input pin never written", 0, inputPin.setStateCalls);
        assertEquals(0, in.pendingChange(), 0);
    }
}
