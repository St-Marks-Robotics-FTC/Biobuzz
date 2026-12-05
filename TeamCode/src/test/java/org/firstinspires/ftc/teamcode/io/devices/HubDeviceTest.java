package org.firstinspires.ftc.teamcode.io.devices;

import org.firstinspires.ftc.teamcode.io.core.IoDeviceHooks;
import org.firstinspires.ftc.teamcode.io.core.IoDevice;
import org.firstinspires.ftc.teamcode.io.core.ReadPeriod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.lynx.LynxModule;

import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

public class HubDeviceTest {
    private static final long MS = 1_000_000L;

    /** a hub whose battery voltage the test sets; never constructed through LynxModule's own constructor */
    public static class FakeHub extends LynxModule {
        double volts = 0; // allocate() skips field initializers; tests set it
        int reads = 0;
        VoltageUnit unitAsked = null;

        private FakeHub() { super(null, 0, false, false); } // never run: see FakeHardware.allocate

        @Override
        public double getInputVoltage(VoltageUnit unit) {
            reads++;
            unitAsked = unit;
            return volts;
        }
    }

    private final List<IoDevice> devices = new ArrayList<>();
    private final FakeHub hub = FakeHardware.allocate(FakeHub.class);

    private HubDevice device(ReadPeriod reads) {
        return new HubDevice(devices::add, hub, "hub", reads);
    }

    // If this fails: the voltage is read in the wrong unit, or the reading is not what the hub reported
    @Test
    public void readingIsTheHubsVoltageInVolts() {
        HubDevice d = device(ReadPeriod.everyCycle());
        hub.volts = 13.4;
        d.readIfDue(0);
        assertEquals(13.4, d.inputVoltage().value(), 0);
        assertEquals(VoltageUnit.VOLTS, hub.unitAsked);
    }

    // If this fails: the voltage is stale; a later read does not replace the earlier one
    @Test
    public void newestReadReplacesTheOldVoltage() {
        HubDevice d = device(ReadPeriod.everyCycle());
        d.readIfDue(0);
        hub.volts = 9.5;
        d.readIfDue(1 * MS);
        assertEquals(9.5, d.inputVoltage().value(), 0);
    }

    // If this fails: inputVoltage() returns null or garbage before the first cycle instead of failing loudly
    @Test(expected = IllegalStateException.class)
    public void inputVoltageThrowsBeforeFirstRead() {
        device(ReadPeriod.everyCycle()).inputVoltage();
    }

    // If this fails: construction touches the hub, which must wait for the I/O thread
    @Test
    public void constructionDoesNotReadTheHub() {
        device(ReadPeriod.everyCycle());
        assertEquals(0, hub.reads);
    }

    // If this fails: each voltage read is its own Lynx command (~2 ms), so reading more often than asked wastes cycle time
    @Test
    public void intervalReadsOnlyWhenDue() {
        HubDevice d = device(ReadPeriod.millis(1000));
        d.readIfDue(0);
        d.readIfDue(999 * MS);
        assertEquals(1, hub.reads);
        d.readIfDue(1000 * MS);
        assertEquals(2, hub.reads);
    }

    // If this fails: the reading timestamp is missing or from before the read, so age telemetry is wrong
    @Test
    public void readingIsStampedAtReadTime() {
        HubDevice d = device(ReadPeriod.everyCycle());
        long before = System.nanoTime();
        d.readIfDue(0);
        assertTrue(d.inputVoltage().nanoTime() >= before);
    }

    // If this fails: a hub device that never reads is accepted and inputVoltage() throws forever
    @Test(expected = IllegalArgumentException.class)
    public void constructionRejectsNeverReading() {
        device(ReadPeriod.never());
    }

    // If this fails: the scheduler spends a Lynx command on a read-only device
    @Test
    public void hasNothingToWrite() {
        assertEquals(0, IoDeviceHooks.pendingChange(device(ReadPeriod.everyCycle())), 0);
    }
}
