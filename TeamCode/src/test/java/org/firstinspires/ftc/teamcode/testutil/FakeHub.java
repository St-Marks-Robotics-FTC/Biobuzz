package org.firstinspires.ftc.teamcode.testutil;

import com.qualcomm.hardware.lynx.LynxModule;

import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

/** A hub whose battery voltage the test sets; build with {@link #create()}. */
public class FakeHub extends LynxModule {
    public double volts;

    private FakeHub() { super(null, 0, false, false); } // never run: see Allocator

    public static FakeHub create() {
        FakeHub fake = Allocator.allocate(FakeHub.class);
        fake.volts = 12.4;
        return fake;
    }

    @Override public double getInputVoltage(VoltageUnit unit) { return volts; }
}
