package org.firstinspires.ftc.teamcode.testutil;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

/** A Limelight that serves the test's newest frame and records how it was configured; build with {@link #create()}. */
public class FakeLimelight extends Limelight3A {
    public LLResult result = null;
    public int startCalls = 0;
    public int pollRateHz = 0;
    public int pipeline = -1;

    private FakeLimelight() { super(null, null, null); } // never run: see Allocator

    public static FakeLimelight create() {
        FakeLimelight fake = Allocator.allocate(FakeLimelight.class);
        fake.pipeline = -1;
        return fake;
    }

    @Override public synchronized void start() { startCalls++; }

    @Override public void setPollRateHz(int rateHz) { pollRateHz = rateHz; }

    @Override public boolean pipelineSwitch(int index) { pipeline = index; return true; }

    @Override public LLResult getLatestResult() { return result; }
}
