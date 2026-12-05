package org.firstinspires.ftc.teamcode.testutil;

import com.qualcomm.hardware.limelightvision.LLResult;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

/** A Limelight frame the test fills in; build with {@link #create()}. Defaults are a valid frame with two tags. */
public class FakeLLResult extends LLResult {
    public boolean valid = true;
    public int tagCount = 2;
    public long controlHubTimeStamp = 1000;
    public Pose3D botpose;
    public double avgDistMeters = 1;
    public double[] stddevMt1 = {0.01, 0.01, 0.01, 0, 0, 0};
    public double captureLatency = 0;
    public double targetingLatency = 0;

    private FakeLLResult() throws org.json.JSONException { super(null); } // never run: see Allocator

    public static FakeLLResult create() {
        FakeLLResult fake = Allocator.allocate(FakeLLResult.class);
        fake.valid = true;
        fake.tagCount = 2;
        fake.controlHubTimeStamp = 1000;
        fake.avgDistMeters = 1;
        fake.stddevMt1 = new double[]{0.01, 0.01, 0.01, 0, 0, 0};
        return fake;
    }

    @Override public boolean isValid() { return valid; }
    @Override public int getBotposeTagCount() { return tagCount; }
    @Override public long getControlHubTimeStamp() { return controlHubTimeStamp; }
    @Override public Pose3D getBotpose() { return botpose; }
    @Override public double getBotposeAvgDist() { return avgDistMeters; }
    @Override public double[] getStddevMt1() { return stddevMt1; }
    @Override public double getCaptureLatency() { return captureLatency; }
    @Override public double getTargetingLatency() { return targetingLatency; }
}
