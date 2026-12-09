/**
 * RESOURCES
 * red tag IDs are 30-37
 * blue tag IDs are 38-45
 * https://docs.photonvision.org/en/latest/docs/apriltag-pipelines/coordinate-systems.html
 * https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming
 *
 */

package org.firstinspires.ftc.teamcode.subsys;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Tunables;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsys.visionTools.HeadingHistory;
import org.firstinspires.ftc.teamcode.subsys.visionTools.VisionFix;

import java.util.concurrent.TimeUnit;

public class Vision {
    private static final double METERS_TO_INCHES = 39.37;

    public static Limelight3A limelight;

    public enum Pipeline { // expression of our limelight pipelines; order and elements must match exactly with pipeline indices on camera
        BLUE, // pipeline index: 0
        RED   // pipeline index: 1
    }

    public enum HiveState {
        UNKNOWN,
        AUDIENCE_UP,
        SCORING_UP
    }

    /**
     * One accepted Limelight frame. Fusion consumes this instead of the raw LLResult so that
     * timestamps and uncertainties are already in Pedro units (inches / milliseconds).
     */
    public static class VisionResult {
        private final Pose pose;

        private final long acquisitionTimeMs;
        private final int tagCount;
        private final double avgTagDistance;
        private final double stdDevX;
        private final double stdDevY;
        private final double heading;

        public VisionResult(Pose pose, long acquisitionTimeMs, int tagCount, double avgTagDistance,
                            double stdDevX, double stdDevY, double heading) {
            this.pose = pose;
            this.acquisitionTimeMs = acquisitionTimeMs;
            this.tagCount = tagCount;
            this.avgTagDistance = avgTagDistance;
            this.stdDevX = stdDevX;
            this.stdDevY = stdDevY;
            this.heading = heading;
        }

        public Pose pose() { return pose; }
        public long acquisitionTime() { return acquisitionTimeMs; }
        public int tagCount() { return tagCount; }
        public double avgTagDistance() { return avgTagDistance; }
        public double stdDevX() { return stdDevX; }
        public double stdDevY() { return stdDevY; }
        public double[] stdDev() { return new double[]{stdDevX, stdDevY}; }
        public double heading() { return heading; }
    }

    private boolean started = false;
    private final boolean isBlueTeam;
    private Pose lastBotPose = new Pose(0, 0);
    private boolean hasBotPose = false; // lastBotPose is a real reading (enables the jump check)
    private HiveState lastHiveState = HiveState.UNKNOWN;
    private VisionResult lastResult;
    private int jumpRejects = 0;
    private double lastZCheck = Double.NaN; // un-tilted camera z of the last frame that reached the fixer
    private final HeadingHistory headingHistory = new HeadingHistory(1000);
    private LLResult lastProcessedResult; // the exact Limelight frame the last update() call looked at
    private String lastRejectReason = "none"; // why the last update() call returned null ("accepted" if it didn't)
    private double lastHiveTiltDeg = Double.NaN; // solved HIVE tilt of the last frame that got that far
    private double lastAcquisitionDelayMs = Double.NaN; // wall-clock ms from the last new frame's computed capture time to update() seeing it

    private final Timer staleTimer; // how stale lastBotPose is

    private double lastFrameTimestamp = Double.NaN;
    private long lastFrameHubTime = Long.MIN_VALUE;

    public Vision(HardwareMap hw, boolean isBlueTeam) {
        limelight = hw.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        this.isBlueTeam = isBlueTeam;
        if (isBlueTeam) startPipeline(Pipeline.BLUE);
        else startPipeline(Pipeline.RED);
        staleTimer = new Timer();
    }

    public void startPipeline(Pipeline pipeline) {
        if (!started) {
            limelight.start();
            started = true;
        }

        limelight.pipelineSwitch(pipeline.ordinal()); // convert from Pipeline enum to ordinal/index
    }

    public LLStatus getStatus() { return limelight.getStatus(); }

    public Pipeline getPipeline() { // convert from limelight pipeline ordinal/index to Pipeline enum
        int index = getStatus().getPipelineIndex();
        Pipeline[] pipelines = Pipeline.values();
        return index >= 0 && index < pipelines.length ? pipelines[index] : Pipeline.BLUE;
    }

    // return staleness of the last accepted botpose in milliseconds
    public double getStaleness() { return staleTimer.get(TimeUnit.MILLISECONDS); }


    /**
     * Processes the newest Limelight frame.
     * @param heading  robot heading in radians (recorded for capture-time heading lookup)
     * @param velocity robot velocity from the follower; must be non-null with finite vx, vy, omega. Frames are rejected
     *                 while speed exceeds {@link Tunables#visionMaxFrameSpeed} or |omega| exceeds
     *                 {@link Tunables#visionMaxFrameOmega}, because vision lags odometry and blurs while turning
     * @return the accepted fix, or null (see {@link #getLastRejectReason()})
     */
    public VisionResult update(double heading, Velocity velocity) {
        if (velocity == null) throw new IllegalArgumentException("velocity must not be null");
        double speed = Math.hypot(velocity.vx, velocity.vy);
        double omega = Math.abs(velocity.omega);
        if (!Double.isFinite(speed) || !Double.isFinite(omega)) {
            throw new IllegalArgumentException("velocity must be finite: vx=" + velocity.vx + " vy=" + velocity.vy + " omega=" + velocity.omega);
        }
        long nowMs = System.nanoTime() / 1000000; // monotonic: HeadingHistory only accepts non-decreasing time
        headingHistory.record(nowMs, heading);

        LLResult result = limelight.getLatestResult();
        lastProcessedResult = result;
        lastZCheck = Double.NaN; // only valid for frames that went through the fixer
        lastHiveTiltDeg = Double.NaN;
        lastAcquisitionDelayMs = Double.NaN;

        if (!isReasonable(result)) return reject("no valid result");

        // Only process each picture once. Mark it seen even if it is later rejected, otherwise
        // a bad frame would be counted as a new rejection every loop.
        if (!isNewFrame(result)) return reject("duplicate frame");
        long latencyMs = Math.round(result.getCaptureLatency() + result.getTargetingLatency());
        long acquisitionTimeMs = result.getControlHubTimeStamp() - latencyMs;
        lastAcquisitionDelayMs = System.currentTimeMillis() - acquisitionTimeMs;

        if (result.getBotposeTagCount() < Tunables.minTagThreshold) return reject("too few tags");
        if (result.getBotposeTagCount() > Tunables.maxTagThreshold) return reject("too many tags");
        if (speed > Tunables.visionMaxFrameSpeed) return reject("moving too fast");
        if (omega > Tunables.visionMaxFrameOmega) return reject("turning too fast");

        Pose3D botpose3D = result.getBotpose();
        if (botpose3D == null) return reject("no botpose");

        Position botpose = botpose3D.getPosition().toUnit(DistanceUnit.INCH);
        boolean isRed = getPipeline() == Pipeline.RED;
        double avgDist = result.getBotposeAvgDist() * METERS_TO_INCHES; // m -> in
        double rawYaw = botpose3D.getOrientation().getYaw(AngleUnit.RADIANS);
        double rawPitch = botpose3D.getOrientation().getPitch(AngleUnit.RADIANS);
        double rawRoll = botpose3D.getOrientation().getRoll(AngleUnit.RADIANS);

        // the robot heading when the picture was taken; Tunables.visionHeadingLagMs old
        double headingAtCapture = headingHistory.at(nowMs - Math.round(Tunables.visionHeadingLagMs));

        VisionFix.Config config = new VisionFix.Config(
                Tunables.visionHivePivotY, Tunables.visionHivePivotHeight,
                Math.toRadians(Tunables.visionTiltOffsetDeg), Math.toRadians(Tunables.visionHeadingOffsetDeg),
                Tunables.visionHeadingLock, Math.toRadians(Tunables.visionHeadingLockMaxDeg),
                Tunables.visionCameraErrorForward, Tunables.visionCameraErrorLeft,
                isRed ? Tunables.visionRedBiasX : Tunables.visionBlueBiasX,
                isRed ? Tunables.visionRedBiasY : Tunables.visionBlueBiasY);
        VisionFix.Result fix = VisionFix.fix(config,
                botpose.y + 72, 72 - botpose.x, botpose.z, // convert to pedro units
                rawYaw, rawPitch, rawRoll, avgDist, headingAtCapture);

        lastHiveTiltDeg = Math.toDegrees(fix.tilt);
        lastZCheck = fix.zCheck;

        if (!Double.isFinite(fix.x) || !Double.isFinite(fix.y) || !Double.isFinite(fix.heading)) {
            return reject("non-finite pose");
        }
        if (Math.abs(lastHiveTiltDeg) > Tunables.visionMaxHiveTiltDeg) {
            return reject("hive tilt out of range"); // hive is at an impossible tilt
        }
        HiveState hiveState = fix.tilt > 0 ? HiveState.SCORING_UP : HiveState.AUDIENCE_UP;

        // reject jumps farther than the robot could drive at top speed since the last accepted pose.
        // If vision keeps disagreeing, the robot was probably hit, so eventually we'll fix.
        if (hasBotPose) {
            double seconds = staleTimer.get(TimeUnit.MILLISECONDS) / 1000.0;
            double maxTravel = Tunables.visionMaxSpeed * seconds + Tunables.visionJumpMargin;
            if (Math.hypot(fix.x - lastBotPose.x(), fix.y - lastBotPose.y()) > maxTravel) {
                if (++jumpRejects < Tunables.visionJumpRejectsBeforeReset) return reject("jump gate");
            }
        }
        jumpRejects = 0;
        lastRejectReason = "accepted";

        lastHiveState = hiveState;
        lastBotPose = new Pose(fix.x, fix.y);
        hasBotPose = true;
        staleTimer.reset();


        double[] stdDev = result.getStddevMt1();
        double stdX = stdDev != null && stdDev.length > 0 ? Math.abs(stdDev[0]) * METERS_TO_INCHES : 0;
        double stdY = stdDev != null && stdDev.length > 1 ? Math.abs(stdDev[1]) * METERS_TO_INCHES : 0;

        lastResult = new VisionResult(new Pose(fix.x, fix.y), acquisitionTimeMs,
                result.getBotposeTagCount(), avgDist, stdX, stdY, fix.heading);
        return lastResult;
    }

    public boolean isReasonable(LLResult result) { // check if result is reasonable
        return result != null && result.isValid() && result.getBotpose() != null;
    }

    private boolean isNewFrame(LLResult result) {
        double timestamp = result.getTimestamp();
        long hubTime = result.getControlHubTimeStamp();
        boolean isNew = (timestamp != 0 && timestamp != lastFrameTimestamp) || hubTime != lastFrameHubTime;
        lastFrameTimestamp = timestamp;
        lastFrameHubTime = hubTime;
        return isNew;
    }

    public LLResult getLatestResult() {
        return limelight.getLatestResult();
    }

    public Pose getLastBotPose () {
        return lastBotPose;
    }

    public HiveState getLastHiveState() {
        return lastHiveState;
    }

    /** Camera z after un-tilting (in); should be a constant, so its scatter flags bad frames. NaN if not computed. */
    public double getLastZCheck() {
        return lastZCheck;
    }

    /** The exact Limelight frame the last update() looked at (may be null, may be a duplicate or rejected frame). */
    public LLResult getLastProcessedResult() {
        return lastProcessedResult;
    }

    /** "accepted", or the reason the last update() returned null. */
    public String getLastRejectReason() {
        return lastRejectReason;
    }

    /** Solved HIVE tilt (deg) of the last processed frame; NaN if it was rejected before the tilt was solved. */
    public double getLastHiveTiltDeg() {
        return lastHiveTiltDeg;
    }

    /**
     * Wall-clock ms between where Fusion believes the last new frame was captured (Limelight-reported latency only)
     * and update() seeing it; NaN if no new frame was processed. The true capture-to-update delay minus this value
     * is what Tunables.fusionExtraLatencyMs should be.
     */
    public double getLastAcquisitionDelayMs() {
        return lastAcquisitionDelayMs;
    }

    private VisionResult reject(String reason) {
        lastRejectReason = reason;
        return null;
    }

    // last accepted frame (may be a few milliseconds old); null until the first accepted frame
    public VisionResult getResult() {
        return lastResult;
    }
}
