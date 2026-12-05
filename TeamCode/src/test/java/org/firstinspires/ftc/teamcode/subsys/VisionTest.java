package org.firstinspires.ftc.teamcode.subsys;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.testutil.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.testutil.FakeLLResult;
import org.firstinspires.ftc.teamcode.testutil.FakeLimelight;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * The hive math: the Limelight reports a botpose assuming a flat floor, and Vision corrects it for the tilted hive.
 * Frames below are built from (limelight x, y, z) inches; Pedro x = y + 72, Pedro y = 72 - x, z unchanged.
 */
public class VisionTest {
    private static final double EPS = 1e-2;
    private static final double METERS_TO_INCHES = 39.3701;

    private final Statics saved = Statics.snapshot(Vision.class);
    private final FakeLimelight camera = FakeLimelight.create();
    private Vision vision;
    private long nextStamp = 1000;

    @Before
    public void noCameraErrorAndNoBias() {
        Vision.CAMERA_ERROR_FORWARD = 0;
        Vision.CAMERA_ERROR_LEFT = 0;
        Vision.BLUE_BIAS_X = 0;
        Vision.BLUE_BIAS_Y = 0;
        Vision.RED_BIAS_X = 0;
        Vision.RED_BIAS_Y = 0;
        Vision.TURRET_RADIUS = 0;
        Vision.Z_OFFSET = 0;
        Vision.Z_PER_DIST = 0;
        vision = newVision(true);
    }

    @After
    public void restoreTunables() { saved.restore(); }

    private Vision newVision(boolean blue) {
        FakeHardwareMap hw = FakeHardwareMap.create();
        hw.register("limelight", camera);
        return new Vision(hw, blue);
    }

    /** a frame whose botpose is at the given limelight coordinates (inches), facing Pedro heading 0, with a fresh timestamp */
    private FakeLLResult frame(double limelightX, double limelightY, double z) {
        FakeLLResult frame = FakeLLResult.create();
        frame.controlHubTimeStamp = nextStamp++;
        frame.botpose = new Pose3D(new Position(DistanceUnit.INCH, limelightX, limelightY, z, 0),
                new YawPitchRollAngles(AngleUnit.RADIANS, Math.PI / 2, 0, 0, 0));
        return frame;
    }

    private Vision.VisionResult feed(FakeLLResult frame) {
        camera.result = frame;
        vision.update(0);
        return vision.getResult();
    }

    /**
     * Camera 5 in up, 60 in from the pivot on the audience side (limelight x = -60 -> Pedro y = 132): the flat-floor pose
     * and the hive-corrected pose differ, with the hive tilted audience-up by about 4.9 degrees.
     */
    private FakeLLResult goodAudienceFrame() { return frame(-60, 10, 5); }

    // If this fails: the blue/red pipeline indices no longer match the camera's pipelines
    @Test
    public void constructionSelectsThePipelineForTheAlliance() {
        assertEquals(Vision.Pipeline.BLUE.ordinal(), camera.pipeline);
        FakeLimelight redCamera = FakeLimelight.create();
        FakeHardwareMap hw = FakeHardwareMap.create();
        hw.register("limelight", redCamera);
        new Vision(hw, false);
        assertEquals(Vision.Pipeline.RED.ordinal(), redCamera.pipeline);
    }

    // If this fails: the camera is not polled at 100 Hz or is started more than once when the pipeline changes
    @Test
    public void camerasIsPolledAtOneHundredHertzAndStartedOnce() {
        assertEquals(100, camera.pollRateHz);
        vision.startPipeline(Vision.Pipeline.RED);
        assertEquals(1, camera.startCalls);
        assertEquals(Vision.Pipeline.RED.ordinal(), camera.pipeline);
    }

    // If this fails: Limelight coordinates are not converted to Pedro (x = y + 72, y = 72 - x), or meters are not converted to inches
    @Test
    public void convertToPedroSwapsAxesAndConvertsToInches() {
        Pose3D inches = new Pose3D(new Position(DistanceUnit.INCH, 10, 20, 30, 0), new YawPitchRollAngles(AngleUnit.RADIANS, 0, 0, 0, 0));
        Position p = vision.convertToPedro(inches);
        assertEquals(92, p.x, 1e-9);
        assertEquals(62, p.y, 1e-9);
        assertEquals(30, p.z, 1e-9);
        Pose3D meters = new Pose3D(new Position(DistanceUnit.METER, 1, 0, 0, 0), new YawPitchRollAngles(AngleUnit.RADIANS, 0, 0, 0, 0));
        assertEquals(72 - METERS_TO_INCHES, vision.convertToPedro(meters).y, 1e-3);
    }

    // If this fails: frames the camera marks invalid, with too few tags, or missing entirely are accepted as poses
    @Test
    public void unusableFramesProduceNoResult() {
        FakeLLResult invalid = goodAudienceFrame();
        invalid.valid = false;
        assertNull(feed(invalid));

        FakeLLResult oneTag = goodAudienceFrame();
        oneTag.tagCount = Vision.MIN_TAG_COUNT - 1;
        assertNull(feed(oneTag));
        assertEquals(Vision.MIN_TAG_COUNT - 1, vision.getLastTagCount());

        camera.result = null;
        vision.update(0);
        assertNull(vision.getResult());
        assertFalse(vision.isReasonable(null));
    }

    // If this fails: the exactly-minimum tag count is rejected (>= became >)
    @Test
    public void minimumTagCountIsAccepted() {
        FakeLLResult frame = goodAudienceFrame();
        frame.tagCount = Vision.MIN_TAG_COUNT;
        assertNotNull(feed(frame));
    }

    // If this fails: the hive-corrected position, tilt state, tag count or timing metadata of a good frame is wrong
    @Test
    public void goodFrameYieldsTheHiveCorrectedPose() {
        FakeLLResult frame = goodAudienceFrame();
        frame.avgDistMeters = 2;
        frame.captureLatency = 20;
        frame.targetingLatency = 5;
        frame.controlHubTimeStamp = 5000;
        Vision.VisionResult r = feed(frame);
        assertNotNull(r);
        // Pedro x = 10 + 72; the camera reads a floor distance of 60 in from the pivot but the hive math gives 56.44 in
        assertEquals(82, r.pose().x(), EPS);
        assertEquals(72 + 56.44, r.pose().y(), EPS);
        assertEquals(Vision.HiveState.AUDIENCE_UP, vision.getLastHiveState());
        assertEquals(2, r.tagCount());
        assertEquals(2 * METERS_TO_INCHES, r.avgTagDistance(), 1e-6);
        assertEquals(5000 - 20 - 5, r.acquisitionTime());
        assertEquals(5000 - 20 - 5, vision.getLastCaptureTimeMs());
        assertSame(r, vision.getResult());
    }

    // If this fails: the other tilt direction (scoring side up) is not recognised, or its position mirrors the wrong way
    @Test
    public void scoringSideFrameIsCorrectedTheOtherWay() {
        Vision.VisionResult r = feed(frame(60, 10, 5));
        assertNotNull(r);
        assertEquals(Vision.HiveState.SCORING_UP, vision.getLastHiveState());
        assertEquals(72 - 56.44, r.pose().y(), EPS);
    }

    // If this fails: a hive tilted past the physically possible maximum (35 degrees) is accepted
    @Test
    public void tiltBeyondTheMaximumIsRejectedAndLeavesTheHiveStateUnknown() {
        assertNull(feed(frame(-60, 10, 35))); // works out to about 38 degrees
        assertEquals(Vision.HiveState.UNKNOWN, vision.getLastHiveState());
    }

    // If this fails: a camera closer to the pivot than the pivot height (geometrically impossible) is accepted
    @Test
    public void impossibleGeometryIsRejectedBeforeTheBotposeIsUpdated() {
        assertNull(feed(frame(-10, 10, 40)));
        assertEquals(0, vision.getLastBotPose().x(), 0);
        assertEquals(0, vision.getLastBotPose().y(), 0);
    }

    // If this fails: a frame where the hive math amplifies z error past MAX_Z_SENSITIVITY is still used for fusion
    @Test
    public void highZSensitivityIsRejected() {
        assertNull(feed(frame(-10, 10, 0)));
    }

    // If this fails: a pose too close to the hive (where small errors teleport the robot) is fused, or the pose is not still reported for telemetry
    @Test
    public void tooCloseToTheHiveIsRejectedButStillReportedAsTheLastBotPose() {
        // camera 13.95 in up, 40 in from the pivot: corrected pose is (72, 72 + 23.84), 23.84 in from hive center
        assertNull(feed(frame(-40, 0, 13.95)));
        assertEquals(72, vision.getLastBotPose().x(), EPS);
        assertEquals(72 + 23.84, vision.getLastBotPose().y(), EPS);
    }

    // If this fails: the same Limelight frame is judged twice, so one frame can feed the fusion repeatedly
    @Test
    public void sameFrameIsNotReprocessed() {
        FakeLLResult frame = goodAudienceFrame();
        Vision.VisionResult first = feed(frame);
        assertNotNull(first);
        frame.botpose = new Pose3D(new Position(DistanceUnit.INCH, -60, 20, 5, 0), frame.botpose.getOrientation());
        vision.update(0);
        assertSame("same timestamp: keep the last verdict", first, vision.getResult());
    }

    // If this fails: a frame that fails the quality checks keeps returning the previous frame's result
    @Test
    public void invalidFrameClearsThePreviousResult() {
        assertNotNull(feed(goodAudienceFrame()));
        FakeLLResult bad = goodAudienceFrame();
        bad.valid = false;
        assertNull(feed(bad));
    }

    // If this fails: a single outlier frame far from recent frames is fused (robot teleports), or normal motion is rejected as a jump
    @Test
    public void jumpFilterRejectsFramesFarFromTheRecentMedian() {
        for (int i = 0; i < 3; i++) assertNotNull("warm-up frame " + i, feed(frame(-60, 10, 5)));
        assertNotNull("within JUMP_MAX", feed(frame(-60, 10 + Vision.JUMP_MAX - 1, 5)));
        assertNull("far from the median", feed(frame(-60, 30, 5)));
    }

    // If this fails: the jump filter judges before it has JUMP_MIN_FRAMES frames and rejects the first real moves
    @Test
    public void jumpFilterNeedsAWarmUp() {
        assertNotNull(feed(frame(-60, 10, 5)));
        assertNotNull(feed(frame(-60, 40, 5)));
    }

    // If this fails: camera offset and per-alliance bias are not subtracted (and rotated by heading) from the pose
    @Test
    public void cameraErrorAndAllianceBiasAreSubtracted() {
        Vision.CAMERA_ERROR_FORWARD = 2;
        Vision.CAMERA_ERROR_LEFT = 3;
        Vision.BLUE_BIAS_X = 0.5;
        Vision.BLUE_BIAS_Y = 0.25;
        Vision.RED_BIAS_X = 7;
        Vision.RED_BIAS_Y = 9;
        Vision.VisionResult r = feed(goodAudienceFrame()); // heading 0: forward is +x, left is +y
        assertEquals(82 - (2 + 0.5), r.pose().x(), EPS);
        assertEquals(72 + 56.44 - (3 + 0.25), r.pose().y(), EPS);

        Vision red = newVision(false);
        camera.result = frame(-60, 10, 5);
        red.update(0);
        assertEquals(82 - (2 + 7), red.getResult().pose().x(), EPS);
        assertEquals(72 + 56.44 - (3 + 9), red.getResult().pose().y(), EPS);
    }

    // If this fails: the turret's offset from the robot center is not removed, so aiming the turret shifts the pose
    @Test
    public void turretTranslationIsSubtractedAlongTheTurretAngle() {
        Vision.TURRET_RADIUS = 10;
        camera.result = goodAudienceFrame();
        vision.update(0); // turret straight along +x
        assertEquals(82 - 10, vision.getResult().pose().x(), EPS);
        assertEquals(72 + 56.44, vision.getResult().pose().y(), EPS);
    }

    // If this fails: a small camera std dev is reported as more trustworthy than the distance-bin floor allows
    @Test
    public void stdDevHasADistanceBinFloor() {
        Vision.VisionResult r = feed(goodAudienceFrame()); // 57 in from the hive: middle bin
        assertEquals(4.1, r.stdDev()[0], 1e-9);
        assertEquals(7.6, r.stdDev()[1], 1e-9);
    }

    // If this fails: a large camera std dev is clipped to the floor, or x and y come from the wrong limelight axes
    @Test
    public void largeCameraStdDevPassesThrough() {
        FakeLLResult frame = goodAudienceFrame();
        frame.stddevMt1 = new double[]{1.0, 2.0, 0, 0, 0, 0}; // limelight x = Pedro y, limelight y = Pedro x
        Vision.VisionResult r = feed(frame);
        assertEquals(2.0 * METERS_TO_INCHES, r.stdDev()[0], 1e-6);
        // y comes from limelight x: 60/56.44 * 1.0 m in inches
        assertEquals((60.0 / 56.44) * METERS_TO_INCHES, r.stdDev()[1], 0.2);
    }

    // If this fails: getStaleness counts from when the frame was read instead of when the image was taken
    @Test
    public void stalenessCountsFromTheCaptureTime() {
        FakeLLResult frame = goodAudienceFrame();
        frame.controlHubTimeStamp = System.currentTimeMillis() - 500;
        feed(frame);
        assertEquals(500, vision.getStaleness(), 100);
        assertTrue(vision.getLastRawFrameStamp() == frame.controlHubTimeStamp);
        assertNotNull(vision.getLastRawPosition());
    }

    // If this fails: the pass-through accessors for the raw frame return something other than the camera's newest frame
    @Test
    public void latestResultIsTheCamerasNewestFrame() {
        FakeLLResult frame = goodAudienceFrame();
        camera.result = frame;
        assertSame(frame, vision.getLatestResult());
        Pose lastBot = vision.getLastBotPose();
        assertNotNull(lastBot);
    }
}
