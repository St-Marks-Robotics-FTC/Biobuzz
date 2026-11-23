package org.firstinspires.ftc.teamcode.tuner;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Tunables;
import org.firstinspires.ftc.teamcode.hwScheduler.HWScheduler;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsys.Drive;
import org.firstinspires.ftc.teamcode.subsys.Flower;
import org.firstinspires.ftc.teamcode.subsys.Vision;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Drive-only OpMode for collecting vision data by hand. Nothing but the drivetrain moves: no flywheel,
 * intake or transfer is created, and the flower is put up once at init and never touched again.
 *
 * <pre>
 * sticks           drive (left stick = translate, right stick = turn), left trigger = slow mode
 * A                start / stop recording to a CSV in FIRST/vision_data
 * start            toggle robot-centric / field-centric
 * back             re-zero odometry to the field spot (Tunables.visionTunerSpotX/Y, facing 90 deg)
 * right/left bumper  BLUE / RED limelight pipeline (also flips field-centric)
 * </pre>
 *
 * One CSV row per new Limelight frame, whether or not Vision accepted it. Poses are in Pedro inches / radians.
 *  - odo*      Pedro odometry
 *  - vision*   the raw Limelight botpose converted to Pedro frame, nothing corrected
 *  - fixed*    what Vision.update() returned (HIVE-fixed y, fused downstream by Fusion); blank if rejected
 *  - full*     fixed plus the camera-offset/bias correction (Vision's last accepted pose); blank if rejected
 * Heading is not corrected by Vision, so fixedHeading equals visionHeading by design.
 */
@TeleOp(name = "VisionTuner", group = "Tuner")
public class VisionTuner extends OpMode {
    private static final int FLUSH_EVERY_ROWS = 25;
    private static final String CSV_HEADER = String.join(",",
            "timeMs", "alliance", "frameTime",
            "odoX", "odoY", "odoHeading", "odoVx", "odoVy", "odoOmega",
            "visionX", "visionY", "visionZ", "visionHeading", "visionPitch", "visionRoll",
            "fixedX", "fixedY", "fixedHeading",
            "fullX", "fullY",
            "tagCount", "avgDist", "stdX", "stdY",
            "hiveTiltDeg", "pitchErrDeg", "hiveState", "status");

    private HWScheduler scheduler;
    private Drive drive;
    private Vision vision;
    private Follower follower;
    private TelemetryManager telemetryM;
    private Timer loopTimer;
    private Timer clock; // ms since init, written to the CSV

    private boolean isBlue = true;
    private boolean isRobotCentric = true;

    private BufferedWriter writer;
    private String filePath = "";
    private String ioError = "";
    private int rowsLogged = 0;
    private int framesSeen = 0;
    private int framesAccepted = 0;
    private double lastLoggedFrameTime = Double.NaN;

    private static Pose spotPose() {
        return new Pose(Tunables.visionTunerSpotX, Tunables.visionTunerSpotY, Math.toRadians(90));
    }

    @Override
    public void init() {
        loopTimer = new Timer();
        clock = new Timer();
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        scheduler = new HWScheduler(hardwareMap);
        // Pedro's Mecanum constructor sets the motors to FLOAT, so build it first and let Drive set BRAKE last.
        follower = Constants.create(hardwareMap);
        drive = new Drive(scheduler);
        new Flower(scheduler); // the constructor commands "up" and forces the write; we never call it again
        vision = new Vision(hardwareMap, isBlue);

        follower.setPose(spotPose());

        telemetryM.addLine("A: record, start: robot/field centric, back: re-zero, bumpers: BLUE/RED");
        telemetryM.update(telemetry);
    }

    @Override
    public void loop() {
        loopTimer.reset();

        follower.update();

            vision.update(follower.pose().heading());

            Pose odo = follower.pose();
            //Position raw = vision.getLastRawPosition();
            Vision.VisionResult fixed = vision.getResult();

            /*
            if (isCapturing && raw != null && vision.getLastRawFrameStamp() != lastLoggedFrame) {
                lastLoggedFrame = vision.getLastRawFrameStamp();
        handleDrive();

                RobotLog.d("VisionTuner: " + odo.x() + ", " + odo.y() + ", "
                        + raw.x + ", " + raw.y + ", " + raw.z + ", "
                        + (raw.x - odo.x()) + ", " + (raw.y - odo.y()) + ", " + (raw.z - 0));
                rowsLogged++;
            }
            */

            telemetryM.addLine("right bumper: BLUE, left bumper: RED");
            telemetryM.addLine("start: toggle capture");
            telemetryM.addData("side", mode);
            telemetryM.addData("capturing", isCapturing);
            telemetryM.addData("rows logged", rowsLogged);
            telemetryM.addData("odo pos", odo.toString());
            //if (raw != null) telemetryM.addData("raw pos", raw.toString());
            telemetryM.addData("fixed pos", fixed == null ? "rejected / no frame" : fixed.pose().toString());
            telemetryM.addData("last hive state", vision.getLastHiveState());

        scheduler.update(loopTimer.nanoseconds());

        updateTelemetry(odo, fixed);
    }

    @Override
    public void stop() {
        stopRecording();
    }

    private void setAlliance(boolean blue) {
        isBlue = blue;
        vision.startPipeline(blue ? Vision.Pipeline.BLUE : Vision.Pipeline.RED);
    }

    private void handleDrive() {
        double slowModeMultiplier = Range.scale(gamepad1.left_trigger, 0, 1, 1, 0.5);
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x * Tunables.turnRateMultiplier;

        if (isRobotCentric) {
            drive.drive(forward, strafe, turn, slowModeMultiplier);
        } else {
            double flip = isBlue ? -1 : 1; // same convention as BozoTeleOp
            drive.driveFieldCentric(forward * flip, strafe * flip, turn, follower.pose().heading(), slowModeMultiplier);
        }
    }

    // ---------------------------------------------------------------- recording

    private void startRecording() {
        try {
            File dir = new File(AppUtil.FIRST_FOLDER, "vision_data");
            if (!dir.exists() && !dir.mkdirs()) throw new IOException("mkdirs failed: " + dir);
            File file = new File(dir, "vision_tuner_"
                    + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv");
            writer = new BufferedWriter(new FileWriter(file));
            writer.write(CSV_HEADER);
            writer.newLine();
            writer.flush();
            filePath = file.getAbsolutePath();
            ioError = "";
        } catch (IOException e) {
            writer = null;
            ioError = "open failed: " + e.getMessage();
            return;
        }
        rowsLogged = 0;
        framesSeen = 0;
        framesAccepted = 0;
        lastLoggedFrameTime = Double.NaN;
    }

    private void stopRecording() {
        if (writer == null) return;
        try {
            writer.close();
        } catch (IOException e) {
            ioError = "close failed: " + e.getMessage();
        }
        writer = null;
    }

    private static double frameTime(LLResult result) {
        double timestamp = result.getTimestamp();
        return timestamp != 0 ? timestamp : result.getControlHubTimeStamp();
    }

    /** Writes one row for the frame Vision.update() just processed, if it is a new, usable Limelight frame. */
    private void recordFrame(Pose odo, Vision.VisionResult fixed) {
        if (writer == null) return;
        LLResult result = vision.getLastProcessedResult();
        if (!vision.isReasonable(result)) return;
        double time = frameTime(result);
        if (time == lastLoggedFrameTime) return;
        lastLoggedFrameTime = time;
        framesSeen++;
        if (fixed != null) framesAccepted++;

        Pose3D botpose = result.getBotpose();
        Position pos = botpose.getPosition().toUnit(DistanceUnit.INCH);
        double yaw = botpose.getOrientation().getYaw(AngleUnit.RADIANS);
        double pitch = botpose.getOrientation().getPitch(AngleUnit.RADIANS);
        double roll = botpose.getOrientation().getRoll(AngleUnit.RADIANS);
        double[] std = result.getStddevMt1();
        double stdX = std != null && std.length > 0 ? Math.abs(std[0]) * 39.37 : Double.NaN;
        double stdY = std != null && std.length > 1 ? Math.abs(std[1]) * 39.37 : Double.NaN;
        Pose full = fixed != null ? vision.getLastBotPose() : null;

        StringBuilder row = new StringBuilder(256);
        row.append(Math.round(clock.milliseconds())).append(',')
                .append(isBlue ? "BLUE" : "RED").append(',')
                .append(num(time, 3)).append(',')
                .append(num(odo.x(), 4)).append(',').append(num(odo.y(), 4)).append(',')
                .append(num(AngleUnit.normalizeRadians(odo.heading()), 5)).append(',')
                .append(num(follower.velocity().vx, 3)).append(',').append(num(follower.velocity().vy, 3)).append(',')
                .append(num(follower.velocity().omega, 4)).append(',')
                .append(num(pos.y + 72, 4)).append(',').append(num(72 - pos.x, 4)).append(',')
                .append(num(pos.z, 4)).append(',')
                .append(num(AngleUnit.normalizeRadians(yaw - Math.PI / 2), 5)).append(',')
                .append(num(pitch, 5)).append(',').append(num(roll, 5)).append(',')
                .append(fixed != null ? num(fixed.pose().x(), 4) : "").append(',')
                .append(fixed != null ? num(fixed.pose().y(), 4) : "").append(',')
                .append(fixed != null ? num(fixed.heading(), 5) : "").append(',')
                .append(full != null ? num(full.x(), 4) : "").append(',')
                .append(full != null ? num(full.y(), 4) : "").append(',')
                .append(result.getBotposeTagCount()).append(',')
                .append(num(result.getBotposeAvgDist() * 39.37, 3)).append(',')
                .append(num(stdX, 4)).append(',').append(num(stdY, 4)).append(',')
                .append(num(vision.getLastHiveTiltDeg(), 3)).append(',')
                .append(num(vision.getLastPitchErrorDeg(), 3)).append(',')
                .append(fixed != null ? vision.getLastHiveState().name() : "").append(',')
                .append(vision.getLastRejectReason());

        try {
            writer.write(row.toString());
            writer.newLine();
            rowsLogged++;
            if (rowsLogged % FLUSH_EVERY_ROWS == 0) writer.flush();
        } catch (IOException e) {
            ioError = "write failed: " + e.getMessage();
            stopRecording();
        }
    }

    /** Fixed-decimal number with '.' separator; blank for NaN/infinite so CSV readers see a missing value. */
    private static String num(double value, int decimals) {
        if (Double.isNaN(value) || Double.isInfinite(value)) return "";
        return String.format(Locale.US, "%." + decimals + "f", value);
    }

    // ---------------------------------------------------------------- telemetry

    private void updateTelemetry(Pose odo, Vision.VisionResult fixed) {
        telemetryM.addLine("A: record | start: robot/field centric | back: re-zero | bumpers: BLUE/RED");
        telemetryM.addData("alliance", isBlue ? "BLUE" : "RED");
        telemetryM.addData("drive mode", isRobotCentric ? "robot-centric" : "field-centric");
        telemetryM.addData("recording", writer != null);
        telemetryM.addData("rows logged", rowsLogged);
        telemetryM.addData("frames seen / accepted", framesSeen + " / " + framesAccepted);
        if (!filePath.isEmpty()) telemetryM.addData("file", filePath);
        if (!ioError.isEmpty()) telemetryM.addData("CSV ERROR", ioError);
        telemetryM.addData("odo x", odo.x());
        telemetryM.addData("odo y", odo.y());
        telemetryM.addData("odo heading (deg)", Math.toDegrees(odo.heading()));
        telemetryM.addData("last frame", vision.getLastRejectReason());
        telemetryM.addData("hive tilt (deg)", vision.getLastHiveTiltDeg());
        telemetryM.addData("pitch error (deg)", vision.getLastPitchErrorDeg());
        telemetryM.addData("fixed pos", fixed == null ? "-" : fixed.pose().toString());
        telemetryM.addData("last hive state", vision.getLastHiveState());
        telemetryM.update(telemetry);
    }
}
