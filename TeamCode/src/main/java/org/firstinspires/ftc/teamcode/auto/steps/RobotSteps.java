package org.firstinspires.ftc.teamcode.auto.steps;

import static org.firstinspires.ftc.teamcode.auto.core.Steps.instant;
import static org.firstinspires.ftc.teamcode.auto.core.Steps.sequence;
import static org.firstinspires.ftc.teamcode.auto.core.Steps.timeout;
import static org.firstinspires.ftc.teamcode.auto.core.Steps.waitMillis;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.BozoAuto;
import org.firstinspires.ftc.teamcode.auto.core.Step;
import org.firstinspires.ftc.teamcode.auto.paths.AutoPaths.FlowerSite;

/** This robot's autonomous vocabulary: drive, shoot, collect a flower, refuel, park. Every hardware action lives here once. **/
public final class RobotSteps {
    private final AutoContext ctx;
    private final Robot robot;

    public RobotSteps(AutoContext ctx) {
        this.ctx = ctx;
        this.robot = ctx.robot;
    }

    // ======================================================================== primitives

    /** Follows {@code path}; done when the follower is no longer busy. **/
    public Step drive(String label, Path path) {
        return new DriveStep(label, ctx, path);
    }

    /** {@link #drive} that gives up after {@link BozoAuto#MAX_TRAVEL_TO_REFUEL_TIME} (stuck on a ball). **/
    public Step creep(String label, Path path) {
        return timeout(ctx.clockMillis, () -> BozoAuto.MAX_TRAVEL_TO_REFUEL_TIME, drive(label, path));
    }

    /** Both flywheels start following the auto RPM for the robot's pose. **/
    public Step spinUpFlywheels() {
        return instant("spin up flywheels", ctx::spinUpFlywheels);
    }

    /** Waits for both flywheels' speed, launches both launchers, done when both launches end. **/
    public Step shoot() {
        return new ShootStep(ctx);
    }

    /** Lowers the flower arm. **/
    public Step flowerDown() {
        return instant("flower down", robot.flower::goDown);
    }

    /** true if the Limelight sees more than {@link BozoAuto#TAG_THRESHOLD} tags, i.e. the hive is NOT tipped. **/
    public boolean hiveTagsVisible() {
        return ctx.vision.getLatestResult().getBotposeTagCount() > BozoAuto.TAG_THRESHOLD;
    }

    // ======================================================================== macros

    /** Drives {@code path}, then {@link #shoot}s. **/
    public Step travelShoot(String label, Path path) {
        return sequence(label, drive("travel", path), shoot());
    }

    /** Arm down + intake, approach, creep in, shake and wait, back out, arm up. {@code approach} ends at the site's intermediate pose. **/
    public Step collectFlower(FlowerSite site, Path approach) {
        return sequence("collect " + site.name,
                instant("intake on", ctx::intakeForward),
                drive("to intermediate", approach),
                instant("flower down", robot.flower::goDown),
                waitMillis(ctx.clockMillis, () -> BozoAuto.FLOWER_DOWN_WAIT_MILLIS),
                creep("creep in", site.creepIn),
                instant("shake", robot.flower::startShake),
                waitMillis(ctx.clockMillis, () -> BozoAuto.FLOWER_REFUEL_DURATION_MILLIS),
                drive("back out", site.backOut),
                instant("flower up", robot.flower::goUp));
    }

    /** Creeps onto the refuel pose, then intakes for {@link BozoAuto#REFUEL_DURATION_MILLIS}. **/
    public Step refuel(Path path) {
        return sequence("refuel",
                creep("creep to refuel pose", path),
                instant("intake on", ctx::intakeForward),
                waitMillis(ctx.clockMillis, () -> BozoAuto.REFUEL_DURATION_MILLIS));
    }

    /** Everything off, then drive to the park pose. **/
    public Step park(Path path) {
        return sequence("park",
                instant("shut off", ctx::shutOff),
                drive("to park", path));
    }

    // ======================================================================== implementations

    private static final class DriveStep implements Step {
        private final String label;
        private final AutoContext ctx;
        private final Path path;

        DriveStep(String label, AutoContext ctx, Path path) {
            if (path == null) throw new IllegalArgumentException("drive '" + label + "' has no path");
            this.label = label;
            this.ctx = ctx;
            this.path = path;
        }

        @Override public String label() { return label; }
        @Override public void start() { ctx.follower.follow(path); }
        @Override public boolean update() { return !ctx.follower.isBusy(); }
        @Override public void cancel() { ctx.follower.stop(); }
    }

    /** Waits for both flywheels, starts both launches once, finishes when both end. Cancelled mid-feed it ends both. **/
    private static final class ShootStep implements Step {
        private final AutoContext ctx;
        private boolean launched;

        ShootStep(AutoContext ctx) { this.ctx = ctx; }

        @Override public String label() { return "shoot"; }
        @Override public void start() { launched = false; }

        @Override public boolean update() {
            if (!launched) {
                if (!ctx.areFlywheelsWithinMargin()) return false; // never feed balls below speed
                ctx.robot.pollenLaunch.startLaunch();
                ctx.robot.nectarLaunch.startLaunch();
                launched = true;
                return false;
            }
            return !ctx.robot.pollenLaunch.isLaunching() && !ctx.robot.nectarLaunch.isLaunching();
        }

        @Override public void cancel() {
            ctx.robot.pollenLaunch.stopLaunch();
            ctx.robot.nectarLaunch.stopLaunch();
        }
    }
}
