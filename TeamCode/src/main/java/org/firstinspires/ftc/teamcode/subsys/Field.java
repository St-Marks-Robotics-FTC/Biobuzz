package org.firstinspires.ftc.teamcode.subsys;

import androidx.annotation.NonNull;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Configurable
public class Field {
    /** configurables **/

    // auto RPM
    public static double POLLEN_RPM_ADDITION = 50; // add this many RPMs to auto RPM output
    public static double POLLEN_RPM_MULTIPLIER = 1; // multiply auto RPM output by this
    public static double NECTAR_RPM_ADDITION = 100; // add this many RPMs to auto RPM output
    public static double NECTAR_RPM_MULTIPLIER = 1; // multiply auto RPM output by this

    public static double CENTER_THRESHOLD = 20;

    public static double AUDIENCE_Y = 64;

    public static double SCORING_Y = 80;
    public static double AUTO_RPM_SWITCHOFF_ANGLE = 0.965251;

    public static double MAX_SCORING_ABS_RELATIVE_X = 36;
    public static double MAX_SCORING_RELATIVE_Y = 1000; // shouldn't make a difference
    public static double MIN_SCORING_RELATIVE_Y = 30;

    // from Onshape 12-8-2026
    public static double POLLEN_OFFSET = 3.714;
    public static double NECTAR_OFFSET = 2.842;

    /** end configurables **/

    private boolean isBlueTeam;

    public Field(boolean isBlueTeam) {
        this.isBlueTeam = isBlueTeam;
    }

    /*
    Goal aim points. Each goal has a left post (lower x), a right post
    (higher x) and a center point. Y offsets are measured "behind" the goal, i.e. away from the
    side the robot shoots from: +y for the audience goal (robot below it), -y for the scoring
    goal (robot above it). Both goals of a color share the same offsets, mirrored.

    The audience (y=64) and scoring (y=80) goals are mirrored across y=72, so behindY flips the
    offset direction between them.

    blue: left x=76 (+2 behind), right x=94 (+2 behind), center x=85 (+3 behind)
    red:  left x=50 (+2 behind), right x=68 (+2 behind), center x=59 (+3 behind)
     */

    public ScoringData getScoringData(MotionState robotState) {
        Pose robotPose = robotState.pose();
        Pose pollenShooterPose = getPollenShooterPose(robotPose);
        Pose nectarShooterPose = getNectarShooterPose(robotPose);
        boolean isAudienceUp = (robotPose.y() < 72);
        Goal target = getGoal(isAudienceUp);
        double behindY = isAudienceUp ? 1 : -1; // direction from the robot's side of the goal toward the backboard

        double robotX = robotPose.x();
        double robotY = robotPose.y();

        double centerX = target.getCenterPose().x();

        Pose aimPost;

        if (robotX - centerX >= CENTER_THRESHOLD) {
            aimPost = target.getLeftPose(); // robot is to the right, aim at the far (left) post
        } else if (centerX - robotX >= CENTER_THRESHOLD) {
            aimPost = target.getRightPose(); // robot is to the left, aim at the far (right) post
        } else { // robot is close enough to the center
            aimPost = target.getCenterPose();
        }

        double goalX = aimPost.x();
        double goalY = aimPost.y();

        double robotDY = goalY - nectarShooterPose.y();
        double robotDX = goalX - nectarShooterPose.x();

        double pollenDY = goalY - pollenShooterPose.y();
        double pollenDX = goalX - pollenShooterPose.x();

        double nectarAngle = AngleUnit.normalizeRadians(Math.atan2(robotDY, robotDX));
        double pollenAngle = AngleUnit.normalizeRadians(Math.atan2(pollenDY, pollenDX));

        double pollenDGoal = pollenShooterPose.distance(aimPost);
        double nectarDGoal = nectarShooterPose.distance(aimPost);

        // robot must be on its shooting side of the goal (in front of it, not behind the backboard)
        double centerDistInFront = behindY * (target.getCenterPose().y() - robotY);
        boolean canScore = (Math.abs(centerX - robotX) <= MAX_SCORING_ABS_RELATIVE_X) &&
                (centerDistInFront >= MIN_SCORING_RELATIVE_Y) &&
                (centerDistInFront <= MAX_SCORING_RELATIVE_Y);

        double pollenIdealRPM = getPollenRPM(pollenShooterPose, aimPost);
        double nectarIdealRPM = getNectarRPM(nectarShooterPose, aimPost);

        double turretAngle = AngleUnit.normalizeRadians(pollenAngle - robotPose.heading()); // account for robot heading

        return new ScoringData(canScore, pollenDGoal, nectarDGoal, nectarAngle, turretAngle, pollenIdealRPM, nectarIdealRPM);
    }

    private Pose getPollenShooterPose(Pose robotPose) {
        double x = robotPose.x() + Math.cos(robotPose.heading()) * POLLEN_OFFSET;
        double y = robotPose.y() + Math.sin(robotPose.heading()) * POLLEN_OFFSET;

        return new Pose(x, y);
    }

    private Pose getNectarShooterPose(Pose robotPose) {
        // nectar shooter is behind center so we subtract
        double x = robotPose.x() - Math.cos(robotPose.heading()) * NECTAR_OFFSET;
        double y = robotPose.y() - Math.sin(robotPose.heading()) * NECTAR_OFFSET;

        return new Pose(x, y);
    }

    private Goal getGoal(boolean isAudienceUp) {
        double baseY = isAudienceUp ? AUDIENCE_Y : SCORING_Y;
        double behindY = isAudienceUp ? 1 : -1; // +y is behind the audience goal, -y behind the scoring goal
        if (isBlueTeam) {
            // both goals for blue team share the same x values
            return new Goal(true,
                    new Pose(76, baseY + behindY * 2),  // actual x pos: 74in
                    new Pose(94, baseY + behindY * 2),  // actual x pos: 96in
                    new Pose(85, baseY + behindY * 3));
        } else {
            // both goals for red team share the same x values
            return new Goal(false,
                    new Pose(50, baseY + behindY * 2),  // actual x pos: 48in
                    new Pose(68, baseY + behindY * 2),  // actual x pos: 70in
                    new Pose(59, baseY + behindY * 3));
        }
    }

    public double getPollenRPM(Pose shooterPose, Pose goalPose) {
        // from Desmos: https://www.desmos.com/calculator/gy5epbwyah
        // 11-18-2026

        double d = shooterPose.distance(goalPose);
        double angleToGoal = Math.atan2(Math.abs(shooterPose.y() - goalPose.y()), Math.abs(shooterPose.x() - goalPose.x()));

        double mathRPM;
        // select our dataset
        if (angleToGoal > AUTO_RPM_SWITCHOFF_ANGLE) {
            // shooting pretty directly
            mathRPM = 1.02203 * d * d - 95.34311 * d + 5278.09381;
            // keep it within the regression outputs
            mathRPM = Range.clip(mathRPM, 3000, 3100);
        } else {
            // shallow angle shot
            mathRPM = 14.068 * d + 2287.62051;
            // keep it within the regression outputs
            mathRPM = Range.clip(mathRPM, 2900, 3500);
        }

        return mathRPM * POLLEN_RPM_MULTIPLIER + POLLEN_RPM_ADDITION;
    }

    public double getNectarRPM(Pose shooterPose, Pose goalPose) {
        // TODO: tune me with actual values
        // stolen from pollen

        // from Desmos: https://www.desmos.com/calculator/gy5epbwyah
        // 11-18-2026

        double d = shooterPose.distance(goalPose);
        double angleToGoal = Math.atan2(Math.abs(shooterPose.y() - goalPose.y()), Math.abs(shooterPose.x() - goalPose.x()));

        double mathRPM;
        // select our dataset
        if (angleToGoal > AUTO_RPM_SWITCHOFF_ANGLE) {
            // shooting pretty directly
            mathRPM = 1.02203 * d * d - 95.34311 * d + 5278.09381;
            // keep it within the regression outputs
            mathRPM = Range.clip(mathRPM, 3000, 3100);
        } else {
            // shallow angle shot
            mathRPM = 14.068 * d + 2287.62051;
            // keep it within the regression outputs
            mathRPM = Range.clip(mathRPM, 2900, 3500);
        }

        return mathRPM * NECTAR_RPM_MULTIPLIER + NECTAR_RPM_ADDITION;
    }

    private static class Goal {
        private final boolean isBlue;
        private final Pose leftPose;
        private final Pose rightPose;
        private final Pose centerPose;

        Goal(boolean isBlue, Pose leftPose, Pose rightPose, Pose centerPose) {
            this.isBlue = isBlue;
            this.leftPose = leftPose;
            this.rightPose = rightPose;
            this.centerPose = centerPose;
        }

        public boolean getIsBlue() {
            return isBlue;
        }

        public Pose getRightPose() {
            return rightPose;
        }

        public Pose getLeftPose() {
            return leftPose;
        }
        public Pose getCenterPose() {
            return centerPose;
        }

        @NonNull
        public String toString() {
            String teamName = isBlue ? "Blue" : "Red";
            return "Team: " + teamName + " Center Pose: " + centerPose.toString() + " Left Pose: " + leftPose.toString() + " Right Pose: " + rightPose.toString();
        }
    }

    public static class ScoringData {
        private final boolean canScore; // whether we can score nectar at this point
        private final double pollenDistance; // distance to goal in inches
        private final double nectarDistance; // distance to goal in inches
        private final double nectarAngle; // angle to goal in radians
        private final double turretAngle; // ideal turret angle for shooting
        private final double pollenIdealRPM; // ideal RPM for pollen auto shoot
        private final double nectarIdealRPM; // ideal RPM for nectar auto shoot

        public ScoringData(boolean canScore, double pollenDistance, double nectarDistance, double nectarAngle, double turretAngle, double pollenIdealRPM, double nectarIdealRPM) {
            this.canScore = canScore;
            this.pollenDistance = pollenDistance;
            this.nectarDistance = nectarDistance;
            this.nectarAngle = nectarAngle;
            this.turretAngle = turretAngle;
            this.pollenIdealRPM = pollenIdealRPM;
            this.nectarIdealRPM = nectarIdealRPM;
        }

        public boolean canScore() { return canScore; }

        public double pollenDistance() {
            return pollenDistance;
        }

        public double nectarDistance() {
            return nectarDistance;
        }

        public double nectarAngle() {
            return nectarAngle;
        }

        public double turretAngle() {
            return turretAngle;
        }

        public double pollenIdealRPM() {
            return pollenIdealRPM;
        }

        public double nectarIdealRPM() {
            return nectarIdealRPM;
        }

        @NonNull
        public String toString() {
            return "canScoreNectar: " + canScore +
                    " pollenD: " + pollenDistance +
                    " nectarD: " + nectarDistance +
                    " goalAngle: " + nectarAngle +
                    " turretAngle: " + turretAngle +
                    " pollenIdealRPM: " + pollenIdealRPM +
                    " nectarIdealRPM: " + nectarIdealRPM;
        }
    }
}
