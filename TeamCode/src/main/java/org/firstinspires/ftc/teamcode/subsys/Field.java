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
    public static double AUTO_RPM_ADDITION = 0; // add this many RPMs to auto RPM output
    public static double AUTO_RPM_MULTIPLIER = 1; // multiply auto RPM output by this

    public static double CENTER_THRESHOLD = 20;

    public static double AUDIENCE_Y = 64;

    public static double SCORING_Y = 80;
    public static double AUTO_RPM_SWITCHOFF_ANGLE = 0.965251;

    public static double MAX_SCORING_ABS_RELATIVE_X = 36;
    public static double MAX_SCORING_RELATIVE_Y = 54;
    public static double MIN_SCORING_RELATIVE_Y = 30;

    public static double STATIC_SHOT_DELAY = 0.05;
    public static double SHOOTER_Z = 0; // TODO
    public static double GOAL_Z = 0; // TODO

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
        boolean isMoving = Math.hypot(robotState.velocity().vx, robotState.velocity().vy) > 0.1 * 1/inchesToMeters(1);
        Pose robotPose = robotState.pose();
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

        //Change GOALZ
        final double turretZ = 0.32717; // calibrated 2-13-26
        final double goalZ = 0.7874; // calibrated 2-13-26

        // convert from inches to meters
        double robotXMeters = inchesToMeters(robotX);
        double robotYMeters = inchesToMeters(robotY);

        double goalXMeters = inchesToMeters(goalX);
        double goalYMeters = inchesToMeters(goalY);

        final double g = 9.81;
        final double angle = 75 * Math.PI/180;

        if (!isMoving){
            double dxN = goalXMeters - robotXMeters;
            double dyN = goalYMeters - robotYMeters;
            double d = Math.hypot(dxN, dyN);
            double h = goalZ - turretZ;

            double cos = Math.cos(angle);
            double tan = Math.tan(angle);

            double denom = 2 * cos * cos * (d * tan - h);
            if (denom <= 0) return null;

            double v = Math.sqrt((g * d * d) / denom);
            double RPM = velocityToRPM(v);


            double desiredAbsoluteHeading = Math.atan2(dyN, dxN);
            double turretAngle = desiredAbsoluteHeading - robotPose.heading();
        }
        else{
            double shotDelay = STATIC_SHOT_DELAY;

            // Convert positions and velocities from inches to meters

            double robotVx = inchesToMeters(robotState.velocity().vx);
            double robotVy = inchesToMeters(robotState.velocity().vy);

            //Predict robot position at firing time
            double fireX = robotX + robotVx * shotDelay;
            double fireY = robotY + robotVy * shotDelay;

            //Compute horizontal displacement to goal
            double dxM = goalX - fireX;
            double dyM = goalY - fireY;
            double d = Math.hypot(dxM, dyM);
            double h = GOAL_Z - SHOOTER_Z;

            //Compute required projectile speed ignoring robot motion
            double cosAngle = Math.cos(angle);
            double denom = 2 * cosAngle * cosAngle * (d * Math.tan(angle) - h);
            if (denom <= 0) {
                // No physical solution possible
                return null;
            }
            double vReq = Math.sqrt(g * d * d / denom);

            //Compute required field-frame velocity vector
            double thetaField = Math.atan2(dyM, dxM);
            double vReqX = vReq * Math.cos(thetaField);
            double vReqY = vReq * Math.sin(thetaField);

            //Compute required velocity relative to robot
            double vShotX = vReqX - robotVx;
            double vShotY = vReqY - robotVy;

            //Compute turret angle relative to robot
            double phi = Math.atan2(vShotY, vShotX);
            double turretAngle = (phi - robotPose.heading());

            //Compute shooter speed
            double vShot = Math.hypot(vShotX, vShotY);
            double RPM = velocityToRPM(vShot);
        }




        double dY = goalY - robotY;
        double dX = goalX - robotX;
        double angleToGoal = Math.atan2(dY, dX);
        double dToGoal = robotPose.distance(aimPost);

        // robot must be on its shooting side of the goal (in front of it, not behind the backboard)
        double centerDistInFront = behindY * (target.getCenterPose().y() - robotY);
        boolean canScore = (Math.abs(centerX - robotX) <= MAX_SCORING_ABS_RELATIVE_X) &&
                (centerDistInFront >= MIN_SCORING_RELATIVE_Y) &&
                (centerDistInFront <= MAX_SCORING_RELATIVE_Y);

        double pollenIdealRPM = getPollenRPM(robotPose, aimPost);
        double nectarIdealRPM = getNectarRPM(robotPose, aimPost);

        double turretAngle = AngleUnit.normalizeRadians(angleToGoal - robotPose.heading()); // account for robot heading

        return new ScoringData(canScore, dToGoal, angleToGoal, turretAngle, pollenIdealRPM, nectarIdealRPM);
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

    public double getPollenRPM(Pose robotPose, Pose goalPose) {
        // from Desmos: https://www.desmos.com/calculator/gy5epbwyah
        // 11-18-2026

        double d = robotPose.distance(goalPose);
        double angleToGoal = Math.atan2(Math.abs(robotPose.y() - goalPose.y()), Math.abs(robotPose.x() - goalPose.x()));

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

        return mathRPM * AUTO_RPM_MULTIPLIER + AUTO_RPM_ADDITION;
    }

    public double getNectarRPM(Pose robotPose, Pose goalPose) {
        // TODO: tune me with actual values
        // stolen from pollen

        // from Desmos: https://www.desmos.com/calculator/gy5epbwyah
        // 11-18-2026

        double d = robotPose.distance(goalPose);
        double angleToGoal = Math.atan2(Math.abs(robotPose.y() - goalPose.y()), Math.abs(robotPose.x() - goalPose.x()));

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

        return mathRPM * AUTO_RPM_MULTIPLIER + AUTO_RPM_ADDITION;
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

    private double velocityToRPM(double velocity)
    {
        // TODO: recalibrate this
        return (velocity + 0.475726) / 0.00246641;
    }

    private double inchesToMeters(double inches) {
        return inches * 0.0254;
    }

    public static class ScoringData {
        private final boolean canScoreNectar; // whether
        private final double distance; // distance to goal in inches
        private final double goalAngle; // angle to goal in radians
        private final double turretAngle; // ideal turret angle for shooting
        private final double pollenIdealRPM; // ideal RPM for pollen auto shoot
        private final double nectarIdealRPM; // ideal RPM for nectar auto shoot

        public ScoringData(boolean canScoreNectar, double distance, double goalAngle, double turretAngle, double pollenIdealRPM, double nectarIdealRPM) {
            this.canScoreNectar = canScoreNectar;
            this.distance = distance;
            this.goalAngle = goalAngle;
            this.turretAngle = turretAngle;
            this.pollenIdealRPM = pollenIdealRPM;
            this.nectarIdealRPM = nectarIdealRPM;
        }

        public boolean canScoreNectar() { return canScoreNectar; }

        public double distance() {
            return distance;
        }

        public double goalAngle() {
            return goalAngle;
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
            return "canScoreNectar: " + canScoreNectar +
                    " d: " + distance +
                    " goalAngle: " + goalAngle +
                    " turretAngle: " + turretAngle +
                    " pollenIdealRPM: " + pollenIdealRPM +
                    " nectarIdealRPM: " + nectarIdealRPM;
        }
    }
}
