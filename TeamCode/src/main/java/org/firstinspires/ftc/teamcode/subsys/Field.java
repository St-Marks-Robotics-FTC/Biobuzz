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

    public static double DX_SWITCHOFF = 20;

    public static double AUDIENCE_Y = 64;

    public static double SCORING_Y = 80;
    public static double AUTO_RPM_SWITCHOFF_ANGLE = 0.965251;

    // from Onshape 12-8-2026
    public static double POLLEN_OFFSET = 3.714;
    public static double NECTAR_OFFSET = 2.842;

    /** end configurables **/

    private boolean isBlueTeam;

    public Field(boolean isBlueTeam) {
        this.isBlueTeam = isBlueTeam;
    }

    // TODO: add fixed lookahead based off of velocity
    public ScoringData getScoringData(MotionState robotState) {
        Pose robotPose = robotState.pose();
        Pose pollenShooterPose = getPollenShooterPose(robotPose);
        Pose nectarShooterPose = getNectarShooterPose(robotPose);
        boolean isAudienceUp = (robotPose.y() < 72);
        Goal target = getGoal(isAudienceUp);

        Pose leftPost = target.getLeftPose();
        Pose rightPost = target.getRightPose();

        double leftPostHeading = headingBetweenPoses(leftPost, robotPose);
        double rightPostHeading = headingBetweenPoses(rightPost, robotPose);

        Pose centerPost = target.getCenterPose();

        double pollenAngle = findIdealHeading(pollenShooterPose, leftPost, rightPost);
        double nectarAngle = findIdealHeading(nectarShooterPose, leftPost, rightPost);

        double pollenDGoal = pollenShooterPose.distance(centerPost);
        double nectarDGoal = nectarShooterPose.distance(centerPost);

        double pollenIdealRPM = getPollenRPM(pollenShooterPose, centerPost);
        double nectarIdealRPM = getNectarRPM(nectarShooterPose, centerPost);

        double turretAngle = AngleUnit.normalizeRadians(pollenAngle - robotPose.heading()); // account for robot heading

        return new ScoringData(pollenDGoal, nectarDGoal, nectarAngle, turretAngle, pollenIdealRPM, nectarIdealRPM);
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

    private double findIdealHeading(Pose shooterPose, Pose leftPost, Pose rightPost) {
        double leftPostHeading = headingBetweenPoses(leftPost, shooterPose);
        double rightPostHeading = headingBetweenPoses(rightPost, shooterPose);

        return AngleUnit.normalizeRadians((leftPostHeading + rightPostHeading) / 2);
    }

    private double headingBetweenPoses(Pose pose1, Pose pose2) {
        double dX = pose1.x() - pose2.x();
        double dY = pose1.y() - pose2.y();

        return AngleUnit.normalizeRadians(Math.atan2(dY, dX));
    }

    private Goal getGoal(boolean isAudienceUp) {
        double baseY = isAudienceUp ? AUDIENCE_Y : SCORING_Y;

        if (isBlueTeam) {
            // both goals for blue team share the same x values
            return new Goal(
                    new Pose(76, baseY),  // actual x pos: 74in
                    new Pose(94, baseY)   // actual x pos: 96in
            );
        } else {
            // both goals for red team share the same x values
            return new Goal(
                    new Pose(50, baseY),  // actual x pos: 48in
                    new Pose(68, baseY)  // actual x pos: 70in
            );
        }
    }

    public double getPollenRPM(Pose shooterPose, Pose goalPose) {
        // from Desmos: https://www.desmos.com/calculator/gy5epbwyah
        // 11-18-2026

        double d = shooterPose.distance(goalPose);
        double absDX= Math.abs(shooterPose.x() - goalPose.x());

        double mathRPM;
        // select our dataset
        if (absDX < DX_SWITCHOFF) {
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
        double absDX= Math.abs(shooterPose.x() - goalPose.x());

        double mathRPM;
        // select our dataset
        if (absDX < DX_SWITCHOFF) {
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
        private final Pose leftPose;
        private final Pose rightPose;

        Goal(Pose leftPose, Pose rightPose) {
            this.leftPose = leftPose;
            this.rightPose = rightPose;
        }

        public Pose getRightPose() {
            return rightPose;
        }

        public Pose getLeftPose() {
            return leftPose;
        }
        public Pose getCenterPose() {
            double x = (leftPose.x() + rightPose.x()) / 2;
            double y = (leftPose.y() + rightPose.y()) / 2;

            return new Pose (x, y); // no heading - but we don't use it for calculations anyways
        }

        @NonNull
        public String toString() {
            return "Center Pose: " + getCenterPose().toString() + " Left Pose: " + leftPose.toString() + " Right Pose: " + rightPose.toString();
        }
    }

    public static class ScoringData {
        private final double pollenDistance; // distance to goal in inches
        private final double nectarDistance; // distance to goal in inches
        private final double nectarAngle; // angle to goal in radians
        private final double turretAngle; // ideal turret angle for shooting
        private final double pollenIdealRPM; // ideal RPM for pollen auto shoot
        private final double nectarIdealRPM; // ideal RPM for nectar auto shoot

        public ScoringData(double pollenDistance, double nectarDistance, double nectarAngle, double turretAngle, double pollenIdealRPM, double nectarIdealRPM) {
            this.pollenDistance = pollenDistance;
            this.nectarDistance = nectarDistance;
            this.nectarAngle = nectarAngle;
            this.turretAngle = turretAngle;
            this.pollenIdealRPM = pollenIdealRPM;
            this.nectarIdealRPM = nectarIdealRPM;
        }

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
            return "pollenD: " + pollenDistance +
                    " nectarD: " + nectarDistance +
                    " goalAngle: " + nectarAngle +
                    " turretAngle: " + turretAngle +
                    " pollenIdealRPM: " + pollenIdealRPM +
                    " nectarIdealRPM: " + nectarIdealRPM;
        }
    }
}
