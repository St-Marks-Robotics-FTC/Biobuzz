package org.firstinspires.ftc.teamcode.subsys;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Test;

public class FieldTest {
    private static final double EPS = 1e-6;
    private final Statics saved = Statics.snapshot(Field.class);

    @After
    public void restoreTunables() { saved.restore(); }

    private static MotionState at(double x, double y, double heading) {
        return MotionState.zero().withPose(new Pose(x, y, heading));
    }

    private static Field.ScoringData blue(double x, double y, double heading) {
        return new Field(true).getScoringData(at(x, y, heading));
    }

    private static Field.ScoringData red(double x, double y, double heading) {
        return new Field(false).getScoringData(at(x, y, heading));
    }

    // If this fails: the blue audience goal moved, or the aim point / distance / turret angle math is wrong
    @Test
    public void blueAudienceCenterShotGeometry() {
        Field.ScoringData d = blue(85, 30, 0.5); // blue audience center is (85, 67)
        assertEquals(37, d.distance(), EPS);
        assertEquals(Math.PI / 2, d.goalAngle(), EPS);
        assertEquals(Math.PI / 2 - 0.5, d.turretAngle(), EPS);
    }

    // If this fails: red is not the mirror of blue (its goal x is off), so Red aims at the wrong goal
    @Test
    public void redAudienceCenterShotGeometry() {
        Field.ScoringData d = red(59, 30, 0);
        assertEquals(37, d.distance(), EPS);
        assertEquals(Math.PI / 2, d.goalAngle(), EPS);
    }

    // If this fails: the goal below y=72 is not the audience goal, or the behind-the-goal offset has the wrong sign
    @Test
    public void robotBelowTheMidlineAimsAtAudienceGoalAndAboveAtScoringGoal() {
        assertEquals(37, blue(85, 30, 0).distance(), EPS);    // audience center y = 64 + 3
        assertEquals(33, blue(85, 110, 0).distance(), EPS);   // scoring center y = 80 - 3
        assertEquals(Math.toRadians(-90), blue(85, 110, 0).goalAngle(), EPS);
    }

    // If this fails: the midline y=72 is assigned to the wrong goal
    @Test
    public void robotExactlyOnTheMidlineAimsAtTheScoringGoal() {
        assertEquals(5, blue(85, 72, 0).distance(), EPS); // scoring center is (85, 77)
    }

    // If this fails: the CENTER_THRESHOLD edge picks the wrong post (>= vs >), so the aim jumps at the boundary
    @Test
    public void aimPostSwitchesAtTheCenterThreshold() {
        // blue audience: left post (76, 66), center (85, 67), right post (94, 66)
        assertEquals(Math.hypot(19.99, 37), blue(85 + 19.99, 30, 0).distance(), EPS);   // still center
        assertEquals(Math.hypot(29, 36), blue(85 + 20, 30, 0).distance(), EPS);          // exactly threshold: left post
        assertEquals(Math.hypot(29, 36), blue(85 - 20, 30, 0).distance(), EPS);          // mirrored: right post (94)
        assertEquals(Math.atan2(36, 76 - 105), blue(105, 30, 0).goalAngle(), EPS);
    }

    // If this fails: the scoring window edges are off by one (accepting one past, or rejecting the edge)
    @Test
    public void canScoreNectarWindowIsInclusiveInDepthAndWidth() {
        // depth: centerDistInFront = 67 - y must be in [30, 54]
        assertTrue(blue(85, 37, 0).canScoreNectar());       // 30
        assertFalse(blue(85, 37.01, 0).canScoreNectar());   // 29.99
        assertTrue(blue(85, 13, 0).canScoreNectar());       // 54
        assertFalse(blue(85, 12.99, 0).canScoreNectar());   // 54.01
        // width: |85 - x| <= 36
        assertTrue(blue(85 + 36, 30, 0).canScoreNectar());
        assertFalse(blue(85 + 36.01, 30, 0).canScoreNectar());
        assertTrue(blue(85 - 36, 30, 0).canScoreNectar());
        assertFalse(blue(85 - 36.01, 30, 0).canScoreNectar());
    }

    // If this fails: a robot behind the backboard is allowed to score (negative depth passes)
    @Test
    public void behindTheGoalCannotScore() {
        assertFalse(blue(85, 70, 0).canScoreNectar());
    }

    // If this fails: scoring-side depth is measured from the wrong side, so the scoring goal's window is mirrored
    @Test
    public void scoringGoalWindowMeasuresDepthFromTheOtherSide() {
        assertTrue(blue(85, 107, 0).canScoreNectar());   // 107 - 77 = 30
        assertFalse(blue(85, 106.99, 0).canScoreNectar());
        assertTrue(blue(85, 131, 0).canScoreNectar());   // 54
        assertFalse(blue(85, 131.01, 0).canScoreNectar());
    }

    // If this fails: ideal RPM is not computed from the aim post the shot actually uses
    @Test
    public void scoringDataCarriesThePollenRpmForTheAimPost() {
        Field.ScoringData d = blue(85, 30, 0);
        assertEquals(new Field(true).getPollenRPM(new Pose(85, 30), new Pose(85, 67)), d.pollenIdealRPM(), 0);
    }

    // If this fails: a steep (direct) shot uses the shallow regression or the wrong clip band
    @Test
    public void directShotUsesQuadraticRegressionClippedTo3000To3100() {
        Field f = new Field(true);
        Pose robot = new Pose(0, 0);
        assertEquals(3057.26461, f.getPollenRPM(robot, new Pose(0, 45)), 1e-4);
        assertEquals(3099.61741, f.getPollenRPM(robot, new Pose(0, 40)), 1e-4);
        assertEquals(3100, f.getPollenRPM(robot, new Pose(0, 60)), 0); // regression says 3236.8
    }

    // If this fails: a shallow shot uses the direct regression or the wrong clip band
    @Test
    public void shallowShotUsesLinearRegressionClippedTo2900To3500() {
        Field f = new Field(true);
        Pose robot = new Pose(0, 0);
        assertEquals(3131.70051, f.getPollenRPM(robot, new Pose(60, 0)), 1e-4);
        assertEquals(2900, f.getPollenRPM(robot, new Pose(40, 0)), 0);  // regression says 2850.3
        assertEquals(3500, f.getPollenRPM(robot, new Pose(100, 0)), 0); // regression says 3694.4
    }

    // If this fails: the regression switch happens at the wrong angle or on the wrong side
    @Test
    public void regressionSwitchesAtTheSwitchoffAngle() {
        Field f = new Field(true);
        double d = 45;
        Pose just_below = new Pose(d * Math.cos(Field.AUTO_RPM_SWITCHOFF_ANGLE - 0.01), d * Math.sin(Field.AUTO_RPM_SWITCHOFF_ANGLE - 0.01));
        Pose just_above = new Pose(d * Math.cos(Field.AUTO_RPM_SWITCHOFF_ANGLE + 0.01), d * Math.sin(Field.AUTO_RPM_SWITCHOFF_ANGLE + 0.01));
        assertEquals(14.068 * d + 2287.62051, f.getPollenRPM(new Pose(0, 0), just_below), 1e-4);
        assertEquals(3057.26461, f.getPollenRPM(new Pose(0, 0), just_above), 1e-4);
    }

    // If this fails: the RPM does not depend on |dx|, |dy| only, so shooting from the left differs from the right
    @Test
    public void rpmIsSymmetricAboutTheGoal() {
        Field f = new Field(true);
        assertEquals(f.getPollenRPM(new Pose(10, 10), new Pose(40, 50)), f.getPollenRPM(new Pose(70, 90), new Pose(40, 50)), 1e-9);
    }

    // If this fails: the tunable multiplier/addition are ignored, or applied before the clip instead of after
    @Test
    public void multiplierAndAdditionApplyAfterTheClip() {
        Field.AUTO_RPM_MULTIPLIER = 2;
        Field.AUTO_RPM_ADDITION = 10;
        assertEquals(3057.26461 * 2 + 10, new Field(true).getPollenRPM(new Pose(0, 0), new Pose(0, 45)), 1e-4);
        assertEquals(3100 * 2 + 10, new Field(true).getPollenRPM(new Pose(0, 0), new Pose(0, 60)), 1e-4);
    }

    // If this fails: a moving robot gets no scoring data at all, so auto shoot stops while driving
    @Test
    public void movingRobotStillGetsScoringData() {
        MotionState moving = MotionState.ofVelocity(new Pose(85, 30, 0), new com.pedropathing.math.Velocity(0, 30, 0));
        assertNotNull(new Field(true).getScoringData(moving));
    }
}
