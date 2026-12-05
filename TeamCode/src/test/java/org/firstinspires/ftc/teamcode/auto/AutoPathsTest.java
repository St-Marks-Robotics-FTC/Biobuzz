package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.auto.paths.AutoPaths;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Test;

public class AutoPathsTest {
    private static final double EPS = 1e-6;
    private final Statics saved = Statics.snapshot(BozoAuto.class);
    private final AutoConfig c = new BlueAuto().buildConfig();

    @After
    public void restoreTunables() { saved.restore(); }

    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private static void assertRuns(String name, Pose from, Pose to, Path path) {
        assertEquals(name + " start x", from.x(), path.get(0).x(), EPS);
        assertEquals(name + " start y", from.y(), path.get(0).y(), EPS);
        assertEquals(name + " end x", to.x(), path.endPose().x(), EPS);
        assertEquals(name + " end y", to.y(), path.endPose().y(), EPS);
    }

    private static void assertHeading(String name, double expected, double actual) {
        assertEquals(name, 0, wrap(expected - actual), 1e-6);
    }

    // If this fails: a path goes between the wrong poses (swapped from/to, a pose from the wrong field of the config)
    @Test
    public void everyPathRunsBetweenItsNamedPoses() {
        AutoPaths p = new AutoPaths(c);
        assertRuns("startToShoot", c.startPose, c.shootPose, p.startToShoot);
        assertRuns("shootToIntermediate", c.shootPose, c.intermediatePose, p.shootToIntermediate);
        assertRuns("intermediateToRefuel", c.intermediatePose, c.refuelPose, p.intermediateToRefuel);
        assertRuns("refuelToShoot", c.refuelPose, c.shootPose, p.refuelToShoot);
        assertRuns("shootToTippedShoot", c.shootPose, c.tippedShootPose, p.shootToTippedShoot);
        assertRuns("tippedShootToScoringFlowerIntermediate", c.tippedShootPose, c.scoringFlowerIntermediatePose, p.tippedShootToScoringFlowerIntermediate);
        assertRuns("scoringFlowerIntermediateToTippedShoot", c.scoringFlowerIntermediatePose, c.tippedShootPose, p.scoringFlowerIntermediateToTippedShoot);
        assertRuns("shootToScoringFlowerIntermediate", c.shootPose, c.scoringFlowerIntermediatePose, p.shootToScoringFlowerIntermediate);
        assertRuns("tippedShootToAudienceFlowerIntermediate", c.tippedShootPose, c.audienceFlowerIntermediatePose, p.tippedShootToAudienceFlowerIntermediate);
        assertRuns("shootToAudienceFlowerIntermediate", c.shootPose, c.audienceFlowerIntermediatePose, p.shootToAudienceFlowerIntermediate);
        assertRuns("audienceFlowerIntermediateToCheckpoint", c.audienceFlowerIntermediatePose, c.audienceCheckpointPose, p.audienceFlowerIntermediateToCheckpoint);
        assertRuns("checkpointToShoot", c.audienceCheckpointPose, c.shootPose, p.checkpointToShoot);
        assertRuns("checkpointToTippedShoot", c.audienceCheckpointPose, c.tippedShootPose, p.checkpointToTippedShoot);
        assertRuns("shootToPark", c.shootPose, c.parkPose, p.shootToPark);
        assertRuns("tippedShootToPark", c.tippedShootPose, c.parkPose, p.tippedShootToPark);
        assertRuns("scoringFlowerIntermediateToPark", c.scoringFlowerIntermediatePose, c.parkPose, p.scoringFlowerIntermediateToPark);
    }

    // If this fails: a flower site creeps in or backs out between the wrong poses, or names the wrong flower
    @Test
    public void flowerSitesCreepFromTheIntermediateToTheFlowerAndBack() {
        AutoPaths p = new AutoPaths(c);
        assertRuns("scoring creepIn", c.scoringFlowerIntermediatePose, c.scoringFlowerPose, p.scoringFlower.creepIn);
        assertRuns("scoring backOut", c.scoringFlowerPose, c.scoringFlowerIntermediatePose, p.scoringFlower.backOut);
        assertRuns("audience creepIn", c.audienceFlowerIntermediatePose, c.audienceFlowerPose, p.audienceFlower.creepIn);
        assertRuns("audience backOut", c.audienceFlowerPose, c.audienceFlowerIntermediatePose, p.audienceFlower.backOut);
        assertEquals("scoring flower", p.scoringFlower.name);
        assertEquals("audience flower", p.audienceFlower.name);
    }

    // If this fails: the speed caps are lost (paths run at full speed into a flower) or leak onto unrelated paths
    @Test
    public void onlyTheFlowerAndRefuelPathsAreSpeedLimited() {
        AutoPaths p = new AutoPaths(c);
        for (Path limited : new Path[]{p.scoringFlower.creepIn, p.scoringFlower.backOut, p.audienceFlower.creepIn,
                p.audienceFlower.backOut, p.intermediateToRefuel}) {
            assertEquals(1, limited.modifiers.size());
        }
        for (Path free : new Path[]{p.startToShoot, p.shootToIntermediate, p.refuelToShoot, p.shootToTippedShoot, p.shootToPark}) {
            assertTrue(free.modifiers.isEmpty());
        }
    }

    // If this fails: a cross-field path does not keep its heading, turn to 90/270, hold it, then turn to the final heading
    @Test
    public void crossFieldPathsHoldTheDrivingDirectionHeadingInTheMiddle() {
        AutoPaths p = new AutoPaths(c);
        Object[][] crossField = {
                {"shootToTippedShoot", c.shootPose, c.tippedShootPose, p.shootToTippedShoot},
                {"shootToScoringFlowerIntermediate", c.shootPose, c.scoringFlowerIntermediatePose, p.shootToScoringFlowerIntermediate},
                {"tippedShootToAudienceFlowerIntermediate", c.tippedShootPose, c.audienceFlowerIntermediatePose, p.tippedShootToAudienceFlowerIntermediate},
                {"checkpointToTippedShoot", c.audienceCheckpointPose, c.tippedShootPose, p.checkpointToTippedShoot},
                {"shootToPark", c.shootPose, c.parkPose, p.shootToPark},
        };
        for (Object[] row : crossField) {
            String name = (String) row[0];
            Pose from = (Pose) row[1];
            Pose to = (Pose) row[2];
            Path path = (Path) row[3];
            double hold = Math.toRadians(to.y() > from.y() ? 90 : 270);
            assertHeading(name + " start", from.heading(), path.heading(0));
            assertHeading(name + " before the turn", from.heading(), path.heading(BozoAuto.CROSS_FIELD_HOLD_FROM / 2));
            assertHeading(name + " middle", hold, path.heading((BozoAuto.CROSS_FIELD_TURN_DONE + BozoAuto.CROSS_FIELD_HOLD_UNTIL) / 2));
            assertHeading(name + " end", to.heading(), path.heading(1));
        }
    }

    // If this fails: the refuel path turns too early (it should hold the intermediate heading until 70 percent)
    @Test
    public void refuelPathHoldsTheIntermediateHeadingThenTurnsToTheRefuelHeading() {
        AutoPaths p = new AutoPaths(c);
        assertHeading("early", c.intermediatePose.heading(), p.intermediateToRefuel.heading(0.5));
        assertHeading("end", c.refuelPose.heading(), p.intermediateToRefuel.heading(1));
    }

    // If this fails: a plain line does not turn linearly from the first to the last heading
    @Test
    public void plainLinesInterpolateHeadingLinearly() {
        AutoPaths p = new AutoPaths(c);
        double delta = wrap(c.shootPose.heading() - c.startPose.heading());
        assertHeading("start", c.startPose.heading(), p.startToShoot.heading(0));
        assertHeading("middle", c.startPose.heading() + delta / 2, p.startToShoot.heading(0.5));
        assertHeading("end", c.shootPose.heading(), p.startToShoot.heading(1));
    }

    private void assertTunablesRejected(String why) {
        try {
            new AutoPaths(c);
            fail("accepted " + why);
        } catch (IllegalStateException expected) {
            assertTrue(expected.getMessage(), expected.getMessage().contains("cross-field"));
        }
        saved.restore();
    }

    // If this fails: out-of-order cross-field fractions build a path with a broken heading profile instead of failing at init
    @Test
    public void crossFieldFractionsMustBeStrictlyIncreasingAndInsideZeroToOne() {
        BozoAuto.CROSS_FIELD_HOLD_FROM = 0;
        assertTunablesRejected("HoldFrom = 0");
        BozoAuto.CROSS_FIELD_HOLD_FROM = -0.1;
        assertTunablesRejected("negative HoldFrom");
        BozoAuto.CROSS_FIELD_TURN_DONE = BozoAuto.CROSS_FIELD_HOLD_FROM;
        assertTunablesRejected("TurnDone = HoldFrom");
        BozoAuto.CROSS_FIELD_HOLD_UNTIL = BozoAuto.CROSS_FIELD_TURN_DONE;
        assertTunablesRejected("HoldUntil = TurnDone");
        BozoAuto.CROSS_FIELD_HOLD_UNTIL = 1;
        assertTunablesRejected("HoldUntil = 1");
        BozoAuto.CROSS_FIELD_HOLD_UNTIL = 1.5;
        assertTunablesRejected("HoldUntil > 1");
    }
}
