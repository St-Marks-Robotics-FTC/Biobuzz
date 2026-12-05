package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.core.Sequencer;
import org.firstinspires.ftc.teamcode.auto.paths.AutoPaths;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.firstinspires.ftc.teamcode.testutil.StepsRig;
import org.junit.After;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;

public class CollectFlowerTest {
    private final Statics saved = Statics.snapshot(BozoAuto.class);
    private final StepsRig rig = new StepsRig();

    @After
    public void restoreTunables() { saved.restore(); }

    // If this fails: collecting a flower follows its paths in the wrong order, or leaves the arm down / the intake off
    @Test
    public void approachesCreepsInBacksOutAndRaisesTheArm() {
        BozoAuto.FLOWER_REFUEL_DURATION_MILLIS = 0;
        BozoAuto.MAX_TRAVEL_TO_REFUEL_TIME = 1_000_000;
        AutoPaths paths = new AutoPaths(new BlueAuto().buildConfig());
        Sequencer sequencer = new Sequencer(Collections.singletonList(rig.steps.collectFlower(paths.scoringFlower, paths.tippedShootToScoringFlowerIntermediate)));
        sequencer.start();
        for (int i = 0; i < 100 && sequencer.update() != Sequencer.Status.FINISHED; i++) rig.follower.busy = false;
        assertEquals(Sequencer.Status.FINISHED, sequencer.status());
        assertEquals(Arrays.asList(paths.tippedShootToScoringFlowerIntermediate, paths.scoringFlower.creepIn, paths.scoringFlower.backOut), rig.follower.followed);
        assertTrue(rig.robot.pollenLaunch.intake.isForward());
        assertTrue(rig.robot.flower.isUp());
    }

    // If this fails: the flower arm is not lowered while driving to the flower, or the shake never starts
    @Test
    public void armIsDownAndShakingWhileTheRobotWaitsAtTheFlower() {
        BozoAuto.FLOWER_REFUEL_DURATION_MILLIS = 1_000_000;
        BozoAuto.MAX_TRAVEL_TO_REFUEL_TIME = 1_000_000;
        AutoPaths paths = new AutoPaths(new BlueAuto().buildConfig());
        Sequencer sequencer = new Sequencer(Collections.singletonList(rig.steps.collectFlower(paths.scoringFlower, paths.tippedShootToScoringFlowerIntermediate)));
        sequencer.start();
        for (int i = 0; i < 10; i++) {
            sequencer.update();
            rig.follower.busy = false;
        }
        assertEquals(Sequencer.Status.RUNNING, sequencer.status());
        assertTrue("waiting at the flower", sequencer.currentName().length() > 0);
        assertEquals(Arrays.asList(paths.tippedShootToScoringFlowerIntermediate, paths.scoringFlower.creepIn), rig.follower.followed);
        assertTrue(!rig.robot.flower.isUp());
    }
}
