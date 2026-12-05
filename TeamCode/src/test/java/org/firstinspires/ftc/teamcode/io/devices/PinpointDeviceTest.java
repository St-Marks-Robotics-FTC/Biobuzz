package org.firstinspires.ftc.teamcode.io.devices;

import org.firstinspires.ftc.teamcode.io.core.IoDevice;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

public class PinpointDeviceTest {
    private static final long MS = 1_000_000L;

    /** a localizer whose pose the test moves; setPose moves it like the real Pinpoint does */
    private static final class FakeLocalizer {
        MotionState state = MotionState.zero().withPose(new Pose(1, 2, 3));
        int updateCalls = 0;
        final List<Pose> setPoses = new ArrayList<>();

        final Localizer localizer = (Localizer) Proxy.newProxyInstance(
                Localizer.class.getClassLoader(), new Class<?>[]{Localizer.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "update":
                            updateCalls++;
                            return null;
                        case "state":
                            return state;
                        case "setPose":
                            setPoses.add((Pose) args[0]);
                            state = state.withPose((Pose) args[0]);
                            return null;
                        default:
                            throw new UnsupportedOperationException(method.getName());
                    }
                });

        void moveTo(Pose pose) { state = state.withPose(pose); }
    }

    private final List<IoDevice> devices = new ArrayList<>();
    private final FakeLocalizer hw = new FakeLocalizer();

    private PinpointDevice pinpoint() {
        return new PinpointDevice(devices::add, "pinpoint", hw.localizer);
    }

    private static void assertPose(String message, double x, double y, double heading, Pose pose) {
        assertEquals(message + " x", x, pose.x(), 0);
        assertEquals(message + " y", y, pose.y(), 0);
        assertEquals(message + " heading", heading, pose.heading(), 0);
    }

    // If this fails: the follower has no pose until the I/O thread's first cycle, or the sample is not the initial read
    @Test
    public void constructionPublishesTheInitialPoseWithoutUpdating() {
        PinpointDevice p = pinpoint();
        assertPose("state", 1, 2, 3, p.state().pose());
        assertPose("sample", 1, 2, 3, p.latestSample().state().pose());
        assertEquals(0, hw.updateCalls);
    }

    // If this fails: a localizer with nothing to write reports a pending change and wastes a write
    @Test
    public void hasNothingToWriteUntilSetPose() {
        assertEquals(0, pinpoint().pendingChange(), 0);
    }

    // If this fails: the Pinpoint is read only when the time interval passes, so the pose goes stale
    @Test
    public void everyCycleUpdatesThePinpointAndPublishesItsState() {
        PinpointDevice p = pinpoint();
        hw.moveTo(new Pose(10, 20, 0.5));
        p.readIfDue(0);
        p.readIfDue(1 * MS);
        assertEquals(2, hw.updateCalls);
        assertPose("sample", 10, 20, 0.5, p.latestSample().state().pose());
    }

    // If this fails: a sample is published without a timestamp, so age telemetry is wrong
    @Test
    public void sampleIsStampedAtReadTime() {
        PinpointDevice p = pinpoint();
        long before = System.nanoTime();
        p.readIfDue(0);
        assertTrue(p.latestSample().nanoTime() >= before);
    }

    // If this fails: one follower update can see two poses because state() changes without update()
    @Test
    public void stateOnlyChangesWhenUpdateLatches() {
        PinpointDevice p = pinpoint();
        hw.moveTo(new Pose(5, 5, 0));
        p.readIfDue(0);
        assertPose("before latch", 1, 2, 3, p.state().pose());
        p.update();
        assertPose("after latch", 5, 5, 0, p.state().pose());
    }

    // If this fails: setPose is not scheduled, reaches hardware from the loop thread, or the new pose is not visible at once
    @Test
    public void setPoseIsPendingAndVisibleAtOnceButNotWrittenYet() {
        PinpointDevice p = pinpoint();
        p.setPose(new Pose(7, 8, 0.9));
        assertPose("state", 7, 8, 0.9, p.state().pose());
        assertEquals(1, p.pendingChange(), 0);
        assertEquals(0, hw.setPoses.size());
    }

    // If this fails: the write sends the wrong pose or leaves the request pending after it was applied
    @Test
    public void writeSendsTheRequestedPoseThenGoesIdle() {
        PinpointDevice p = pinpoint();
        Pose target = new Pose(7, 8, 0.9);
        p.setPose(target);
        p.write();
        assertEquals(1, hw.setPoses.size());
        assertSame(target, hw.setPoses.get(0));
        assertEquals(0, p.pendingChange(), 0);
    }

    // If this fails: several pose requests between writes each cost a write, or an old request wins
    @Test
    public void writeAppliesOnlyTheNewestRequest() {
        PinpointDevice p = pinpoint();
        p.setPose(new Pose(1, 1, 1));
        Pose newest = new Pose(2, 2, 2);
        p.setPose(newest);
        p.write();
        assertEquals(1, hw.setPoses.size());
        assertSame(newest, hw.setPoses.get(0));
        assertEquals(0, p.pendingChange(), 0);
    }

    // If this fails: a stale pre-write reading overwrites the pose the user just set, so the robot jumps back
    @Test
    public void readingTakenBeforeThePoseWasAppliedDoesNotOverwriteIt() {
        PinpointDevice p = pinpoint();
        Pose target = new Pose(7, 8, 0.9);
        p.setPose(target);
        p.readIfDue(0); // the I/O thread reads before it has written
        hw.moveTo(new Pose(1, 2, 3));
        p.update();
        assertPose("kept requested pose", 7, 8, 0.9, p.state().pose());
    }

    // If this fails: after the pose is applied the follower never goes back to hardware readings
    @Test
    public void readingTakenAfterThePoseWasAppliedIsLatchedAgain() {
        PinpointDevice p = pinpoint();
        p.setPose(new Pose(7, 8, 0.9));
        p.write();
        hw.moveTo(new Pose(7.5, 8.5, 1.5)); // the robot moved after the write
        p.readIfDue(0);
        p.update();
        assertPose("hardware reading", 7.5, 8.5, 1.5, p.state().pose());
    }

    // If this fails: a null pose is stored and crashes later on the I/O thread
    @Test(expected = IllegalArgumentException.class)
    public void setPoseRejectsNull() {
        pinpoint().setPose(null);
    }

    // If this fails: reset() silently does nothing, or blocks the hardware link for 500 ms mid-match
    @Test(expected = UnsupportedOperationException.class)
    public void resetIsUnsupported() {
        pinpoint().reset();
    }
}
