package org.firstinspires.ftc.teamcode.testutil;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.steps.AutoContext;
import org.firstinspires.ftc.teamcode.auto.steps.RobotSteps;
import org.firstinspires.ftc.teamcode.io.core.IoHarness;
import org.firstinspires.ftc.teamcode.subsys.Vision;

/** A Robot, follower and camera on fake hardware, wired into an {@link AutoContext} and {@link RobotSteps}; one I/O cycle already run. */
public final class StepsRig {
    public final IoHarness h = new IoHarness();
    public final FakeFollower follower = FakeFollower.create();
    public final FakeLimelight camera = FakeLimelight.create();
    public final Robot robot = new Robot(h.io);
    public final AutoContext ctx;
    public final RobotSteps steps;

    public StepsRig() {
        FakeHardwareMap hw = FakeHardwareMap.create();
        hw.register("limelight", camera);
        ctx = new AutoContext(robot, follower, new Vision(hw, true));
        steps = new RobotSteps(ctx);
        h.cycle();
    }
}
