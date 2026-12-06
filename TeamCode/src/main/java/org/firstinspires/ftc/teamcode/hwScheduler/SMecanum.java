/** hardware-scheduled Pedro mecanum drivetrain **/

package org.firstinspires.ftc.teamcode.hwScheduler;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.HashMap;
import java.util.Map;

/**
 * Pedro drivetrain whose four motor writes go through the {@link HWScheduler}.
 *
 * <p>Wraps Pedro's own {@link Mecanum} (wheel mixing, normalization, brake modes and its {@code powerThreshold}
 * all come from the same {@link MecanumConfig}). {@link #drive} and {@link #stop} only record the newest command;
 * the scheduler sends it. Max staleness is 0, so with soft scheduling on a changed command is written on the
 * next scheduler update even if the loop is over budget.
 */
public class SMecanum extends Device implements Drivetrain {
    public static final String NAME = "drivetrain";
    private static final double PRIORITY_MULTIPLIER = 1;

    /** newest thing the follower asked the wheels to do. Immutable. */
    private static final class Command {
        final boolean isStop;
        final DrivePowers powers; // zero for stop
        final boolean brake;

        Command(boolean isStop, DrivePowers powers, boolean brake) {
            this.isStop = isStop;
            this.powers = powers;
            this.brake = brake;
        }
    }

    private final Mecanum mecanum;
    private final boolean manualBrakeMode;

    private Command command; // newest command
    private Command written; // what the motors last received

    /** builds Pedro's Mecanum, which sets motor directions and FLOAT; that state counts as written */
    public SMecanum(HardwareMap hw, MecanumConfig config) {
        super(NAME, PRIORITY_MULTIPLIER);

        estimatedUpdateLength = 8 * 1000000; // four motor powers, one Lynx command each
        setMaxStaleness(0);

        mecanum = new Mecanum(hw, config);
        manualBrakeMode = config.manualBrakeMode.get();
        command = new Command(true, DrivePowers.zero(), false); // what the Mecanum constructor left the motors at
        written = command;
    }

    @Override
    public void drive(DrivePowers powers, boolean useBrakeMode) {
        if (powers == null) throw new IllegalArgumentException("drive powers are null");
        command = new Command(false, powers, useBrakeMode);
    }

    @Override
    public void stop() {
        stop(manualBrakeMode);
    }

    @Override
    public void stop(boolean useBrakeMode) {
        command = new Command(true, DrivePowers.zero(), useBrakeMode);
    }

    /** pure wheel-power math on Pedro's Mecanum (verified against revhub 3.0.2: reads only its arguments) */
    @Override
    public double maxScaling(DrivePowers current, DrivePowers next) {
        return mecanum.maxScaling(current, next);
    }

    /** pure math on Pedro's Mecanum (verified against revhub 3.0.2: reads only its arguments) */
    @Override
    public double interpolateVelocity(double forward, double strafe, double angle) {
        return mecanum.interpolateVelocity(forward, strafe, angle);
    }

    /** the newest command, not what the motors received */
    @Override
    public Map<String, Object> debug() {
        Map<String, Object> out = new HashMap<>();
        out.put("stop", command.isStop);
        out.put("brake", command.brake);
        out.put("forward", command.powers.forward());
        out.put("strafe", command.powers.strafe());
        out.put("turn", command.powers.turn());
        return out;
    }

    @Override
    protected double getChange() {
        if (command == written) return 0;
        if (command.isStop != written.isStop || command.brake != written.brake) return 1;
        double change = Math.max(Math.abs(command.powers.forward() - written.powers.forward()),
                Math.max(Math.abs(command.powers.strafe() - written.powers.strafe()),
                        Math.abs(command.powers.turn() - written.powers.turn())));
        return Math.min(1, change / 2); // each axis spans [-1, 1]; halve so a full reversal scores 1
    }

    @Override
    protected void write() {
        Command newest = command;
        if (newest.isStop) mecanum.stop(newest.brake);
        else mecanum.drive(newest.powers, newest.brake);
        written = newest;
    }
}
