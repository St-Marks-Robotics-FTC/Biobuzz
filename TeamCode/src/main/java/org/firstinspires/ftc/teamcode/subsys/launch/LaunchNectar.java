package org.firstinspires.ftc.teamcode.subsys.launch;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.utils.Timer;

import org.firstinspires.ftc.teamcode.io.core.IoThread;
import org.firstinspires.ftc.teamcode.subsys.Field;

@Configurable
public class LaunchNectar {
    /** configurables **/

    public static double INTAKE_STOP_TIME = 80; // time to wait for intake to stop before opening transfer
    public static double TRANSFER_OPENING_TIME = 75;
    public static double SHOOTING_TIME = 700;

    /** end configurables **/

    private enum LaunchState {
        DISABLED, // no commands apply
        LOCKED,
        START_LAUNCH,
        STOPPING_INTAKE,
        OPENING_TRANSFER,
        SHOOTING
    }

    private LaunchState launchState = LaunchState.DISABLED; // start disabled to save power

    private final Timer launchTimer;

    public Flywheel flywheel;
    public IntakeNectar intake;
    public Transfer transfer;

    public LaunchNectar(IoThread io, boolean isBlueTeam) {
        flywheel = new Flywheel(io, false);
        intake = new IntakeNectar(io, isBlueTeam);
        transfer = new Transfer(io, false);

        launchTimer = new Timer();
    }

    public void startLaunch() {
        launchState = LaunchState.START_LAUNCH;
    }

    public void update(Field.ScoringData scoringData, double voltage) {
        updateLaunch();
        if (launchState != LaunchState.DISABLED) {
            flywheel.update(scoringData.nectarIdealRPM(), voltage);
        } else {
            flywheel.update(0, 12);
        }
    }

    public void updateLaunch() {
        switch (launchState) {
            case DISABLED:
                // save power
                intake.off();
                transfer.close();
                break;
            case LOCKED:
                // do nothing
                break;
            case START_LAUNCH:
                launchTimer.reset();
                intake.off();
                launchState = LaunchState.STOPPING_INTAKE;
            case STOPPING_INTAKE:
                if (launchTimer.milliseconds() >= INTAKE_STOP_TIME) {
                    // we've waited for intake to slow down so we can now open transfer without killing the servo
                    transfer.open();
                    launchState = LaunchState.OPENING_TRANSFER;
                    launchTimer.reset();
                }
                break;
            case OPENING_TRANSFER:
                if (launchTimer.milliseconds() >= TRANSFER_OPENING_TIME) {
                    // we've waited for transfer to open so we can now start our intake at launching power
                    intake.forwardShooting();
                    launchState = LaunchState.SHOOTING;
                    launchTimer.reset();
                }
                break;
            case SHOOTING:
                if (launchTimer.milliseconds() >= SHOOTING_TIME) {
                    // we've waited for all the balls to come through
                    stopLaunch();
                }
                break;
        }

        intake.update(isLaunching());
    }

    public void stopLaunch() {
        intake.forward();
        transfer.close();
        launchState = LaunchState.LOCKED;
    }

    public boolean isLaunching() {
        return launchState != LaunchState.LOCKED && launchState != LaunchState.DISABLED;
    }

    public boolean isDisabled() {
        return launchState == LaunchState.DISABLED;
    }

    public void disable() {
        launchState = LaunchState.DISABLED;
    }

    public void enable() {
        // prepare to shoot
        launchState = LaunchState.LOCKED;
        intake.forward();
    }
}
