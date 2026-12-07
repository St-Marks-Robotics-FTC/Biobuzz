/** this is our mega-class that holds all robot functions that are shared between auto and teleop **/

package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.io.devices.HubDevice;
import org.firstinspires.ftc.teamcode.io.core.IoThread;
import org.firstinspires.ftc.teamcode.io.core.ReadPeriod;
import org.firstinspires.ftc.teamcode.subsys.Field;
import org.firstinspires.ftc.teamcode.subsys.Flower;
import org.firstinspires.ftc.teamcode.subsys.Light;
import org.firstinspires.ftc.teamcode.subsys.launch.LaunchNectar;
import org.firstinspires.ftc.teamcode.subsys.launch.Turret;
import org.firstinspires.ftc.teamcode.subsys.launch.LaunchPollen;

public class Robot {
    private static final long VOLTAGE_READ_PERIOD_MS = 100; // battery voltage moves slowly; each read costs a Lynx command

    private final HubDevice expansionHub;

    public LaunchPollen pollenLaunch;
    public LaunchNectar nectarLaunch;
    public Light light;

    public Flower flower;

    /** builds every subsystem's devices on {@code io}; call before {@code io.start()} **/
    public Robot(IoThread io, boolean isBlueTeam) {
        expansionHub = new HubDevice(io, "Expansion Hub 2", ReadPeriod.millis(VOLTAGE_READ_PERIOD_MS)); // I believe this starts at 2

        pollenLaunch = new LaunchPollen(io);
        nectarLaunch = new LaunchNectar(io, isBlueTeam);

        flower = new Flower(io);
        light = new Light(io);
    }

    public void updateAutoShoot(Field.ScoringData scoringData) {
        double voltage = getExpansionHubVoltage();

        pollenLaunch.update(scoringData, voltage);
        nectarLaunch.update(scoringData, voltage);

        flower.update();
    }

    /** Teleop power save: turns both intakes off when holding 4+ balls. Never acts while either launcher is shooting, since the shot needs intake on. */
    public void updateIntakeOP() {
        if (pollenLaunch.isLaunching() || nectarLaunch.isLaunching()) return;
        if (pollenLaunch.intake.ballCount() + nectarLaunch.intake.ballCount() >= 4) {
            pollenLaunch.intake.off();
            nectarLaunch.intake.off();
        }
    }

    /** newest battery voltage read by the I/O thread (at most 100 ms old) **/
    public double getExpansionHubVoltage() {
        return expansionHub.inputVoltage().value();
    }
}
