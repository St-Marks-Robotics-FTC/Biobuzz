/** this is our mega-class that holds all robot functions that are shared between auto and teleop **/

package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.hwScheduler.HWScheduler;
import org.firstinspires.ftc.teamcode.subsys.Field;
import org.firstinspires.ftc.teamcode.subsys.Flower;
import org.firstinspires.ftc.teamcode.subsys.Light;
import org.firstinspires.ftc.teamcode.subsys.launch.LaunchNectar;
import org.firstinspires.ftc.teamcode.subsys.launch.LaunchPollen;

public class Robot {
    private static final long VOLTAGE_READ_PERIOD_NANOS = 100_000_000L; // battery voltage moves slowly; each read costs a Lynx command

    private final LynxModule expansionHub;
    private double lastVoltage;
    private long lastVoltageReadNanos;

    public final HWScheduler scheduler; // every hardware write goes through this; call update() once per loop

    public LaunchPollen pollenLaunch;
    public LaunchNectar nectarLaunch;
    public Light light;

    public Flower flower;

    /**
     * Builds every subsystem's devices on {@link #scheduler} and writes their init positions right away.
     * Devices added to {@link #scheduler} afterwards (the drivetrain) are not part of that first write.
     */
    public Robot(HardwareMap hw) {
        for (LynxModule hub : hw.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        expansionHub = hw.get(LynxModule.class, "Expansion Hub 2"); // I believe this starts at 2

        scheduler = new HWScheduler(hw); // subsystems register their devices with this

        pollenLaunch = new LaunchPollen(scheduler);
        nectarLaunch = new LaunchNectar(scheduler);

        flower = new Flower(scheduler);
        light = new Light(scheduler);

        scheduler.forceUpdate(); // servos move to their init positions now, not whenever the loop first has time
    }

    public void updateAutoShoot(Field.ScoringData scoringData) {
        double voltage = getExpansionHubVoltage();

        pollenLaunch.update(scoringData, voltage);
        nectarLaunch.update(scoringData, voltage);

        flower.update();
    }

    /** expansion hub battery voltage, re-read at most every 100 ms **/
    public double getExpansionHubVoltage() {
        long now = System.nanoTime();
        if (lastVoltageReadNanos == 0 || now - lastVoltageReadNanos >= VOLTAGE_READ_PERIOD_NANOS) {
            lastVoltage = expansionHub.getInputVoltage(VoltageUnit.VOLTS);
            lastVoltageReadNanos = now;
        }
        return lastVoltage;
    }
}
