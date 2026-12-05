package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.io.core.IoHarness;
import org.firstinspires.ftc.teamcode.subsys.Field;
import org.firstinspires.ftc.teamcode.subsys.Flower;
import org.firstinspires.ftc.teamcode.subsys.Prescience;
import org.firstinspires.ftc.teamcode.subsys.launch.Flywheel;
import org.firstinspires.ftc.teamcode.subsys.launch.Turret;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class RobotTest {
    private final Statics saved = Statics.snapshot(Flywheel.class, Prescience.class, Flower.class);
    private final IoHarness h = new IoHarness();
    private Robot robot;

    @Before
    public void quietTunables() {
        Flywheel.FLYWHEEL_kP = 0;
        Flywheel.FLYWHEEL_kS = 0.1;
        Flywheel.FLYWHEEL_kV = 0.001;
    }

    @After
    public void restoreTunables() { saved.restore(); }

    private void buildRobotWithBatteryAt(double volts) {
        robot = new Robot(h.io);
        h.hub("Expansion Hub 2").volts = volts;
        h.cycle();
    }

    // If this fails: the battery voltage the flywheels compensate with is not the Expansion Hub's reading
    @Test
    public void expansionHubVoltageIsTheHubsReading() {
        buildRobotWithBatteryAt(11.25);
        assertEquals(11.25, robot.getExpansionHubVoltage(), 0);
    }

    // If this fails: auto shoot sends pollen and nectar the wrong RPMs, or ignores the battery voltage
    @Test
    public void autoShootSpinsEachFlywheelToItsOwnRpmCompensatedForTheBattery() {
        buildRobotWithBatteryAt(Prescience.CALIBRATION_VOLTAGE / 2);
        robot.updateAutoShoot(new Field.ScoringData(true, 50, 0, 0, 600, 300));
        h.cycle();
        assertEquals(0.76, h.motor("pollenFlywheelMotor").power, 1e-9);  // 600 rpm = 280 tps: (0.1 + 0.28) * 2
        assertEquals(0.48, h.motor("nectarFlywheelMotor").power, 1e-9);  // 300 rpm = 140 tps: (0.1 + 0.14) * 2
    }

    // If this fails: auto shoot does not aim the pollen turret
    @Test
    public void autoShootAimsThePollenTurret() {
        buildRobotWithBatteryAt(Prescience.CALIBRATION_VOLTAGE);
        robot.updateAutoShoot(new Field.ScoringData(true, 50, 0, 0, 0, 0));
        h.cycle();
        assertEquals((Turret.SERVO_MAX_LEFT + Turret.SERVO_MAX_RIGHT) / 2, h.servo("turretServo").position, 1e-9);
    }

    // If this fails: the flower shake never advances because auto shoot does not call flower.update()
    @Test
    public void autoShootAdvancesTheFlowerShake() {
        buildRobotWithBatteryAt(Prescience.CALIBRATION_VOLTAGE);
        Flower.SHAKE_MILLIS = -1;
        robot.flower.startShake();
        robot.updateAutoShoot(new Field.ScoringData(true, 50, 0, 0, 0, 0));
        h.cycle();
        assertEquals(Flower.POS_DOWN, h.servo("flowerServo").position, 1e-9);
    }
}
