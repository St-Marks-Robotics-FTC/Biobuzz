/** shows what the proximity sensors and the REV Color Sensor V3 read, to pick thresholds and check wiring **/

package org.firstinspires.ftc.teamcode.tuner;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.teamcode.Robot;

@Configurable
@TeleOp(name="SensorTuner", group="Tuner")
public class SensorTuner extends LinearOpMode {

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        waitForStart();

        while (opModeIsActive()) {
            telemetryM.addData("pollenSensor0", robot.pollenLaunch.intake.sensor0.objectDetected());
            telemetryM.addData("pollenSensor1", robot.pollenLaunch.intake.sensor1.objectDetected());
            telemetryM.addData("pollenSensor2", robot.pollenLaunch.intake.sensor2.objectDetected());
            telemetryM.addData("pollenSensor3", robot.pollenLaunch.intake.sensor3.objectDetected());

            telemetryM.addData("nectarSensor0", robot.nectarLaunch.intake.sensor0.objectDetected());
            telemetryM.addData("nectarSensor1", robot.nectarLaunch.intake.sensor1.objectDetected());
            telemetryM.addData("nectarSensor2", robot.nectarLaunch.intake.sensor2.objectDetected());

            NormalizedRGBA color = robot.nectarLaunch.intake.colorSensor.getNormalizedColors();
            telemetryM.addData("red", color.red);
            telemetryM.addData("green", color.green);
            telemetryM.addData("blue", color.blue);
            telemetryM.addData("alpha", color.alpha);
            telemetryM.update(telemetry);
        }
    }
}
