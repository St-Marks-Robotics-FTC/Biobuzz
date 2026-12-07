/** shows what a REV Color Sensor V3 reads through the I/O thread, to pick thresholds and check wiring **/

package org.firstinspires.ftc.teamcode.tuner;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.io.devices.ColorSensorDevice;
import org.firstinspires.ftc.teamcode.io.core.IoThread;

@Configurable
@TeleOp(name="SensorTuner", group="Tuner")
public class SensorTuner extends LinearOpMode {

    @Override
    public void runOpMode() {
        IoThread io = new IoThread(hardwareMap);
        Robot robot = new Robot(io, false);
        io.start();
        TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        try {
            waitForStart();

            while (opModeIsActive()) {
                io.awaitNewCycle();

                telemetryM.addData("pollenSensor0", robot.pollenLaunch.intake.sensor0.detection().objectDetected());
                telemetryM.addData("pollenSensor1", robot.pollenLaunch.intake.sensor1.detection().objectDetected());
                telemetryM.addData("pollenSensor2", robot.pollenLaunch.intake.sensor2.detection().objectDetected());
                telemetryM.addData("pollenSensor3", robot.pollenLaunch.intake.sensor3.detection().objectDetected());

                telemetryM.addData("nectarSensor0", robot.nectarLaunch.intake.sensor0.detection().objectDetected());
                telemetryM.addData("nectarSensor1", robot.nectarLaunch.intake.sensor1.detection().objectDetected());
                telemetryM.addData("nectarSensor2", robot.nectarLaunch.intake.sensor2.detection().objectDetected());

                ColorSensorDevice.ColorReading color = robot.nectarLaunch.intake.colorSensor.color();
                telemetryM.addData("red", color.red());
                telemetryM.addData("green", color.green());
                telemetryM.addData("blue", color.blue());
                telemetryM.addData("alpha", color.alpha());
                //telemetryM.addData("distance (mm)", robot.nectarLaunch.intake.colorSensor.distanceMm() .value());
                telemetryM.addData("I/O cycle (ms)", io.lastCycleMillis());
                telemetryM.update(telemetry);
            }
        } finally {
            io.stop();
        }
    }
}
