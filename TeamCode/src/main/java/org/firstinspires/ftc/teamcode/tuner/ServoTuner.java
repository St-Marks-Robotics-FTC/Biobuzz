/** this OpMode provides several modes to test and tune servos **/

package org.firstinspires.ftc.teamcode.tuner;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsys.Flower;
import org.firstinspires.ftc.teamcode.subsys.launch.Transfer;

@TeleOp(name="ServoTuner", group="Tuner")
public class ServoTuner extends OpMode {

    private enum TuneMode { // order matters for display
        POLLEN_TRANSFER,
        NECTAR_TRANSFER,
        FLOWER,
        TURRET_RAW,
        TURRET_ANGLE,
        UNSELECTED
    }

    private TuneMode mode = TuneMode.UNSELECTED;
    private boolean isLocked = false;
    private double rightStickAmount;

    private Robot robot;
    private Timer loopTimer;

    private TelemetryManager telemetryM;
    private double JOG_AMOUNT = 0.01; // large adjustments should be made with the joystick anyways

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        loopTimer = new Timer();

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry(); // set up our Panels telemetry manager

        telemetryM.addLine("init complete");

        telemetryM.update(telemetry);
    }

    @Override
    public void init_loop() {
        TuneMode mode0 = TuneMode.values()[0];
        TuneMode mode1 = TuneMode.values()[1];
        TuneMode mode2 = TuneMode.values()[2];
        TuneMode mode3 = TuneMode.values()[3];
        TuneMode mode4 = TuneMode.values()[4];

        telemetryM.addLine("select your tuning mode using the gamepad:");
        // display servo test modes in order of TestMode enum
        telemetryM.addLine("(A): " + mode0);
        telemetryM.addLine("(B): " + mode1);
        telemetryM.addLine("(X): " + mode2);
        telemetryM.addLine("(Y): " + mode3);
        telemetryM.addLine("(start): " + mode4);

        if (gamepad1.aWasReleased()) { mode = mode0; }
        if (gamepad1.bWasReleased()) { mode = mode1; }
        if (gamepad1.xWasReleased()) { mode = mode2; }
        if (gamepad1.yWasReleased()) { mode = mode3; }
        if (gamepad1.startWasReleased()) { mode = mode4; }

        telemetryM.addLine("current testing mode is: " + mode);

        telemetryM.update(telemetry);
    }

    @Override
    public void loop() {
        loopTimer.reset();
        if (gamepad1.rightBumperWasPressed()) isLocked = !isLocked;

        if (!isLocked) {
            rightStickAmount = (gamepad1.right_stick_y + 1) / 2; // map from (-1)<->(1) to (0)<->(1)
        } else {
            // jog using d-pad
            if (gamepad1.dpadUpWasPressed()) rightStickAmount += JOG_AMOUNT;
            if (gamepad1.dpadDownWasPressed()) rightStickAmount -= JOG_AMOUNT;
            if (gamepad1.dpadLeftWasPressed()) rightStickAmount -= (JOG_AMOUNT / 2.0);
            if (gamepad1.dpadRightWasPressed()) rightStickAmount += (JOG_AMOUNT / 2.0);

            rightStickAmount = Range.clip(rightStickAmount, 0, 1); // make sure that it stays within acceptable range
        }

        telemetryM.addLine("current tuning mode is: " + mode);
        telemetryM.addLine("you may change the tuning mode by restarting this OpMode");
        telemetryM.addData("isLocked", isLocked);
        telemetryM.addLine("toggle isLocked with right bumper");

        telemetryM.addLine("use the right stick to tune servo position");
        telemetryM.addLine("use the d-pad to jog the position");

        switch (mode) {
            case POLLEN_TRANSFER:
                robot.pollenLaunch.transfer.setServoRaw(rightStickAmount);
                telemetryM.addData("pollen transfer pos", rightStickAmount);
                break;
            case NECTAR_TRANSFER:
                robot.nectarLaunch.transfer.setServoRaw(rightStickAmount);
                telemetryM.addData("nectar transfer pos", rightStickAmount);
                break;
            case FLOWER:
                robot.flower.setServoRaw(rightStickAmount);
                telemetryM.addData("flower pos", rightStickAmount);
                break;
            case TURRET_RAW:
                robot.pollenLaunch.turret.updateRawPos(rightStickAmount);
                telemetryM.addData("turret pos", rightStickAmount);
                break;
            case TURRET_ANGLE:
                double angle = Range.scale(rightStickAmount, 0.0, 1.0, Math.toRadians(-180), Math.toRadians(180));
                robot.pollenLaunch.turret.updateAngle(angle);
                telemetryM.addData("turret angle (degrees)", Math.toDegrees(angle));
                break;
            case UNSELECTED:
                throw new RuntimeException("make sure to select a tuning mode before starting!");
        }

        robot.scheduler.update(loopTimer.nanoseconds());

        telemetryM.update(telemetry);
    }

    @Override
    public void stop() {
        if (robot != null) robot.scheduler.forceUpdate(); // flush the last commands
    }
}
