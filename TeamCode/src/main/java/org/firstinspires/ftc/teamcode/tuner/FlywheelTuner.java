/** the purpose of OpMode is to test flywheel max speed and tune flywheel PIDF **/

package org.firstinspires.ftc.teamcode.tuner;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.io.core.IoThread;
import org.firstinspires.ftc.teamcode.io.core.ReadPeriod;
import org.firstinspires.ftc.teamcode.subsys.launch.Flywheel;

@TeleOp(name="FlywheelTuner", group="Tuner")
public class FlywheelTuner extends LinearOpMode {
    private enum TuneMode {
        NO_POWER,
        FULL_POWER,
        PIDF,
        CALIBRATION
    }

    private static final double MAX_SET_RPM = 6000;
    private static final double CALIBRATION_STEP = 0.1;
    private static final double CALIBRATION_SETTLE_MILLIS = 9000; // amount of time to wait for RPM to settle
    private boolean isPollen = true;

    @Override
    public void runOpMode() {
        IoThread io = new IoThread(hardwareMap);
        Robot robot = new Robot(io, false);
        Flywheel flywheelPollen = robot.pollenLaunch.flywheel; // tune the pollen launcher
        Flywheel flywheelNectar = robot.nectarLaunch.flywheel; // tune the pollen launcher
        flywheelPollen.readCurrent(ReadPeriod.everyCycle()); // tuning only: costs the I/O thread a Lynx command per cycle
        flywheelNectar.readCurrent(ReadPeriod.everyCycle()); // tuning only: costs the I/O thread a Lynx command per cycle
        io.start();

        TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry(); // set up our Panels telemetry manager

        TuneMode mode = TuneMode.NO_POWER;

        TuneMode mode0 = TuneMode.values()[0];
        TuneMode mode1 = TuneMode.values()[1];
        TuneMode mode2 = TuneMode.values()[2];
        TuneMode mode3 = TuneMode.values()[3];

        double calibrationPower = 0;
        Timer calibrationSettleTimer = new Timer();
        String calibrationString = "";

        waitForStart();
        try {
            while (opModeIsActive()) {
                io.awaitNewCycle();
                telemetryM.addLine("select your flywheel");
                telemetryM.addLine("(back): pollen");
                telemetryM.addLine("(start): nectar");

                telemetryM.addLine("select your tuning mode using the gamepad:");
                telemetryM.addLine("(A): " + mode0);
                telemetryM.addLine("(B): " + mode1);
                telemetryM.addLine("(X): " + mode2);
                telemetryM.addLine("(Y): " + mode3);

            if (gamepad1.aWasReleased()) { mode = mode0; }
            if (gamepad1.bWasReleased()) { mode = mode1; }
            if (gamepad1.xWasReleased()) { mode = mode2; }
            if (gamepad1.yWasReleased()) {
                // start calibration
                mode = mode3;
                calibrationSettleTimer.reset();
                calibrationPower = CALIBRATION_STEP;
                calibrationString = "";
            }

            if (gamepad1.backWasPressed()) isPollen = true;
            if (gamepad1.startWasPressed()) isPollen = false;

            telemetryM.addLine("");
            telemetryM.addLine("current flywheel: " + (isPollen ? "pollen" : "nectar"));
            telemetryM.addLine("current testing mode is: " + mode);

            Flywheel flywheel = isPollen ? flywheelPollen : flywheelNectar;

            switch (mode) {
                case NO_POWER:
                    flywheel.powerUpdate(0.0); // apply no power
                    break;
                case FULL_POWER:
                    flywheel.powerUpdate(1.0);
                    break;
                case PIDF:
                    double desiredFlywheelRPM = (MAX_SET_RPM * gamepad1.right_trigger);

                    flywheel.update(desiredFlywheelRPM, robot.getExpansionHubVoltage());

                    telemetryM.addData("desired flywheel RPM", desiredFlywheelRPM);
                    telemetryM.addData("desired flywheel TPS", flywheel.RPMToTPS(desiredFlywheelRPM));
                    break;
                case CALIBRATION:
                    if (calibrationPower <= 1.0) {
                        flywheel.powerUpdate(calibrationPower);

                        if (calibrationSettleTimer.milliseconds() > CALIBRATION_SETTLE_MILLIS) {
                            // next step
                            calibrationString = calibrationString + flywheel.getRPM() + ", " + calibrationPower + "\n";
                            calibrationPower += CALIBRATION_STEP;
                            calibrationSettleTimer.reset();
                        }
                    } else {
                        // end calibration
                        flywheel.powerUpdate(0);
                    }

                    telemetryM.addLine("calibration info (RPM, power):");
                    telemetryM.addLine(calibrationString);

                    break;

            }

                telemetryM.addData("flywheel RPM", flywheel.getRPM());
                telemetryM.addData("flywheel power", flywheel.getPower());
                telemetryM.addData("flywheel current", flywheel.getCurrent());
                telemetryM.addData("I/O cycle (ms)", io.lastCycleMillis());

                telemetryM.update(telemetry); // update our telemetry
            }
        } finally {
            io.stop();
        }
    }
}
