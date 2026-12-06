package org.firstinspires.ftc.teamcode.subsys;

import com.bylazar.configurables.annotations.Configurable;

/** like PIDF, but better **/

@Configurable
public class Prescience {
    /** configurables **/

    public static double CALIBRATION_VOLTAGE = 12.72; // voltage that prescience was tuned at
    public static boolean USE_VOLTAGE_COMPENSATION = false;

    /** end configurables **/

    private double kP; // normal proportional term
    private double kS; // static friction
    private double kV; // dynamic friction

    public Prescience(double kP, double kS, double kV) {
        this.kP = kP;
        this.kS = kS;
        this.kV = kV;
    }

    public void updateTerms(double kP, double kS, double kV) {
        this.kP = kP;
        this.kS = kS;
        this.kV = kV;
    }

    public double calc(double target, double current, double voltage) {
        double voltageCompensation;
        if (USE_VOLTAGE_COMPENSATION) {
            voltageCompensation = CALIBRATION_VOLTAGE / voltage;
        } else {
            voltageCompensation = 1.0;
        }

        // calculate feedforward based off of friction variables
        double feedforward = kS + kV * target;

        // calculate proportional based off distance
        double proportional = (target - current) * kP;

        // bring it all together
        return (feedforward + proportional) * voltageCompensation;
    }
}
