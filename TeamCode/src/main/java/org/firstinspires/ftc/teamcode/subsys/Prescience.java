package org.firstinspires.ftc.teamcode.subsys;

/** like PIDF, but better **/
public class Prescience {
    /** configurables **/

    public static double CALIBRATION_VOLTAGE = 12.4; // voltage that prescience was tuned at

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

    /**
     * @param voltage battery voltage in volts, used to scale the output toward {@link #CALIBRATION_VOLTAGE}
     * @throws IllegalArgumentException if voltage is not positive (the compensation would be infinite or NaN)
     */
    public double calc(double target, double current, double voltage) {
        if (!(voltage > 0)) throw new IllegalArgumentException("battery voltage must be positive, got " + voltage);
        double voltageCompensation = CALIBRATION_VOLTAGE / voltage;

        // calculate feedforward based off of friction variables
        double feedforward = kS + kV * target;

        // calculate proportional based off distance
        double proportional = (target - current) * kP;

        // bring it all together
        return (feedforward + proportional) * voltageCompensation;
    }
}
