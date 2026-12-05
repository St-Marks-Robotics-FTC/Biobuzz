package org.firstinspires.ftc.teamcode.subsys;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Test;

public class PrescienceTest {
    private static final double EPS = 1e-9;
    private final Statics saved = Statics.snapshot(Prescience.class);

    @After
    public void restoreTunables() { saved.restore(); }

    // If this fails: the feedforward or proportional term is wrong (a swapped kS/kV, a dropped error sign)
    @Test
    public void outputIsFeedforwardPlusProportionalAtCalibrationVoltage() {
        Prescience p = new Prescience(0.5, 0.1, 0.01);
        // ff = 0.1 + 0.01 * 100 = 1.1, p = (100 - 60) * 0.5 = 20
        assertEquals(21.1, p.calc(100, 60, Prescience.CALIBRATION_VOLTAGE), EPS);
    }

    // If this fails: a sagging battery is not compensated, so the flywheel runs slow late in a match
    @Test
    public void lowerVoltageScalesOutputUpInProportion() {
        Prescience p = new Prescience(0, 0.1, 0.01);
        double atCalibration = p.calc(100, 100, Prescience.CALIBRATION_VOLTAGE);
        assertEquals(atCalibration * 2, p.calc(100, 100, Prescience.CALIBRATION_VOLTAGE / 2), EPS);
    }

    // If this fails: being above the target does not push the output down (error sign is wrong)
    @Test
    public void overshootReducesOutputBelowFeedforward() {
        Prescience p = new Prescience(0.5, 0, 0.01);
        assertEquals(1.0 + (100 - 140) * 0.5, p.calc(100, 140, Prescience.CALIBRATION_VOLTAGE), EPS);
    }

    // If this fails: retuned terms are ignored, so live tuning has no effect
    @Test
    public void updateTermsReplacesAllThreeTerms() {
        Prescience p = new Prescience(1, 1, 1);
        p.updateTerms(0.5, 0.1, 0.01);
        assertEquals(21.1, p.calc(100, 60, Prescience.CALIBRATION_VOLTAGE), EPS);
    }

    // If this fails: the compensation uses a stale calibration voltage instead of the tunable
    @Test
    public void calibrationVoltageIsReadEveryCall() {
        Prescience p = new Prescience(0, 1, 0);
        Prescience.CALIBRATION_VOLTAGE = 10;
        assertEquals(1, p.calc(0, 0, 10), EPS);
        assertEquals(2, p.calc(0, 0, 5), EPS);
    }

    // If this fails: a zero, negative or NaN voltage yields infinite/NaN power that clips to full power
    @Test
    public void nonPositiveVoltageIsRejected() {
        Prescience p = new Prescience(0, 1, 0);
        for (double bad : new double[]{0, -1, Double.NaN}) {
            try {
                p.calc(100, 0, bad);
                org.junit.Assert.fail("accepted voltage " + bad);
            } catch (IllegalArgumentException expected) {
                // rejected as required
            }
        }
    }
}
