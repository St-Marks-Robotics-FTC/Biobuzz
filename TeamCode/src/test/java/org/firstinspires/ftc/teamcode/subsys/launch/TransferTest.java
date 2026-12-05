package org.firstinspires.ftc.teamcode.subsys.launch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.core.IoHarness;
import org.firstinspires.ftc.teamcode.testutil.Statics;
import org.junit.After;
import org.junit.Test;

public class TransferTest {
    private final Statics saved = Statics.snapshot(Transfer.class);
    private final IoHarness h = new IoHarness();

    @After
    public void restoreTunables() { saved.restore(); }

    private double positionAfterCycle(String servoName) {
        h.cycle();
        return h.servo(servoName).position;
    }

    // If this fails: the transfer starts open, so balls fall through during init
    @Test
    public void startsClosedAndWritesClosedOnTheFirstCycle() {
        Transfer pollen = new Transfer(h.io, true);
        assertFalse(pollen.isOpen());
        assertEquals(Transfer.POLLEN_POS_CLOSED, positionAfterCycle("pollenTransferServo"), 0);
    }

    // If this fails: open/close send the wrong position for pollen or do not update isOpen
    @Test
    public void pollenOpenAndCloseMoveTheServoAndTrackState() {
        Transfer pollen = new Transfer(h.io, true);
        h.cycle();
        pollen.open();
        assertTrue(pollen.isOpen());
        assertEquals(Transfer.POLLEN_POS_OPEN, positionAfterCycle("pollenTransferServo"), 0);
        pollen.close();
        assertFalse(pollen.isOpen());
        assertEquals(Transfer.POLLEN_POS_CLOSED, positionAfterCycle("pollenTransferServo"), 0);
    }

    // If this fails: the nectar transfer uses the pollen servo name or the pollen positions
    @Test
    public void nectarUsesItsOwnServoAndPositions() {
        Transfer nectar = new Transfer(h.io, false);
        assertEquals(Transfer.NECTAR_POS_CLOSED, positionAfterCycle("nectarTransferServo"), 0);
        nectar.open();
        assertEquals(Transfer.NECTAR_POS_OPEN, positionAfterCycle("nectarTransferServo"), 0);
    }

    // If this fails: toggle does not alternate between open and closed
    @Test
    public void toggleAlternates() {
        Transfer pollen = new Transfer(h.io, true);
        pollen.toggle();
        assertTrue(pollen.isOpen());
        pollen.toggle();
        assertFalse(pollen.isOpen());
    }

    // If this fails: the open position is read once at construction, so live tuning does nothing
    @Test
    public void openPositionIsReadWhenOpening() {
        Transfer pollen = new Transfer(h.io, true);
        Transfer.POLLEN_POS_OPEN = 0.7;
        pollen.open();
        assertEquals(0.7, positionAfterCycle("pollenTransferServo"), 0);
    }

    // If this fails: tuners cannot set the servo directly
    @Test
    public void setServoRawSendsThePosition() {
        Transfer pollen = new Transfer(h.io, true);
        pollen.setServoRaw(0.33);
        assertEquals(0.33, positionAfterCycle("pollenTransferServo"), 0);
    }
}
