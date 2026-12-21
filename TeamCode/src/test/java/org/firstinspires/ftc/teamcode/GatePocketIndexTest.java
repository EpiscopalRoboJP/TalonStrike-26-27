package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class GatePocketIndexTest {
    @Test
    public void missingCameraUsesHoldToMoveInBothDirections() {
        GatePocketIndex index = new GatePocketIndex();
        assertEquals(BiobuzzMechanisms.GATE_POWER, index.update(true, false, null, 1), 0);
        assertEquals(BiobuzzMechanisms.GATE_POWER, index.update(true, false, null, 2), 0);
        assertEquals(0, index.update(false, false, null, 3), 0);
        assertEquals(-BiobuzzMechanisms.GATE_POWER, index.update(false, true, null, 4), 0);
        assertEquals(0, index.update(true, true, null, 5), 0);
        assertEquals(0, index.update(false, true, null, 6), 0);
        assertEquals(0, index.update(false, false, null, 7), 0);
        assertEquals(-BiobuzzMechanisms.GATE_POWER, index.update(false, true, null, 8), 0);
    }

    @Test
    public void buttonHeldBeforeStartDoesNotPowerGate() {
        GatePocketIndex index = new GatePocketIndex();
        index.rememberButtons(true, false);
        assertEquals(0, index.update(true, false, null, 1), 0);
    }
}
