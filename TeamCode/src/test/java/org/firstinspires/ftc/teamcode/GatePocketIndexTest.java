package org.firstinspires.ftc.teamcode;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.vision.GatePocketVision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

public class GatePocketIndexTest {
    private static GatePocketVision.Reading sample(double phase, long time) {
        return new GatePocketVision.Reading(-1, 0, .02, time, 0, phase);
    }

    @Test
    public void wrapsInBothDirectionsAndWaitsForNewSettledFrame() {
        for (int direction : new int[]{-1, 1}) {
            GatePocketIndex index = new GatePocketIndex();
            int origin = direction > 0 ? 300 : 60;
            int target = 360 - origin;
            boolean up = direction > 0;
            assertTrue(direction * index.update(up, !up, sample(origin, 1), 1) > 0);
            for (int i = 1; i <= 16; i++) {
                long t = i * 100_000_000L;
                double phase = (origin + direction * 7 * i + 360) % 360;
                assertTrue(direction * index.update(up, !up, sample(phase, t), t) > 0);
            }
            assertEquals(0, index.update(up, !up, sample(target, 1_700_000_000), 1_700_000_000), 0);
            assertEquals(0, index.update(up, !up, sample(target, 1_900_000_000), 1_940_000_000), 0);
            assertTrue(index.status().startsWith("Verifying"));
            assertEquals(0, index.update(up, !up, sample(target, 1_950_000_000), 1_950_000_000), 0);
            assertEquals("Settled error 0.0 deg", index.status());
            assertEquals(0, index.update(up, !up, sample(target, 1_960_000_000), 1_960_000_000), 0);
        }
    }

    @Test
    public void angleControlsMotionBetweenPocketsAndPredictionCutsPowerEarly() {
        GatePocketIndex index = new GatePocketIndex();
        for (int i = 0; i <= 15; i++) {
            long t = 1 + 100_000_000L * i;
            assertEquals(.16, index.update(i == 0, false, sample(169 + 7 * i, t), t + 50_000_000), 0);
        }
        assertEquals(0, index.update(false, false, sample(281, 1_600_000_001), 1_650_000_001), 0);
        assertTrue(index.status().startsWith("Verifying"));
        assertEquals(0, index.update(false, false, sample(290, 1_900_000_001), 1_950_000_001), 0);
        assertEquals("Settled error 1.0 deg", index.status());
    }

    @Test
    public void oldPocketMatchWithoutAngleUsesManualAndStopsOnRelease() {
        GatePocketIndex index = new GatePocketIndex();
        GatePocketVision.Reading old = new GatePocketVision.Reading(1, 1, .01, 1, 0);
        assertEquals(BiobuzzMechanisms.GATE_POWER, index.update(true, false, old, 1), 0);
        assertEquals(0, index.update(false, false, sample(240, 2), 2), 0);
    }

    @Test
    public void staleDuringMotionStopsAndNextPressIsManual() {
        GatePocketIndex index = new GatePocketIndex();
        assertTrue(index.update(true, false, sample(0, 1), 1) > 0);
        assertEquals(0, index.update(true, false, sample(0, 1), 300_000_000), 0);
        assertEquals(0, index.update(false, false, null, 310_000_000), 0);
        assertEquals(BiobuzzMechanisms.GATE_POWER,
                index.update(true, false, sample(1, 320_000_000), 320_000_000), 0);
        assertEquals(0, index.update(false, false, sample(1, 330_000_000), 330_000_000), 0);
    }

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
