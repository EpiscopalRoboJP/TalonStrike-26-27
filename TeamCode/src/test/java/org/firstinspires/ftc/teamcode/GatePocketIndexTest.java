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
    public void automaticIndexNeverJogsOnMissingPhase() {
        GatePocketIndex index = new GatePocketIndex();
        assertEquals(0, index.updateAutomatic(true, null, 1), 0);
        assertEquals(GatePocketIndex.State.VISION_LOST, index.state());
        assertTrue(index.updateAutomatic(true, sample(0, 2), 2) > 0);
        assertEquals(GatePocketIndex.State.MOVING, index.state());
        assertEquals(0, index.updateAutomatic(false, sample(0, 2), 300_000_000), 0);
        assertEquals(GatePocketIndex.State.VISION_LOST, index.state());
    }

    @Test
    public void automaticIndexOnlyConfirmsAfterSettling() {
        GatePocketIndex index = new GatePocketIndex();
        for (int i = 0; i <= 16; i++) {
            long now = 1 + i * 100_000_000L;
            assertTrue(index.updateAutomatic(i == 0, sample(i * 7, now), now) > 0);
        }
        assertEquals(0, index.updateAutomatic(false, sample(120, 1_700_000_001), 1_700_000_001), 0);
        assertEquals(GatePocketIndex.State.SETTLING, index.state());
        assertEquals(0, index.updateAutomatic(false, sample(120, 1_950_000_001), 1_950_000_001), 0);
        assertEquals(GatePocketIndex.State.COMPLETE, index.state());
    }

    @Test
    public void fixedTargetsIgnorePreviousStopErrors() {
        for (int stop = 0; stop < 360; stop += 120) {
            for (double miss : new double[]{-9, -3.2, 0, 2.5, 9}) {
                double angle = (stop + miss + 360) % 360;
                assertEquals((stop + 120) % 360, GatePocketIndex.targetFor(angle, 1));
                assertEquals((stop + 240) % 360, GatePocketIndex.targetFor(angle, -1));
            }
        }
        assertEquals(240, GatePocketIndex.targetFor(169, 1));
        assertEquals(120, GatePocketIndex.targetFor(169, -1));
    }

    @Test
    public void wrapsInBothDirectionsAndWaitsForNewSettledFrame() {
        for (int direction : new int[]{-1, 1}) {
            GatePocketIndex index = new GatePocketIndex();
            int origin = direction > 0 ? 240 : 120;
            int target = 0;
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
        for (int i = 0; i <= 8; i++) {
            long t = 1 + 100_000_000L * i;
            assertEquals(i < 4 ? .28 : .16,
                    index.update(i == 0, false, sample(169 + 7 * i, t), t + 50_000_000), 0);
        }
        assertEquals(0, index.update(false, false, sample(232, 900_000_001), 950_000_001), 0);
        assertTrue(index.status().startsWith("Verifying"));
        assertEquals(0, index.update(false, false, sample(241, 1_200_000_001), 1_250_000_001), 0);
        assertEquals("Settled error 1.0 deg", index.status());
    }

    @Test
    public void measuredMissDoesNotTurnNextTapIntoManualJog() {
        GatePocketIndex index = new GatePocketIndex();
        for (int i = 0; i <= 16; i++) {
            long t = 1 + 100_000_000L * i;
            index.update(i == 0, false, sample(120 + 7 * i, t), t + 50_000_000);
        }
        assertEquals(0, index.update(false, false, sample(243.2, 1_900_000_001), 1_950_000_001), 0);
        assertTrue(index.status().contains("outside tolerance"));
        assertEquals(-.28, index.update(false, true, sample(243.2, 2_100_000_001L), 2_150_000_001L), 0);
        assertEquals("From 243 to 120 deg", index.status());
        assertEquals(-.28, index.update(false, false, sample(239, 2_200_000_001L), 2_250_000_001L), 0);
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
