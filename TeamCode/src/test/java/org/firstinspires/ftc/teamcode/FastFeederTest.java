package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import static org.firstinspires.ftc.teamcode.FastFeeder.Step.*;
import static org.firstinspires.ftc.teamcode.GatePocketIndex.State.IDLE;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

public class FastFeederTest {
    private static final long MS = 1_000_000;

    private FastFeeder waitingForPassage() {
        FastFeeder feeder = new FastFeeder(4, 0);
        assertEquals(SPINUP, update(feeder, 100, 2, true));
        assertEquals(START_INDEX, update(feeder, 200, 2, true));
        assertEquals(WAIT, feeder.update(300 * MS, pollen(300, 2),
                true, GatePocketIndex.State.COMPLETE, true));
        return feeder;
    }

    @Test
    public void sameFrameDoesNotConfirmProgress() {
        FastFeeder feeder = waitingForPassage();
        assertEquals(WAIT, update(feeder, 400, 1, true));
        assertEquals(WAIT, feeder.update(450 * MS, pollen(400, 1), true, IDLE, true));
        assertEquals(SPINUP, update(feeder, 500, 1, true));
    }

    @Test
    public void gateFaultParksWithoutShake() {
        FastFeeder feeder = new FastFeeder(4, 0);
        update(feeder, 100, 2, true);
        assertEquals(START_INDEX, update(feeder, 200, 2, true));
        assertEquals(PARK, feeder.update(300 * MS, pollen(300, 2),
                true, GatePocketIndex.State.FAULT, true));
    }

    @Test
    public void visionLossDuringIndexDoesNotRepeatTheCurrentPocket() {
        FastFeeder feeder = new FastFeeder(1, 0);
        update(feeder, 100, 2, true);
        assertEquals(START_INDEX, update(feeder, 200, 2, true));
        assertEquals(SPINUP, feeder.update(300 * MS, pollen(300, 2),
                true, GatePocketIndex.State.VISION_LOST, true));
        assertEquals(COMPLETE, update(feeder, 400, 2, true));
    }

    @Test
    public void stalledPollenShakesOnceAndSpinsUpBeforeRetry() {
        FastFeeder feeder = stalled();
        assertFalse(feeder.launcherOn());
        feeder.finishShake(1500 * MS, true);
        assertEquals(VERIFY, feeder.update(1550 * MS, pollen(1450, 1), false, IDLE, true));
        assertEquals(VERIFY, update(feeder, 1600, 1, false));
        assertEquals(SPINUP, update(feeder, 1700, 1, false));
        assertEquals(SPINUP, update(feeder, 1800, 1, false));
        assertEquals(START_INDEX, update(feeder, 1900, 1, true));
        assertEquals(WAIT, feeder.update(2000 * MS, pollen(2000, 1),
                true, GatePocketIndex.State.COMPLETE, true));
        assertEquals(WAIT, update(feeder, 2200, 1, true));
        assertEquals(WAIT, update(feeder, 2500, 1, true));
        assertEquals(PARK, update(feeder, 2800, 1, true));
    }

    @Test
    public void noClearanceOrTimeSkipsShake() {
        FastFeeder feeder = stalled();
        feeder.finishShake(1200 * MS, false);
        assertEquals(PARK, update(feeder, 1250, 2, false));
    }

    @Test
    public void cameraLossDuringRecoveryParks() {
        FastFeeder feeder = stalled();
        feeder.finishShake(1500 * MS, true);
        assertEquals(PARK, feeder.update(1550 * MS, null, false, IDLE, true));
    }

    private FastFeeder stalled() {
        FastFeeder feeder = waitingForPassage();
        assertEquals(WAIT, update(feeder, 400, 2, true));
        assertEquals(WAIT, update(feeder, 800, 2, true));
        assertEquals(SHAKE, update(feeder, 1100, 2, true));
        return feeder;
    }

    private static FastFeeder.Step update(FastFeeder feeder, long ms, int storage, boolean ready) {
        return feeder.update(ms * MS, pollen(ms, storage), ready, IDLE, true);
    }

    private static PollenCount.Sample pollen(long ms, int storage) {
        return new PollenCount.Sample(ms * MS, 0, storage);
    }
}
