package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import static org.firstinspires.ftc.teamcode.FastFeeder.Step.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class FastFeederTest {
    private static final long MS = 1_000_000L;

    private static FastFeeder.Step update(FastFeeder feeder, long ms, int front, int storage, boolean ready) {
        return feeder.update(ms * MS, new PollenCount.Sample(ms * MS, front, storage), ready, true);
    }

    private static FastFeeder feeding(long limit, int visible) {
        FastFeeder feeder = new FastFeeder((int) limit, 0);
        assertEquals(SPINUP, update(feeder, 100, 0, visible, false));
        assertEquals(SPINUP, update(feeder, 200, 0, visible, false));
        assertEquals(FEED, update(feeder, 300, 0, visible, true));
        return feeder;
    }

    @Test
    public void waitsForReadyAndFreshStablePollenBeforeLatching() {
        FastFeeder feeder = new FastFeeder(4, 0);
        assertTrue(feeder.launcherOn());
        assertFalse(feeder.paddleOn());
        assertEquals(SPINUP, update(feeder, 100, 0, 4, false));
        assertEquals(SPINUP, update(feeder, 200, 0, 4, false));
        assertEquals(SPINUP, update(feeder, 300, 0, 4, false));
        assertEquals(FEED, update(feeder, 400, 0, 4, true));
        assertTrue(feeder.paddleOn());
        assertTrue(feeder.launcherOn());
    }

    @Test
    public void twoCountDropSpendsTwoAndStopsAtBudget() {
        FastFeeder feeder = feeding(2, 4);
        assertEquals(FEED, update(feeder, 400, 0, 2, true));
        assertEquals(COMPLETE, update(feeder, 500, 0, 2, true));
        assertFalse(feeder.launcherOn());
        assertFalse(feeder.paddleOn());
    }

    @Test
    public void laterCountIncreaseDoesNotRestoreSpentBudget() {
        FastFeeder feeder = feeding(4, 4);
        // 4 -> 3 spends one, then 3 -> 4 must not buy it back.
        update(feeder, 400, 0, 3, true);
        assertEquals(FEED, update(feeder, 500, 0, 3, true));
        update(feeder, 600, 0, 4, true);
        assertEquals(FEED, update(feeder, 700, 0, 4, true));
        update(feeder, 800, 0, 3, true);
        assertEquals(FEED, update(feeder, 900, 0, 3, true));
        update(feeder, 1000, 0, 2, true);
        assertEquals(FEED, update(feeder, 1100, 0, 2, true));
        update(feeder, 1200, 0, 1, true);
        assertEquals(COMPLETE, update(feeder, 1300, 0, 1, true));
        assertEquals("volley complete", feeder.note());
    }

    @Test
    public void zeroVisibleTotalCompletesWithoutFeeding() {
        FastFeeder feeder = new FastFeeder(4, 0);
        assertEquals(SPINUP, update(feeder, 100, 0, 0, false));
        assertEquals(COMPLETE, update(feeder, 200, 0, 0, false));
        assertFalse(feeder.paddleOn());
    }

    @Test
    public void spinupTimeoutAndReserveParkWithoutReversing() {
        FastFeeder slow = new FastFeeder(4, 0);
        update(slow, 100, 0, 4, false);
        assertEquals(PARK, update(slow, 2600, 0, 4, false));
        assertTrue(slow.note().contains("flywheel"));

        FastFeeder noTime = new FastFeeder(4, 0);
        assertEquals(PARK, noTime.update(100 * MS, new PollenCount.Sample(100 * MS, 0, 4),
                false, false));
        assertTrue(noTime.note().contains("park reserve"));
    }

    @Test
    public void cameraUnavailableUsesOneBoundedForwardFeedOnlyAfterReady() {
        FastFeeder feeder = new FastFeeder(1, 0);
        assertEquals(SPINUP, feeder.update(750 * MS, null, false, true));
        assertEquals(TIMED_FEED, feeder.update(800 * MS, null, true, true));
        assertTrue(feeder.paddleOn());
        assertEquals(TIMED_FEED, feeder.update(1799 * MS, null, true, true));
        assertEquals(COMPLETE, feeder.update(1800 * MS, null, true, true));
        assertTrue(feeder.timed());
        assertFalse(feeder.paddleOn());
        assertFalse(feeder.launcherOn());
    }

    @Test
    public void staleCameraMidFeedBecomesBoundedTimedFeed() {
        FastFeeder feeder = feeding(4, 4);
        assertEquals(TIMED_FEED, feeder.update(1050 * MS, null, true, true));
        assertTrue(feeder.paddleOn());
        assertEquals(TIMED_FEED, feeder.update(2000 * MS, null, true, true));
        assertEquals(COMPLETE, feeder.update(2051 * MS, null, true, true));
        assertTrue(feeder.timed());
    }

    @Test
    public void stalledPollenShakesOnceThenStopsAndParksIfStillStuck() {
        FastFeeder feeder = feeding(4, 4);
        assertEquals(FEED, update(feeder, 500, 0, 4, true));
        assertEquals(SHAKE, update(feeder, 760, 0, 4, true));
        assertFalse(feeder.launcherOn());
        assertFalse(feeder.paddleOn());
        feeder.finishShake(760 * MS, true);
        assertEquals(VERIFY, update(feeder, 800, 0, 4, true));
        // Same stable count confirms the ball did not clear after the shake.
        FastFeeder.Step step = VERIFY;
        for (long ms = 900; ms <= 1600; ms += 100) {
            step = update(feeder, ms, 0, 4, true);
            if (ms < 1600) {
                assertEquals(VERIFY, step);
            }
        }
        assertEquals(PARK, step);
        assertTrue(feeder.note().contains("still stuck"));
    }

    @Test
    public void successfulShakeReturnsToFeedWithRemainingBudget() {
        FastFeeder feeder = feeding(4, 4);
        assertEquals(SHAKE, update(feeder, 760, 0, 4, true));
        feeder.finishShake(760 * MS, true);
        assertEquals(VERIFY, update(feeder, 800, 0, 3, true));
        assertEquals(FEED, update(feeder, 900, 0, 3, true));
        assertTrue(feeder.paddleOn());
        for (long ms = 1000; ms <= 1300; ms += 100) {
            assertEquals(FEED, update(feeder, ms, 0, 3, true));
        }
        // Second jam after one shake parks instead of shaking again.
        assertEquals(PARK, update(feeder, 1400, 0, 3, true));
        assertFalse(feeder.paddleOn());
    }

    @Test
    public void failedShakeParks() {
        FastFeeder feeder = feeding(4, 4);
        assertEquals(SHAKE, update(feeder, 760, 0, 4, true));
        feeder.finishShake(760 * MS, false);
        assertEquals(PARK, feeder.update(800 * MS, new PollenCount.Sample(800 * MS, 0, 4),
                true, true));
        assertFalse(feeder.paddleOn());
    }
}
