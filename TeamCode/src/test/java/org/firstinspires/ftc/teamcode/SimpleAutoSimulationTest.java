package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class SimpleAutoSimulationTest {
    private static final long MS = 1_000_000L;

    @Test
    public void simpleRouteUsesStockSetupAndContinuousFeed() {
        for (boolean blue : new boolean[]{false, true}) {
            Pose2d start = CycleRoute.start(CycleRoute.Mode.SIMPLE, blue);
            CycleRoute route = new CycleRoute(CycleRoute.Mode.SIMPLE, blue, start);
            assertTrue(route.shot(start, route.firstShot()).isEmpty());
            assertTrue(CycleRoute.atPose(start, route.firstShot()));
            assertFalse(route.park(start).isEmpty());

            FastFeeder feeder = new FastFeeder(4, 0);
            assertEquals(FastFeeder.Step.SPINUP,
                    feeder.update(100 * MS, pollen(100, 0, 4), false, true));
            assertEquals(FastFeeder.Step.SPINUP,
                    feeder.update(200 * MS, pollen(200, 0, 4), false, true));
            assertEquals(FastFeeder.Step.FEED,
                    feeder.update(300 * MS, pollen(300, 0, 4), true, true));
            assertEquals(FastFeeder.Step.FEED,
                    feeder.update(400 * MS, pollen(400, 0, 3), true, true));
            assertEquals(FastFeeder.Step.FEED,
                    feeder.update(500 * MS, pollen(500, 0, 3), true, true));
            assertTrue(feeder.paddleOn());
            assertFalse(feeder.timed());
        }
    }

    @Test
    public void cameraFailureUsesBoundedForwardOnlyAfterFlywheelReady() {
        FastFeeder feeder = new FastFeeder(1, 0);
        assertTrue(feeder.launcherOn());
        assertEquals(FastFeeder.Step.SPINUP,
                feeder.update(750 * MS, null, false, true));
        assertEquals(FastFeeder.Step.TIMED_FEED,
                feeder.update(800 * MS, null, true, true));
        assertEquals(FastFeeder.Step.TIMED_FEED,
                feeder.update(1799 * MS, null, true, true));
        assertEquals(FastFeeder.Step.COMPLETE,
                feeder.update(1800 * MS, null, true, true));
        assertFalse(feeder.launcherOn());
        assertTrue(feeder.timed());
    }

    private static PollenCount.Sample pollen(long ms, int front, int storage) {
        return new PollenCount.Sample(ms * MS, front, storage);
    }
}
