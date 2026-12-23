package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.vision.GatePocketVision;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class SimpleAutoSimulationTest {
    private static final long MS = 1_000_000L;

    @Test
    public void defaultSimpleSpinsAtSetupBeforeRequestingAFixedPocket() {
        for (boolean blue : new boolean[]{false, true}) {
            Pose2d start = CycleRoute.start(CycleRoute.Mode.SIMPLE, blue);
            CycleRoute route = new CycleRoute(CycleRoute.Mode.SIMPLE, blue, start);

            // Simulated drive does not move on Start. The stock Simple shot was calibrated
            // at setup, so odometry must not have to settle after a newly introduced retreat.
            assertTrue(route.shot(start, route.firstShot()).isEmpty());
            assertTrue(CycleRoute.atPose(start, route.firstShot()));
            assertFalse(route.park(start).isEmpty());

            FastFeeder feeder = new FastFeeder(4, 0);
            GatePocketIndex gate = new GatePocketIndex();
            assertTrue(feeder.launcherOn());
            assertEquals(FastFeeder.Step.SPINUP,
                    feeder.update(100 * MS, pollen(100, 4), false, gate.state(), true));
            assertEquals(0, gate.updateAutomatic(false, phase(100, 0), 100 * MS), 0);
            assertEquals(FastFeeder.Step.SPINUP,
                    feeder.update(200 * MS, pollen(200, 4), false, gate.state(), true));
            assertEquals(FastFeeder.Step.START_INDEX,
                    feeder.update(300 * MS, pollen(300, 4), true, gate.state(), true));
            assertTrue(gate.updateAutomatic(true, phase(300, 0), 300 * MS) > 0);
            for (int i = 1; i <= 16; i++) {
                long ms = 300 + i * 100L;
                assertTrue(gate.updateAutomatic(false, phase(ms, i * 7), ms * MS) > 0);
                assertEquals(FastFeeder.Step.INDEX,
                        feeder.update(ms * MS, pollen(ms, 4), true, gate.state(), true));
            }
            assertEquals(0, gate.updateAutomatic(false, phase(2000, 120), 2000 * MS), 0);
            assertEquals(GatePocketIndex.State.SETTLING, gate.state());
            assertEquals(0, gate.updateAutomatic(false, phase(2250, 120), 2250 * MS), 0);
            assertEquals(FastFeeder.Step.WAIT,
                    feeder.update(2250 * MS, pollen(2250, 4), true, gate.state(), true));
            assertEquals(FastFeeder.Step.WAIT,
                    feeder.update(2350 * MS, pollen(2350, 3), true, gate.state(), true));
            assertEquals(FastFeeder.Step.SPINUP,
                    feeder.update(2450 * MS, pollen(2450, 3), true, gate.state(), true));
        }
    }

    @Test
    public void cameraFailureUsesBoundedForwardRotationOnlyAfterFlywheelReady() {
        FastFeeder feeder = new FastFeeder(1, 0);
        assertTrue(feeder.launcherOn());
        assertEquals(FastFeeder.Step.SPINUP,
                feeder.update(750 * MS, null, false, GatePocketIndex.State.IDLE, true));
        assertEquals(FastFeeder.Step.TIMED_FEED,
                feeder.update(800 * MS, null, true, GatePocketIndex.State.IDLE, true));
        assertEquals(FastFeeder.Step.TIMED_FEED,
                feeder.update(1799 * MS, null, true, GatePocketIndex.State.IDLE, true));
        assertEquals(FastFeeder.Step.TIMED_RECOVER,
                feeder.update(1800 * MS, null, true, GatePocketIndex.State.IDLE, true));
        assertEquals(FastFeeder.Step.COMPLETE,
                feeder.update(2300 * MS, null, true, GatePocketIndex.State.IDLE, true));
        assertFalse(feeder.launcherOn());
    }

    @Test
    public void missingGateAngleFallsBackWithVisiblePreloads() {
        FastFeeder feeder = new FastFeeder(4, 0);
        assertEquals(FastFeeder.Step.SPINUP, feeder.update(500 * MS,
                pollen(500, 4), true, GatePocketIndex.State.VISION_LOST, true));
        assertEquals(FastFeeder.Step.TIMED_FEED, feeder.update(800 * MS,
                pollen(800, 4), true, GatePocketIndex.State.VISION_LOST, true));
    }

    private static PollenCount.Sample pollen(long ms, int storage) {
        return new PollenCount.Sample(ms * MS, 0, storage);
    }

    private static GatePocketVision.Reading phase(long ms, double degrees) {
        return new GatePocketVision.Reading(-1, 0, .02, ms * MS, 0, degrees);
    }
}
