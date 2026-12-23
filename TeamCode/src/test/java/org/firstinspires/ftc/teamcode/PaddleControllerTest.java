package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class PaddleControllerTest {
    @Test
    public void shootingModeWaitsForReadyThenLatchesThroughSpeedDipUntilModeExit() {
        PaddleController paddle = new PaddleController();
        assertEquals(0.0, paddle.update(true, false, false, false).power, 1e-9);
        assertEquals(1.0, paddle.update(true, true, false, false).power, 1e-9);
        PaddleController.Output dipped = paddle.update(true, false, false, false);
        assertEquals(1.0, dipped.power, 1e-9);
        assertTrue(dipped.latched);
        PaddleController.Output off = paddle.update(false, true, false, false);
        assertEquals(0.0, off.power, 1e-9);
        assertFalse(off.latched);
        // Leaving shooting mode disarms the latch; re-entry needs readiness again.
        assertEquals(0.0, paddle.update(true, false, false, false).power, 1e-9);
        assertEquals(1.0, paddle.update(true, true, false, false).power, 1e-9);
    }

    @Test
    public void jogOverridesAutomaticAndBothButtonsStop() {
        PaddleController paddle = new PaddleController();
        assertEquals(1.0, paddle.update(true, true, true, false).power, 1e-9);
        assertFalse(paddle.update(true, true, true, false).latched);
        // Releasing manual forward while ready starts automatic forward.
        assertEquals(1.0, paddle.update(true, true, false, false).power, 1e-9);

        assertEquals(-1.0, paddle.update(true, false, false, true).power, 1e-9);
        assertTrue(paddle.update(true, false, false, true).latched);
        assertEquals(1.0, paddle.update(true, false, false, false).power, 1e-9);

        PaddleController.Output both = paddle.update(true, false, true, true);
        assertEquals(0.0, both.power, 1e-9);
        assertTrue(both.latched);
        assertEquals(1.0, paddle.update(true, false, false, false).power, 1e-9);
    }

    @Test
    public void manualJogWorksWithoutShootingModeButReleaseStops() {
        PaddleController paddle = new PaddleController();
        assertEquals(1.0, paddle.update(false, false, true, false).power, 1e-9);
        assertEquals(-1.0, paddle.update(false, false, false, true).power, 1e-9);
        assertEquals(0.0, paddle.update(false, true, false, false).power, 1e-9);
        assertEquals(0.0, paddle.update(false, true, true, true).power, 1e-9);
    }
}
