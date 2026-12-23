package org.firstinspires.ftc.teamcode;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class FlywheelControllerTest {
    private static final long MS = 1_000_000L;
    private double target;
    private double band;
    private double spinup;
    private double kp;
    private double ki;
    private double kd;
    private double limit;
    private double boost2;
    private double boost3;
    private double boost4;
    private double hold;

    @Before
    public void saveTuning() {
        target = BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC;
        band = BiobuzzMechanisms.LAUNCHER_TARGET_BAND;
        spinup = BiobuzzMechanisms.LAUNCHER_SPINUP_BAND;
        kp = BiobuzzMechanisms.LAUNCHER_TARGET_KP;
        ki = BiobuzzMechanisms.LAUNCHER_TARGET_KI;
        kd = BiobuzzMechanisms.LAUNCHER_TARGET_KD;
        limit = BiobuzzMechanisms.LAUNCHER_INTEGRAL_LIMIT;
        boost2 = BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_2;
        boost3 = BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_3;
        boost4 = BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_4;
        hold = BiobuzzMechanisms.LAUNCHER_COUNT_HOLD_SECONDS;
        BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC = 1000.0;
        BiobuzzMechanisms.LAUNCHER_TARGET_BAND = 0.08;
        BiobuzzMechanisms.LAUNCHER_SPINUP_BAND = 0.25;
        BiobuzzMechanisms.LAUNCHER_TARGET_KP = 0.0004;
        BiobuzzMechanisms.LAUNCHER_TARGET_KI = 0.0002;
        BiobuzzMechanisms.LAUNCHER_TARGET_KD = 0.00005;
        BiobuzzMechanisms.LAUNCHER_INTEGRAL_LIMIT = 1500.0;
        BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_2 = 0.04;
        BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_3 = 0.08;
        BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_4 = 0.13;
        BiobuzzMechanisms.LAUNCHER_COUNT_HOLD_SECONDS = 1.0;
    }

    @After
    public void restoreTuning() {
        BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC = target;
        BiobuzzMechanisms.LAUNCHER_TARGET_BAND = band;
        BiobuzzMechanisms.LAUNCHER_SPINUP_BAND = spinup;
        BiobuzzMechanisms.LAUNCHER_TARGET_KP = kp;
        BiobuzzMechanisms.LAUNCHER_TARGET_KI = ki;
        BiobuzzMechanisms.LAUNCHER_TARGET_KD = kd;
        BiobuzzMechanisms.LAUNCHER_INTEGRAL_LIMIT = limit;
        BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_2 = boost2;
        BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_3 = boost3;
        BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_4 = boost4;
        BiobuzzMechanisms.LAUNCHER_COUNT_HOLD_SECONDS = hold;
    }

    @Test
    public void fullPowerSpinupThenClosedLoopAndSettle() {
        FlywheelController controller = new FlywheelController();
        FlywheelController.Output spin = controller.update(
                1 * MS, true, 500.0, true, 13.0, 1 * MS, 1);
        assertEquals(1.0, spin.power, 1e-9);
        assertFalse(spin.ready);
        assertTrue(spin.mode.contains("SPINUP"));

        FlywheelController.Output first = controller.update(
                100 * MS, true, 1000.0, true, 13.0, 99 * MS, 1);
        assertFalse(first.ready);
        assertTrue(first.mode.contains("CLOSED LOOP"));
        assertFalse(controller.update(
                249 * MS, true, 1000.0, true, 13.0, 200 * MS, 1).ready);
        assertTrue(controller.update(
                250 * MS, true, 1000.0, true, 13.0, 249 * MS, 1).ready);
    }

    @Test
    public void countBoostRaisesPowerButNeverChangesTarget() {
        FlywheelController one = new FlywheelController();
        FlywheelController two = new FlywheelController();
        FlywheelController four = new FlywheelController();
        FlywheelController.Output o1 = one.update(1_000 * MS, true, 1000.0, true, 13.0, 999 * MS, 1);
        FlywheelController.Output o2 = two.update(1_000 * MS, true, 1000.0, true, 13.0, 999 * MS, 2);
        FlywheelController.Output o4 = four.update(1_000 * MS, true, 1000.0, true, 13.0, 999 * MS, 4);
        assertEquals(1000.0, o1.target, 1e-9);
        assertEquals(o1.target, o2.target, 1e-9);
        assertEquals(o1.target, o4.target, 1e-9);
        assertTrue(o2.power > o1.power);
        assertTrue(o4.power > o2.power);
        assertEquals(1, o1.boostTier);
        assertEquals(2, o2.boostTier);
        assertEquals(4, o4.boostTier);
    }

    @Test
    public void missingCountRetainsTierForBoundedHoldoverThenBase() {
        FlywheelController controller = new FlywheelController();
        controller.update(1000 * MS, true, 1000.0, true, 13.0, 1000 * MS, 4);
        FlywheelController.Output held = controller.update(
                1600 * MS, true, 1000.0, true, 13.0, 1000 * MS, 4);
        assertEquals(4, held.boostTier);
        assertFalse(held.countFresh);
        FlywheelController.Output expired = controller.update(
                2001 * MS, true, 1000.0, true, 13.0, 0, -1);
        assertEquals(0, expired.boostTier);
        assertTrue(expired.power < held.power);
    }

    @Test
    public void saturatingOutputPreventsIntegralWindup() {
        BiobuzzMechanisms.LAUNCHER_INTEGRAL_LIMIT = 4000.0;
        FlywheelController controller = new FlywheelController();
        for (int i = 0; i < 400; i++) {
            controller.update((1000 + i * 50) * MS, true, 760.0, true, 13.0, 1000 * MS, 1);
        }
        FlywheelController.Output reversed = controller.update(
                21000 * MS, true, 1200.0, true, 13.0, 1000 * MS, 1);
        assertTrue("integral must not remain wound up at the clamp", reversed.power < 1.0);
    }

    @Test
    public void releaseResetsAndInvalidEncoderUsesVoltageFallback() {
        FlywheelController controller = new FlywheelController();
        FlywheelController.Output released = controller.update(
                1 * MS, false, 1000.0, true, 13.0, 1 * MS, 4);
        assertEquals(0.0, released.power, 1e-9);
        assertFalse(released.ready);
        assertEquals(1.0, controller.update(
                2 * MS, true, 500.0, true, 13.0, 1 * MS, 4).power, 1e-9);

        FlywheelController.Output fault = controller.update(
                3 * MS, true, 1000.0, false, 13.0, 2 * MS, 2);
        assertFalse(fault.ready);
        assertFalse(fault.encoderValid);
        assertTrue(fault.mode.contains("FAULT"));
        assertEquals(BiobuzzMechanisms.flywheelPowerForVoltage(13.0)
                + BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_2, fault.power, 1e-9);
    }

    @Test
    public void uncalibratedTargetUsesVoltageCurveNotFullPower() {
        BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC = 0.0;
        FlywheelController controller = new FlywheelController();
        FlywheelController.Output output = controller.update(
                1 * MS, true, 200.0, true, 12.3, 1 * MS, 4);
        assertEquals(BiobuzzMechanisms.flywheelPowerForVoltage(12.3), output.power, 1e-9);
        assertTrue(output.power < 1.0);
        assertTrue(output.mode.contains("UNCALIBRATED"));
    }
}
