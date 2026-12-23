package org.firstinspires.ftc.teamcode;

/**
 * Shared flywheel controller. Holds one calibrated target speed and uses
 * pollen count only to add power headroom, never to change the target.
 */
public final class FlywheelController {
    public static final class Output {
        public final double power;
        public final boolean ready;
        public final double target;
        public final int boostTier;
        public final boolean countFresh;
        public final boolean encoderValid;
        public final String mode;

        Output(double power, boolean ready, double target, int boostTier,
               boolean countFresh, boolean encoderValid, String mode) {
            this.power = power;
            this.ready = ready;
            this.target = target;
            this.boostTier = boostTier;
            this.countFresh = countFresh;
            this.encoderValid = encoderValid;
            this.mode = mode;
        }
    }

    private final BiobuzzMechanisms.LauncherSpeedTracker fallback =
            new BiobuzzMechanisms.LauncherSpeedTracker();
    private double integral;
    private double previousError;
    private long previousTime;
    private boolean havePrevious;
    private long settleStart;
    private long lastFreshCountTime;
    private int boostTier;

    public void reset() {
        integral = 0.0;
        previousError = 0.0;
        previousTime = 0L;
        havePrevious = false;
        settleStart = 0L;
        fallback.reset();
    }

    public Output update(
            long nowNanos,
            boolean demand,
            double measuredTicksPerSec,
            boolean encoderValid,
            double voltage,
            long countTimestampNanos,
            int stableCount) {
        boolean encOk = encoderValid && Double.isFinite(measuredTicksPerSec) && measuredTicksPerSec >= 0.0;
        boolean countFresh = countTimestampNanos > 0L && countTimestampNanos <= nowNanos
                && nowNanos - countTimestampNanos < PollenCount.FRESH_NANOS
                && stableCount >= 0;
        if (countFresh) {
            boostTier = Math.max(0, Math.min(4, stableCount));
            lastFreshCountTime = nowNanos;
        } else {
            long holdNanos = (long) Math.max(0.0,
                    BiobuzzMechanisms.LAUNCHER_COUNT_HOLD_SECONDS * 1_000_000_000.0);
            if (lastFreshCountTime == 0L || nowNanos - lastFreshCountTime > holdNanos) {
                boostTier = 0;
            }
        }
        double boost = boostForTier(boostTier);
        double base = BiobuzzMechanisms.flywheelPowerForVoltage(voltage);
        double target = BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC;

        if (!demand) {
            reset();
            return new Output(0.0, false, Math.max(0.0, target), boostTier, countFresh,
                    encOk, "released");
        }

        if (!(target > 0.0)) {
            double power = clamp(base, 0.0, 1.0);
            boolean ready = encOk && fallback.atShootSpeed(power, base, measuredTicksPerSec);
            return new Output(power, ready, 0.0, boostTier, countFresh, encOk, "UNCALIBRATED peak-hold");
        }

        if (!encOk) {
            integral = 0.0;
            havePrevious = false;
            settleStart = 0L;
            double power = clamp(base + boost, 0.0, 1.0);
            return new Output(power, false, target, boostTier, countFresh, false, "ENCODER FAULT");
        }

        double spinupBand = Math.max(0.0, Math.min(1.0, BiobuzzMechanisms.LAUNCHER_SPINUP_BAND));
        double spinupThreshold = target * (1.0 - spinupBand);
        if (measuredTicksPerSec < spinupThreshold) {
            integral = 0.0;
            previousError = target - measuredTicksPerSec;
            previousTime = nowNanos;
            havePrevious = true;
            settleStart = 0L;
            return new Output(1.0, false, target, boostTier, countFresh, true, "SPINUP full power");
        }

        double dt = havePrevious && nowNanos > previousTime
                ? (nowNanos - previousTime) * 1e-9 : 0.0;
        double error = target - measuredTicksPerSec;
        double derivative = dt > 0.0 ? (error - previousError) / dt : 0.0;
        double candidateIntegral = clamp(
                integral + error * dt,
                -BiobuzzMechanisms.LAUNCHER_INTEGRAL_LIMIT,
                BiobuzzMechanisms.LAUNCHER_INTEGRAL_LIMIT);
        double unclamped = base + boost
                + BiobuzzMechanisms.LAUNCHER_TARGET_KP * error
                + BiobuzzMechanisms.LAUNCHER_TARGET_KI * candidateIntegral
                + BiobuzzMechanisms.LAUNCHER_TARGET_KD * derivative;
        if ((unclamped >= 1.0 && error > 0.0) || (unclamped <= 0.0 && error < 0.0)) {
            candidateIntegral = integral;
            unclamped = base + boost
                    + BiobuzzMechanisms.LAUNCHER_TARGET_KP * error
                    + BiobuzzMechanisms.LAUNCHER_TARGET_KI * candidateIntegral
                    + BiobuzzMechanisms.LAUNCHER_TARGET_KD * derivative;
        }
        integral = candidateIntegral;
        previousError = error;
        previousTime = nowNanos;
        havePrevious = true;

        double band = Math.max(0.0, BiobuzzMechanisms.LAUNCHER_TARGET_BAND);
        boolean inBand = measuredTicksPerSec >= target * (1.0 - band)
                && measuredTicksPerSec <= target * (1.0 + band);
        if (!inBand) {
            settleStart = 0L;
        } else if (settleStart == 0L) {
            settleStart = nowNanos;
        }
        boolean ready = inBand && settleStart != 0L
                && nowNanos - settleStart >= BiobuzzMechanisms.LAUNCHER_SETTLE_MS * 1_000_000L;
        return new Output(clamp(unclamped, 0.0, 1.0), ready, target, boostTier,
                countFresh, true, ready ? "CLOSED LOOP ready" : "CLOSED LOOP settling");
    }

    private static double boostForTier(int tier) {
        if (tier <= 1) {
            return 0.0;
        }
        if (tier == 2) {
            return BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_2;
        }
        if (tier == 3) {
            return BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_3;
        }
        return BiobuzzMechanisms.LAUNCHER_COUNT_BOOST_4;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
