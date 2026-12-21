package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.vision.GatePocketVision;

/** One bounded move per press; keeps the driving loop free during indexing and settling. */
final class GatePocketIndex {
    private static final long STALE_NANOS = 220_000_000L;
    private static final long MOVE_NANOS = 2_500_000_000L;
    private static final long SETTLE_NANOS = 220_000_000L;
    private static final double MOVE_POWER = .16;

    private boolean previousUp;
    private boolean previousDown;
    private int manualDirection;
    private boolean recoverManually;
    private int direction;
    private double origin;
    private double target;
    private double lastProgress;
    private long lastFrame;
    private long deadline;
    private long settleUntil;
    private String status = "Ready";

    static boolean usable(GatePocketVision.Reading reading, long now) {
        return reading != null && reading.phase >= 0 && reading.phase < 360
                && reading.timestamp > 0 && now >= reading.timestamp && now - reading.timestamp <= STALE_NANOS;
    }

    void rememberButtons(boolean up, boolean down) {
        previousUp = up;
        previousDown = down;
    }

    double update(boolean up, boolean down, GatePocketVision.Reading reading, long now) {
        boolean forward = up && !previousUp;
        boolean reverse = down && !previousDown;
        rememberButtons(up, down);
        if (up && down) {
            manualDirection = 0;
            return finish("Cancelled");
        }
        if (manualDirection != 0) {
            if (manualDirection > 0 ? up : down) {
                return manualDirection * BiobuzzMechanisms.GATE_POWER;
            }
            manualDirection = 0;
            status = "Manual jog complete";
        }
        boolean fresh = reading != null && reading.timestamp > 0
                && now >= reading.timestamp && now - reading.timestamp <= STALE_NANOS;
        if (direction == 0) {
            if (!forward && !reverse) {
                return 0;
            }
            if (recoverManually || !usable(reading, now)) {
                status = recoverManually ? "Manual: recovering from failed index"
                        : "Manual: angle unavailable";
                recoverManually = false;
                manualDirection = forward ? 1 : -1;
                return manualDirection * BiobuzzMechanisms.GATE_POWER;
            }
            direction = forward ? 1 : -1;
            origin = reading.phase;
            target = (origin + 120 * direction + 360) % 360;
            lastFrame = reading.timestamp;
            lastProgress = 0;
            deadline = now + MOVE_NANOS;
            status = "From " + Math.round(origin) + " to " + Math.round(target) + " deg";
        }
        if (!fresh) {
            return fail("Camera stale; stopped");
        }
        if (settleUntil != 0) {
            if (reading.timestamp >= settleUntil) {
                double error = (reading.phase - target + 540) % 360 - 180;
                if (Double.isNaN(error)) return fail("Stop not confirmed");
                String result = "Settled error " + Math.round(error * 10) / 10.0 + " deg";
                return Math.abs(error) <= 2 ? finish(result) : fail(result);
            }
            return now >= settleUntil + STALE_NANOS ? fail("No fresh frame after stop") : 0;
        }
        if (now >= deadline) {
            return fail("Pocket not reached; stopped");
        }
        if (Double.isNaN(reading.phase)) return fail("Phase lost; stopped");
        double progress = direction * ((reading.phase - origin + 540) % 360 - 180);
        double elapsed = (reading.timestamp - lastFrame) * 1e-9;
        if (elapsed < 0 || progress < -5 || progress < lastProgress - 6
                || progress > lastProgress + 120 * elapsed + 6) {
            return fail("Inconsistent gate motion");
        }
        lastFrame = reading.timestamp;
        lastProgress = progress;
        // Predict travel during frame age and measured mechanical coast. No timed move.
        double speed = 360 / (direction > 0 ? 4.96 : 5.192);
        double coast = direction > 0 ? .065 : .075;
        if (progress + speed * ((now - reading.timestamp) * 1e-9 + coast) >= 120) {
            settleUntil = now + SETTLE_NANOS;
            status = "Verifying " + Math.round(target) + " deg";
            return 0;
        }
        return direction * MOVE_POWER;
    }

    String status() {
        return status;
    }

    private double fail(String message) {
        recoverManually = true;
        return finish(message + "; next press is manual");
    }

    private double finish(String message) {
        direction = 0;
        settleUntil = 0;
        status = message;
        return 0;
    }
}
