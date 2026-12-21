package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.vision.GatePocketVision;

/** One bounded move per press; keeps the driving loop free during indexing and settling. */
final class GatePocketIndex {
    private static final long STALE_NANOS = 220_000_000L;
    private static final long MOVE_NANOS = 2_500_000_000L;
    private static final long SETTLE_NANOS = 220_000_000L;
    private static final double MOVE_POWER = .20;
    private static final double APPROACH_POWER = .14;

    private boolean previousUp;
    private boolean previousDown;
    private int manualDirection;
    private boolean recoverManually;
    private int direction;
    private int origin;
    private int target;
    private long deadline;
    private long settleUntil;
    private String status = "Waiting for a pocket";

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
            if (recoverManually || !fresh || reading.pocket < 0) {
                status = recoverManually ? "Manual: recovering from failed index"
                        : "Manual: starting pocket unavailable";
                recoverManually = false;
                manualDirection = forward ? 1 : -1;
                return manualDirection * BiobuzzMechanisms.GATE_POWER;
            }
            direction = forward ? 1 : -1;
            origin = reading.pocket;
            target = (origin + direction + 3) % 3;
            deadline = now + MOVE_NANOS;
            status = "Seeking pocket " + (target + 1);
        }
        if (!fresh) {
            return fail("Camera stale; stopped");
        }
        if (settleUntil != 0) {
            if (reading.timestamp >= settleUntil) {
                return reading.pocket == target ? finish("At pocket " + (target + 1))
                        : fail("Stop not confirmed");
            }
            return now >= settleUntil + STALE_NANOS ? fail("No fresh frame after stop") : 0;
        }
        if (now >= deadline) {
            return fail("Pocket not reached; stopped");
        }
        if (reading.pocket == target) {
            settleUntil = now + SETTLE_NANOS;
            status = "Verifying pocket " + (target + 1);
            return 0;
        }
        if (reading.pocket >= 0 && reading.pocket != origin) {
            return fail("Unexpected pocket; stopped");
        }
        return direction * (reading.closest == target && reading.error < .115 ? APPROACH_POWER : MOVE_POWER);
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
