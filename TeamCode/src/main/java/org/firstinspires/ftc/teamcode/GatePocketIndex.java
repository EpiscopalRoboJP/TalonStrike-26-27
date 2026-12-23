package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.vision.GatePocketVision;

/** One bounded move per press; keeps the driving loop free during indexing and settling. */
final class GatePocketIndex {
    enum State { IDLE, MOVING, SETTLING, COMPLETE, VISION_LOST, FAULT }

    private static final long STALE_NANOS = 220_000_000L;
    private static final long MOVE_NANOS = 2_500_000_000L;
    private static final long SETTLE_NANOS = 220_000_000L;
    static final double MAX_INDEX_SECONDS = (MOVE_NANOS + SETTLE_NANOS + STALE_NANOS) * 1e-9;
    private static final double CRUISE_POWER = .28;
    private static final double APPROACH_POWER = .16;
    private static final double APPROACH_DEG = 45;

    private boolean previousUp;
    private boolean previousDown;
    private int manualDirection;
    private boolean recoverManually;
    private int direction;
    private double origin;
    private double target;
    private double travel;
    private boolean approaching;
    private double lastProgress;
    private long lastFrame;
    private long deadline;
    private long settleUntil;
    private String status = "Ready";
    private State state = State.IDLE;

    static boolean usable(GatePocketVision.Reading reading, long now) {
        return reading != null && reading.phase >= 0 && reading.phase < 360
                && reading.timestamp > 0 && now >= reading.timestamp && now - reading.timestamp <= STALE_NANOS;
    }

    static int targetFor(double angle, int direction) {
        // Treat coast within 10 degrees as the current stop. Otherwise take
        // the first grid point ahead in the requested direction.
        int sector = direction > 0 ? (int) Math.floor((angle + 10) / 120) + 1
                : (int) Math.ceil((angle - 10) / 120) - 1;
        return ((sector + 3) % 3) * 120;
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
            state = State.IDLE;
            return finish("Cancelled");
        }
        if (manualDirection != 0) {
            if (manualDirection > 0 ? up : down) {
                return manualDirection * BiobuzzMechanisms.GATE_POWER;
            }
            manualDirection = 0;
            status = "Manual jog complete";
        }
        return index(forward ? 1 : reverse ? -1 : 0, reading, now, true);
    }

    double updateAutomatic(boolean advance, GatePocketVision.Reading reading, long now) {
        return index(advance ? 1 : 0, reading, now, false);
    }

    State state() {
        return state;
    }

    private double index(int request, GatePocketVision.Reading reading, long now, boolean manualFallback) {
        boolean fresh = reading != null && reading.timestamp > 0
                && now >= reading.timestamp && now - reading.timestamp <= STALE_NANOS;
        if (direction == 0) {
            if (request == 0) {
                return 0;
            }
            if (manualFallback && (recoverManually || !usable(reading, now))) {
                status = recoverManually ? "Manual: recovering from failed index"
                        : "Manual: angle unavailable";
                recoverManually = false;
                manualDirection = request;
                return manualDirection * BiobuzzMechanisms.GATE_POWER;
            }
            if (!usable(reading, now)) {
                return fail("Gate angle unavailable", State.VISION_LOST);
            }
            direction = request;
            state = State.MOVING;
            origin = reading.phase;
            target = targetFor(origin, direction);
            travel = (direction * (target - origin) + 360) % 360;
            approaching = travel <= APPROACH_DEG;
            lastFrame = reading.timestamp;
            lastProgress = 0;
            deadline = now + MOVE_NANOS;
            status = "From " + Math.round(origin) + " to " + Math.round(target) + " deg";
        }
        if (!fresh) {
            return fail("Camera stale; stopped", State.VISION_LOST);
        }
        if (settleUntil != 0) {
            if (reading.timestamp >= settleUntil) {
                double error = (reading.phase - target + 540) % 360 - 180;
                if (Double.isNaN(error)) return fail("Stop not confirmed", State.VISION_LOST);
                // A measured miss is still a valid starting angle. Do not silently
                // turn the next tap into a full-power jog for a small coast error.
                String result = "Settled error " + Math.round(error * 100) / 100.0 + " deg";
                if (Math.abs(error) > 10) return fail(result);
                state = State.COMPLETE;
                return finish(Math.abs(error) <= 2 ? result : result + " (outside tolerance)");
            }
            return now >= settleUntil + STALE_NANOS
                    ? fail("No fresh frame after stop", State.VISION_LOST) : 0;
        }
        if (now >= deadline) {
            return fail("Pocket not reached; stopped");
        }
        if (Double.isNaN(reading.phase)) return fail("Phase lost; stopped", State.VISION_LOST);
        double progress = direction * ((reading.phase - origin + 540) % 360 - 180);
        double elapsed = (reading.timestamp - lastFrame) * 1e-9;
        if (elapsed < 0 || progress < -5 || progress < lastProgress - 6
                || progress > lastProgress + 200 * elapsed + 6) {
            return fail("Inconsistent gate motion");
        }
        lastFrame = reading.timestamp;
        lastProgress = progress;
        if (travel - progress <= APPROACH_DEG) approaching = true;
        if (!approaching) return direction * CRUISE_POWER;
        // Predict travel during frame age and measured mechanical coast. No timed move.
        double speed = 360 / (direction > 0 ? 4.96 : 5.192);
        double coast = direction > 0 ? .065 : .075;
        if (progress + speed * ((now - reading.timestamp) * 1e-9 + coast) >= travel) {
            settleUntil = now + SETTLE_NANOS;
            state = State.SETTLING;
            status = "Verifying " + Math.round(target) + " deg";
            return 0;
        }
        return direction * APPROACH_POWER;
    }

    String status() {
        return status;
    }

    private double fail(String message) {
        return fail(message, State.FAULT);
    }

    private double fail(String message, State failure) {
        recoverManually = true;
        state = failure;
        return finish(message + "; next press is manual");
    }

    private double finish(String message) {
        direction = 0;
        settleUntil = 0;
        status = message;
        return 0;
    }
}
