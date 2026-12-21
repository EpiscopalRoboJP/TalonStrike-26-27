package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.vision.GatePaint;
import org.firstinspires.ftc.teamcode.vision.GatePose;

import java.util.function.BooleanSupplier;

/**
 * Four-ball feed for the cycle route. Simple, Full, and Delay keep {@code shoot}.
 *
 * The wheel is commanded to the voltage power curve. Balls are released only
 * while the encoder is at speed. With sensor_color, each ball waits for a
 * throat exit, then pauses for recovery. One reverse is allowed after a jam,
 * and only once for the volley. Without the sensor there is no jam detection
 * and no reverse; the exit count is not trusted.
 *
 * A {@link GateCameraIndex} is optional and stays unused unless Cycle was
 * explicitly switched on. Losing that camera stops the gate. It does not
 * become the timed pulse.
 */
public final class FastFeeder {
    public enum Result {
        COMPLETE,
        COMPLETE_UNSENSED,
        SLOW_SPIN,
        JAM,
        EMPTY,
        TIP,
        BUDGET,
        STOPPED,
        INDEX_FAULT
    }

    /** Called when a hive-cell detector is actually open. */
    public interface TipWatch {
        boolean tipInProgress();
    }

    public int exited;
    public String detail = "";
    private final BooleanSupplier parkDue;

    public FastFeeder(BooleanSupplier parkDue) {
        this.parkDue = parkDue;
    }

    public Result run(BiobuzzAutoBase host, int balls, TipWatch tipWatch, ThroatSensor throat) {
        return run(host, balls, tipWatch, throat, null);
    }

    public Result run(BiobuzzAutoBase host, int balls, TipWatch tipWatch, ThroatSensor throat,
            GateCameraIndex gate) {
        exited = 0;
        detail = "";
        int planned = balls;
        if (planned < 0) {
            planned = 0;
        }
        if (planned > 4) {
            planned = 4;
        }
        if (planned == 0) {
            host.stageNote = "feed skipped, no balls";
            stopGate(host);
            return Result.EMPTY;
        }

        host.stage = "feed";
        if (!spinUntilReady(host)) {
            stopGate(host);
            if (!host.opModeIsActive()) {
                return Result.STOPPED;
            }
            if (pastPlanDeadline(host)) {
                host.stageNote = "deadline before the wheel was ready";
                host.commandShot(0.0, 0.0, 0.0);
                return Result.BUDGET;
            }
            host.stageNote = "slow spin, feed not started";
            host.commandShot(0.0, 0.0, 0.0);
            return Result.SLOW_SPIN;
        }

        boolean sensed = throat != null;
        boolean usedReverse = false;
        double budgetStart = host.autoTimer.seconds();

        for (int ball = 0; ball < planned; ball++) {
            if (!host.opModeIsActive()) {
                stopGate(host);
                return Result.STOPPED;
            }
            if (pastFeedBudget(host, budgetStart) || pastPlanDeadline(host)) {
                host.stageNote = "feed budget missed after " + exited;
                stopGate(host);
                return Result.BUDGET;
            }
            Result tip = pauseForTip(host, tipWatch);
            if (tip != null) {
                stopGate(host);
                return tip;
            }

            if (gate != null && throat == null) {
                detail = "camera index needs the throat sensor";
                return indexStop(host);
            }
            if (gate == null && !sensed) {
                Result pulse = pulseUnsensed(host, tipWatch);
                if (pulse != null) {
                    stopGate(host);
                    if (pulse == Result.SLOW_SPIN) {
                        host.stageNote = "slow spin during unsensed pulse";
                        host.commandShot(0.0, 0.0, 0.0);
                    }
                    return pulse;
                }
                exited++;
                recover(host);
                continue;
            }

            Passage passage = gate != null
                    ? feedCamera(host, throat, tipWatch, gate)
                    : feedOne(host, throat, tipWatch);
            if (pastPlanDeadline(host)) {
                stopGate(host);
                return Result.BUDGET;
            }
            if (passage == Passage.INDEX) {
                return indexStop(host);
            }
            if (passage == Passage.EXIT) {
                exited++;
                recover(host);
                continue;
            }
            if (passage == Passage.EMPTY) {
                stopGate(host);
                host.stageNote = exited == 0 ? "throat never saw a ball" : "magazine empty after " + exited;
                return exited == 0 ? Result.EMPTY : Result.COMPLETE;
            }
            if (passage == Passage.TIP) {
                stopGate(host);
                return Result.TIP;
            }
            if (passage == Passage.SLOW) {
                stopGate(host);
                if (!host.opModeIsActive()) {
                    return Result.STOPPED;
                }
                host.commandShot(0.0, 0.0, 0.0);
                host.stageNote = "slow spin during feed";
                return Result.SLOW_SPIN;
            }
            if (!usedReverse) {
                usedReverse = true;
                host.stageNote = "jam, one reverse";
                reverseOnce(host);
                Passage retry = gate != null
                        ? feedCamera(host, throat, tipWatch, gate)
                        : feedOne(host, throat, tipWatch);
                if (pastPlanDeadline(host)) {
                    stopGate(host);
                    return Result.BUDGET;
                }
                if (retry == Passage.INDEX) {
                    return indexStop(host);
                }
                if (retry == Passage.EXIT) {
                    exited++;
                    recover(host);
                    continue;
                }
                if (retry == Passage.EMPTY) {
                    stopGate(host);
                    host.stageNote = exited == 0 ? "throat never saw a ball" : "magazine empty after " + exited;
                    return exited == 0 ? Result.EMPTY : Result.COMPLETE;
                }
                if (retry == Passage.TIP) {
                    stopGate(host);
                    return Result.TIP;
                }
                if (retry == Passage.SLOW) {
                    stopGate(host);
                    if (!host.opModeIsActive()) {
                        return Result.STOPPED;
                    }
                    host.commandShot(0.0, 0.0, 0.0);
                    return Result.SLOW_SPIN;
                }
            }
            stopGate(host);
            host.commandShot(0.0, 0.0, 0.0);
            host.stageNote = "jam after one reverse";
            return Result.JAM;
        }

        stopGate(host);
        host.stageNote = sensed
                ? "fed " + exited + " sensed"
                : "fed " + exited + " unsensed, count not trusted";
        return sensed ? Result.COMPLETE : Result.COMPLETE_UNSENSED;
    }

    private boolean spinUntilReady(BiobuzzAutoBase host) {
        ElapsedTime spin = new ElapsedTime();
        while (host.opModeIsActive() && !pastPlanDeadline(host)
                && spin.seconds() < AutoProfile.SPINUP_SECONDS) {
            holdWheel(host, 0.0);
            host.refreshFeedback();
            if (host.flywheelReady()) {
                return true;
            }
            if (pastPlanDeadline(host)) {
                return false;
            }
        }
        holdWheel(host, 0.0);
        return host.opModeIsActive() && !pastPlanDeadline(host) && host.flywheelReady();
    }

    private Result pulseUnsensed(BiobuzzAutoBase host, TipWatch tipWatch) {
        double gated = 0.0;
        ElapsedTime wall = new ElapsedTime();
        ElapsedTime step = new ElapsedTime();
        double pulse = Math.max(0.0, BiobuzzMechanisms.FEED_PULSE_SECONDS);
        double wallLimit = Math.max(pulse * 3.0, pulse + 0.05);
        while (host.opModeIsActive() && gated < pulse && wall.seconds() < wallLimit) {
            if (pastPlanDeadline(host)) {
                return Result.BUDGET;
            }
            Result tip = pauseForTip(host, tipWatch);
            if (tip != null) {
                return tip;
            }
            double dt = step.seconds();
            step.reset();
            if (host.flywheelReady()) {
                holdWheel(host, BiobuzzMechanisms.GATE_POWER);
                gated += dt;
            } else {
                holdWheel(host, 0.0);
            }
            host.refreshFeedback();
        }
        if (!host.opModeIsActive()) {
            return Result.STOPPED;
        }
        if (gated < pulse) {
            return Result.SLOW_SPIN;
        }
        return null;
    }

    private enum Passage {
        EXIT,
        EMPTY,
        JAM,
        TIP,
        SLOW,
        INDEX
    }

    private Passage feedOne(BiobuzzAutoBase host, ThroatSensor throat, TipWatch tipWatch) {
        ElapsedTime window = new ElapsedTime();
        boolean sawPresent = false;
        boolean gatedAtSpeed = false;
        double limit = Math.max(0.05, BiobuzzMechanisms.FEED_JAM_WINDOW_SECONDS);
        while (host.opModeIsActive() && !pastPlanDeadline(host) && window.seconds() < limit) {
            Result tip = pauseForTip(host, tipWatch);
            if (tip == Result.TIP) {
                return Passage.TIP;
            }
            if (tip == Result.STOPPED) {
                return Passage.SLOW;
            }
            if (host.flywheelReady()) {
                holdWheel(host, BiobuzzMechanisms.GATE_POWER);
                gatedAtSpeed = true;
            } else {
                holdWheel(host, 0.0);
            }
            ThroatSensor.Reading reading = throat.read();
            if (reading == ThroatSensor.Reading.PRESENT) {
                sawPresent = true;
            } else if (reading == ThroatSensor.Reading.ABSENT && sawPresent) {
                host.refreshFeedback();
                return Passage.EXIT;
            }
            host.refreshFeedback();
        }
        if (!host.opModeIsActive()) {
            return Passage.SLOW;
        }
        if (!gatedAtSpeed) {
            return Passage.SLOW;
        }
        if (!sawPresent) {
            return Passage.EMPTY;
        }
        return Passage.JAM;
    }

    private void reverseOnce(BiobuzzAutoBase host) {
        ElapsedTime reverse = new ElapsedTime();
        double limit = Math.max(0.0, BiobuzzMechanisms.GATE_REVERSE_SECONDS);
        while (host.opModeIsActive() && !pastPlanDeadline(host) && reverse.seconds() < limit) {
            holdWheel(host, -BiobuzzMechanisms.GATE_POWER);
            host.refreshFeedback();
        }
        holdWheel(host, 0.0);
    }

    private void recover(BiobuzzAutoBase host) {
        ElapsedTime recovery = new ElapsedTime();
        double limit = Math.max(0.0, BiobuzzMechanisms.FEED_RECOVERY_SECONDS);
        while (host.opModeIsActive() && !pastPlanDeadline(host) && recovery.seconds() < limit) {
            holdWheel(host, 0.0);
            host.refreshFeedback();
        }
    }

    private Result pauseForTip(BiobuzzAutoBase host, TipWatch tipWatch) {
        if (tipWatch == null || !tipWatch.tipInProgress()) {
            return null;
        }
        ElapsedTime pause = new ElapsedTime();
        double limit = Math.max(0.0, BiobuzzMechanisms.TIP_PAUSE_SECONDS);
        while (host.opModeIsActive() && !pastPlanDeadline(host)
                && tipWatch.tipInProgress() && pause.seconds() < limit) {
            holdWheel(host, 0.0);
            host.stageNote = "paused, hive tip";
            host.refreshFeedback();
        }
        if (!host.opModeIsActive()) {
            return Result.STOPPED;
        }
        if (pastPlanDeadline(host)) {
            return Result.BUDGET;
        }
        if (tipWatch.tipInProgress()) {
            host.stageNote = "tip still in progress";
            return Result.TIP;
        }
        host.stageNote = "";
        return null;
    }

    private void holdWheel(BiobuzzAutoBase host, double gatePower) {
        host.commandShot(
                host.currentPollenPower(),
                BiobuzzMechanisms.INTAKE_FEED_POWER,
                gatePower);
    }

    private void stopGate(BiobuzzAutoBase host) {
        host.commandShot(host.currentPollenPower(), 0.0, 0.0);
    }

    private Result indexStop(BiobuzzAutoBase host) {
        stopGate(host);
        if (!host.opModeIsActive()) {
            return Result.STOPPED;
        }
        host.commandShot(0.0, 0.0, 0.0);
        host.stageNote = detail;
        return Result.INDEX_FAULT;
    }

    /**
     * Moves one learned paddle, then uses the throat for the exit.
     * A lost camera pose stops the gate and does not become a timed pulse.
     */
    private Passage feedCamera(BiobuzzAutoBase host, ThroatSensor throat, TipWatch tipWatch,
            GateCameraIndex gate) {
        holdWheel(host, 0.0);
        ElapsedTime settle = new ElapsedTime();
        double settleLimit = Math.max(0.05, BiobuzzMechanisms.GATE_CAMERA_SETTLE_SECONDS);
        GatePose pose = null;
        while (host.opModeIsActive() && !pastPlanDeadline(host) && settle.seconds() < settleLimit) {
            Result tip = pauseForTip(host, tipWatch);
            if (tip == Result.TIP) {
                return Passage.TIP;
            }
            if (tip == Result.STOPPED) {
                return Passage.SLOW;
            }
            holdWheel(host, 0.0);
            pose = gate.pose(null);
            host.refreshFeedback();
            if (pose.kind == GatePose.Kind.STALE || pose.kind == GatePose.Kind.MISSING) {
                continue;
            }
            if (!pose.known()) {
                detail = "position unknown, gate not moved: " + pose.detail;
                return Passage.INDEX;
            }
            break;
        }
        if (!host.opModeIsActive()) {
            return Passage.SLOW;
        }
        if (pose == null || !pose.known()) {
            detail = "position unknown, gate not moved";
            return Passage.INDEX;
        }
        GatePaint start = pose.paint;
        GatePaint target = gate.nextPaint(start);
        if (target == null) {
            detail = "paddle order not learned, gate not moved";
            return Passage.INDEX;
        }
        ElapsedTime move = new ElapsedTime();
        boolean sawPresent = false;
        boolean sawExit = false;
        boolean moved = false;
        int streak = 0;
        int need = Math.max(1, BiobuzzMechanisms.GATE_CAMERA_DEBOUNCE_READS);
        double timeout = Math.max(0.05, BiobuzzMechanisms.GATE_CAMERA_TIMEOUT_SECONDS);
        GatePose previous = pose;
        long lastFrame = gate.poseTimestamp();
        while (host.opModeIsActive() && !pastPlanDeadline(host) && move.seconds() < timeout) {
            Result tip = pauseForTip(host, tipWatch);
            if (tip == Result.TIP) {
                return Passage.TIP;
            }
            if (tip == Result.STOPPED) {
                return Passage.SLOW;
            }
            pose = gate.pose(previous);
            if (!pose.known()) {
                holdWheel(host, 0.0);
                detail = "tracking lost, gate stopped: " + pose.detail;
                return Passage.INDEX;
            }
            previous = pose;
            if (pose.paint == target) {
                // Brake immediately; repeated control-loop reads aren't new evidence.
                holdWheel(host, 0.0);
                if (!moved) {
                    detail = "target seen before commanded motion";
                    return Passage.INDEX;
                }
                if (gate.poseTimestamp() > lastFrame) {
                    streak++;
                }
            } else {
                if (streak > 0) {
                    holdWheel(host, 0.0);
                    detail = "lost target during confirmation";
                    return Passage.INDEX;
                }
                streak = 0;
                if (pose.paint != start) {
                    holdWheel(host, 0.0);
                    detail = "passed " + pose.paint.name();
                    return Passage.INDEX;
                }
            }
            lastFrame = gate.poseTimestamp();
            if (streak >= need) {
                holdWheel(host, 0.0);
                break;
            }
            if (streak == 0 && host.flywheelReady()) {
                holdWheel(host, gate.power());
                moved = true;
            } else {
                holdWheel(host, 0.0);
            }
            ThroatSensor.Reading reading = throat.read();
            if (reading == ThroatSensor.Reading.UNAVAILABLE) {
                holdWheel(host, 0.0);
                detail = "throat unavailable, gate stopped";
                return Passage.INDEX;
            }
            if (reading == ThroatSensor.Reading.PRESENT) {
                sawPresent = true;
            } else if (reading == ThroatSensor.Reading.ABSENT && sawPresent) {
                sawExit = true;
            }
            host.refreshFeedback();
        }
        holdWheel(host, 0.0);
        if (!host.opModeIsActive()) {
            return Passage.SLOW;
        }
        if (streak < need) {
            if (sawExit) {
                detail = "ball left before the paddle was confirmed";
                return Passage.INDEX;
            }
            if (!moved) {
                return Passage.SLOW;
            }
            detail = "index timeout";
            return Passage.JAM;
        }
        if (sawExit) {
            return Passage.EXIT;
        }
        return holdForThroat(host, throat, tipWatch, gate, target, sawPresent);
    }

    private Passage holdForThroat(BiobuzzAutoBase host, ThroatSensor throat, TipWatch tipWatch,
            GateCameraIndex gate, GatePaint target, boolean sawPresent) {
        ElapsedTime wait = new ElapsedTime();
        double limit = Math.max(0.05, BiobuzzMechanisms.FEED_JAM_WINDOW_SECONDS);
        while (host.opModeIsActive() && !pastPlanDeadline(host) && wait.seconds() < limit) {
            Result tip = pauseForTip(host, tipWatch);
            if (tip == Result.TIP) {
                return Passage.TIP;
            }
            if (tip == Result.STOPPED) {
                return Passage.SLOW;
            }
            holdWheel(host, 0.0);
            GatePose pose = gate.pose(null);
            if (!pose.known() || pose.paint != target) {
                detail = "left the paddle while waiting for the ball";
                return Passage.INDEX;
            }
            ThroatSensor.Reading reading = throat.read();
            if (reading == ThroatSensor.Reading.UNAVAILABLE) {
                detail = "throat unavailable, gate stopped";
                return Passage.INDEX;
            }
            if (reading == ThroatSensor.Reading.PRESENT) {
                sawPresent = true;
            } else if (reading == ThroatSensor.Reading.ABSENT && sawPresent) {
                return Passage.EXIT;
            }
            host.refreshFeedback();
        }
        if (!host.opModeIsActive()) {
            return Passage.SLOW;
        }
        if (!sawPresent) {
            return Passage.EMPTY;
        }
        return Passage.JAM;
    }

    private boolean pastFeedBudget(BiobuzzAutoBase host, double budgetStart) {
        return host.autoTimer.seconds() - budgetStart > BiobuzzMechanisms.FOUR_BALL_FEED_BUDGET_SECONDS;
    }

    private boolean pastPlanDeadline(BiobuzzAutoBase host) {
        return host.autoTimer.seconds() >= BiobuzzMechanisms.AUTO_PLAN_DEADLINE_SECONDS || parkDue.getAsBoolean();
    }
}
