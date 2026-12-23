package org.firstinspires.ftc.teamcode;

/** Stationary shot sequence. Only the shared gate controller can advance a pocket. */
final class FastFeeder {
    enum Step { SPINUP, START_INDEX, INDEX, WAIT, SHAKE, VERIFY, TIMED_FEED, TIMED_RECOVER, COMPLETE, PARK }

    static final long PASSAGE_TIMEOUT_NANOS = 750_000_000L;
    static final long SPINUP_TIMEOUT_NANOS = 2_500_000_000L;
    private final int limit;
    private Step step = Step.SPINUP;
    private long started;
    private PollenCount count;
    private int beforeIndex;
    private int advances;
    private boolean shook;
    private boolean timed;
    private String note = "waiting for wheel and pollen";

    FastFeeder(int limit, long now) {
        this.limit = Math.max(0, Math.min(limit, PollenCount.CAPACITY));
        started = now;
        count = new PollenCount(now);
    }

    boolean launcherOn() {
        return step == Step.SPINUP || step == Step.START_INDEX || step == Step.INDEX
                || step == Step.WAIT || step == Step.TIMED_FEED || step == Step.TIMED_RECOVER;
    }

    boolean timed() {
        return timed;
    }

    static double timedFeedSeconds() {
        double seconds = AutoProfile.GATE_FORWARD_BURST_SECONDS;
        return Double.isFinite(seconds) && seconds > 0 ? Math.min(seconds, 2.0) : 1.0;
    }

    static double timedRecoverySeconds() {
        double seconds = AutoProfile.GATE_FORWARD_RECOVER_SECONDS;
        return Double.isFinite(seconds) && seconds >= 0 ? Math.min(seconds, 2.0) : 0.5;
    }

    String note() {
        return note;
    }

    Step update(long now, PollenCount.Sample sample, boolean launcherReady,
            GatePocketIndex.State gate, boolean pocketFits) {
        int visible = count.observe(now, sample);
        switch (step) {
            case SPINUP:
                if (advances >= limit || visible == 0) {
                    return advances == 0
                            ? finish(Step.COMPLETE, limit == 0 ? "no preloads configured" : "storage reads empty")
                            : complete();
                }
                if (now - started >= SPINUP_TIMEOUT_NANOS) {
                    return park(visible < 0 ? "pollen count unavailable before feed" : "flywheel did not reach speed");
                }
                boolean cameraUnavailable = gate == GatePocketIndex.State.VISION_LOST
                        || sample == null || !sample.fresh(now);
                if (!timed && cameraUnavailable && now - started >= PASSAGE_TIMEOUT_NANOS) {
                    timed = true;
                    note = "camera unavailable; timed forward feed";
                }
                if (launcherReady && (timed || (visible > 0 && !cameraUnavailable))) {
                    if (!pocketFits) {
                        return park("insufficient time for another pocket");
                    }
                    beforeIndex = visible;
                    advances++;
                    if (timed) {
                        started = now;
                        step = Step.TIMED_FEED;
                        note = "camera unavailable; timed forward feed";
                    } else {
                        step = Step.START_INDEX;
                        note = "indexing next pocket";
                    }
                }
                break;
            case START_INDEX:
            case INDEX:
                if (gate == GatePocketIndex.State.FAULT) {
                    return park("gate index fault");
                }
                if (gate == GatePocketIndex.State.VISION_LOST) {
                    // The commanded advance already counts against the cap. Do not
                    // immediately give that pocket a second full rotation pulse.
                    return timedFallback(now);
                }
                if (gate == GatePocketIndex.State.COMPLETE) {
                    observeAfter(now, Step.WAIT);
                    note = "waiting for pollen to clear";
                } else {
                    step = Step.INDEX;
                }
                break;
            case TIMED_FEED:
                if ((now - started) * 1e-9 >= timedFeedSeconds()) {
                    started = now;
                    step = Step.TIMED_RECOVER;
                    note = "timed gate recovery";
                }
                break;
            case TIMED_RECOVER:
                if ((now - started) * 1e-9 >= timedRecoverySeconds()) {
                    if (advances >= limit) {
                        return complete();
                    }
                    observeAfter(now, Step.SPINUP);
                }
                break;
            case WAIT:
            case VERIFY:
                if (sample == null || !sample.fresh(now)) {
                    return step == Step.WAIT ? timedFallback(now) : park("lost pollen camera");
                }
                if (visible >= 0 && visible < beforeIndex) {
                    if (visible == 0 || advances >= limit) {
                        return complete();
                    }
                    // The same post-movement count seeds readiness for the next pocket.
                    started = now;
                    step = Step.SPINUP;
                    note = "pollen moved, waiting for wheel";
                } else if (now - started >= PASSAGE_TIMEOUT_NANOS) {
                    if (step == Step.WAIT && visible == beforeIndex && !shook) {
                        shook = true;
                        step = Step.SHAKE;
                        note = "pollen stayed in bay; checking shake clearance";
                    } else {
                        return park("pollen still stuck or count uncertain");
                    }
                }
                break;
            default:
                break;
        }
        return step;
    }

    void finishShake(long now, boolean completed) {
        if (completed) {
            observeAfter(now, Step.VERIFY);
            note = "checking pollen after shake";
        } else {
            park("shake unavailable or interrupted");
        }
    }

    private void observeAfter(long now, Step next) {
        started = now;
        count = new PollenCount(now);
        step = next;
    }

    private Step timedFallback(long now) {
        timed = true;
        observeAfter(now, Step.SPINUP);
        note = "camera unavailable; timed forward feed";
        return step;
    }

    private Step complete() {
        return finish(Step.COMPLETE, timed ? "timed volley finished; count unconfirmed" : "volley complete");
    }

    private Step park(String reason) {
        return finish(Step.PARK, reason);
    }

    private Step finish(Step result, String reason) {
        note = reason;
        return step = result;
    }
}
