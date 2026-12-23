package org.firstinspires.ftc.teamcode;

/** Continuous Auto feed: spin up, latch full-power forward, count visible exits. */
final class FastFeeder {
    enum Step { SPINUP, FEED, SHAKE, VERIFY, TIMED_FEED, COMPLETE, PARK }

    static final long SPINUP_TIMEOUT_NANOS = 2_500_000_000L;
    static final long CAMERA_LOSS_NANOS = 750_000_000L;
    private final int limit;
    private Step step = Step.SPINUP;
    private long started;
    private long lastCameraFresh;
    private PollenCount count;
    private int lastVisible = -1;
    private int exits;
    private int limitReached;
    private boolean shook;
    private boolean timed;
    private boolean verifyMoved;
    private String note = "waiting for wheel and pollen";

    FastFeeder(int limit, long now) {
        this.limit = Math.max(0, Math.min(limit, PollenCount.CAPACITY));
        started = now;
        lastCameraFresh = now;
        count = new PollenCount(now);
    }

    boolean launcherOn() {
        return step == Step.SPINUP || step == Step.FEED
                || step == Step.VERIFY || step == Step.TIMED_FEED;
    }

    boolean paddleOn() {
        return step == Step.FEED || step == Step.TIMED_FEED;
    }

    boolean timed() {
        return timed;
    }

    static double timedFeedSeconds() {
        double seconds = AutoProfile.AUTO_TIMED_FEED_SECONDS;
        return Double.isFinite(seconds) && seconds > 0 ? Math.min(seconds, 2.0) : 1.0;
    }

    String note() {
        return note;
    }

    Step update(long now, PollenCount.Sample sample, boolean launcherReady, boolean timeFits) {
        if (!timeFits) {
            return park("cutoff or park reserve");
        }
        boolean cameraFresh = sample != null && sample.fresh(now);
        if (cameraFresh) {
            lastCameraFresh = now;
        }
        count.observe(now, sample);
        int visible = count.stableTotal();
        switch (step) {
            case SPINUP:
                if (limit == 0 || visible == 0) {
                    return finish(Step.COMPLETE, limit == 0 ? "no preloads configured" : "visible total is empty");
                }
                if (now - started >= SPINUP_TIMEOUT_NANOS) {
                    return park("flywheel did not reach speed");
                }
                if (!timed && now - lastCameraFresh >= CAMERA_LOSS_NANOS) {
                    timed = true;
                    note = "camera unavailable; timed forward feed";
                }
                if (launcherReady) {
                    if (timed) {
                        started = now;
                        step = Step.TIMED_FEED;
                        note = "camera unavailable; timed forward feed";
                    } else if (visible > 0) {
                        lastVisible = visible;
                        exits = 0;
                        limitReached = 0;
                        started = now;
                        step = Step.FEED;
                        note = "continuous feed forward";
                    }
                }
                break;
            case FEED:
                if (now - lastCameraFresh >= CAMERA_LOSS_NANOS) {
                    timed = true;
                    started = now;
                    step = Step.TIMED_FEED;
                    note = "camera unavailable; timed forward feed";
                    break;
                }
                if (visible >= 0) {
                    if (lastVisible < 0) {
                        lastVisible = visible;
                        started = now;
                    } else if (visible != lastVisible) {
                        if (visible < lastVisible) {
                            exits += lastVisible - visible;
                        }
                        lastVisible = visible;
                        started = now;
                        note = "continuous feed forward";
                    }
                    limitReached = exits >= this.limit || visible == 0 ? 1 : 0;
                    if (limitReached == 1) {
                        return complete();
                    }
                    long jamNanos = (long) Math.max(0.0,
                            BiobuzzMechanisms.FEED_JAM_WINDOW_SECONDS * 1_000_000_000.0);
                    if (launcherReady && visible > 0 && now - started >= jamNanos) {
                        if (shook) {
                            return park("pollen still stuck after shake");
                        }
                        shook = true;
                        step = Step.SHAKE;
                        note = "pollen stayed in bay; checking shake clearance";
                        return step;
                    }
                }
                break;
            case TIMED_FEED:
                if ((now - started) * 1e-9 >= timedFeedSeconds()) {
                    return complete();
                }
                break;
            case VERIFY:
                if (!cameraFresh) {
                    return park("lost pollen camera");
                }
                if (visible >= 0) {
                    if (visible < lastVisible) {
                        exits += lastVisible - visible;
                        lastVisible = visible;
                        verifyMoved = true;
                    } else if (visible > lastVisible) {
                        lastVisible = visible;
                    }
                    if (verifyMoved) {
                        if (limitReached == 1) {
                            return complete();
                        }
                        if (exits >= limit || visible == 0) {
                            limitReached = 1;
                            return complete();
                        }
                        if (launcherReady) {
                            started = now;
                            step = Step.FEED;
                            note = "shake cleared; continuous feed forward";
                        }
                    } else if (now - started >= CAMERA_LOSS_NANOS) {
                        return park("pollen still stuck after shake");
                    }
                }
                break;
            case SHAKE:
                break;
            default:
                break;
        }
        return step;
    }

    void finishShake(long now, boolean completed) {
        if (completed) {
            count = new PollenCount(now);
            started = now;
            verifyMoved = false;
            step = Step.VERIFY;
            note = "checking pollen after shake";
        } else {
            park("shake unavailable or interrupted");
        }
    }

    private Step complete() {
        return finish(Step.COMPLETE,
                timed ? "timed volley finished; count unconfirmed" : "volley complete");
    }

    private Step park(String reason) {
        return finish(Step.PARK, reason);
    }

    private Step finish(Step result, String reason) {
        note = reason;
        step = result;
        return step;
    }
}
