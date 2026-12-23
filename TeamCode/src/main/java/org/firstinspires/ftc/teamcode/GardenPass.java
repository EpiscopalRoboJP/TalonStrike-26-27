package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;

/** A straight, capped push. Front-zone pollen stops travel but does not count as held. */
final class GardenPass implements Action {
    static final double CAP_DWELL_SECONDS = 0.25;

    private final BiobuzzAutoBase host;
    private final Action push;
    private final int before;
    private final PollenCount count = new PollenCount(System.nanoTime());
    private long capSince;
    private long frontSince;
    private long lastFrontFrame;
    boolean stuck;
    boolean uncertain;

    GardenPass(BiobuzzAutoBase host, Action push, int before) {
        this.host = host;
        this.push = push;
        this.before = before;
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        PollenCount.Sample sample = host.pollen();
        long now = System.nanoTime();
        if (sample == null || !sample.fresh(now)) {
            uncertain = true;
            return stop();
        }
        int storage = count.observe(now, sample);
        if (storage > before) {
            return stop();
        }
        if (sample.front > 0) {
            if (frontSince == 0) {
                frontSince = now;
                lastFrontFrame = sample.timestamp;
            }
            if (now - frontSince >= FastFeeder.PASSAGE_TIMEOUT_NANOS) {
                stuck = storage == before && sample.timestamp > lastFrontFrame;
                uncertain = !stuck;
                return stop();
            }
            return hold();
        }
        if (frontSince != 0 && capSince == 0) {
            // The push was interrupted: keep the intake on without restarting the old follow.
            capSince = now;
        }
        frontSince = 0;
        if (capSince != 0) {
            if ((now - capSince) * 1e-9 < CAP_DWELL_SECONDS) {
                return hold();
            }
            uncertain = storage != before;
            return stop();
        }
        if (push.run(packet)) {
            return true;
        }
        capSince = now;
        return hold();
    }

    private boolean hold() {
        host.stopDrive();
        host.stage = "pickup settling";
        host.refreshFeedback();
        return true;
    }

    private boolean stop() {
        host.stopDrive();
        return false;
    }
}
