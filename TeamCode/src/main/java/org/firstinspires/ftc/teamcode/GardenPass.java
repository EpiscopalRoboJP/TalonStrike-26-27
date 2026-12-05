package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * One aligned pickup. Stop advancing once pollen reaches the throat; only a
 * complete present-to-clear passage can count. The caller retracts from live pose.
 */
public final class GardenPass implements Action {
    static final double CAP_DWELL_SECONDS = 0.25;

    private final BiobuzzAutoBase host;
    private final ThroatSensor throat;
    private final Action push;
    private final ElapsedTime phase = new ElapsedTime();
    private boolean started;
    private boolean sawPollen;
    private boolean atCap;

    public boolean gained;
    public boolean uncertain;

    public GardenPass(BiobuzzAutoBase host, ThroatSensor throat, Action push) {
        this.host = host;
        this.throat = throat;
        this.push = push;
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        host.stage = "pickup";
        ThroatSensor.Reading reading = throat == null
                ? ThroatSensor.Reading.UNAVAILABLE : throat.read();
        if (reading == ThroatSensor.Reading.UNAVAILABLE
                || (!started && reading == ThroatSensor.Reading.PRESENT)) {
            return finishUncertain("throat unavailable or occupied before pickup");
        }
        if (!started) {
            started = true;
            phase.reset();
        }
        if (reading == ThroatSensor.Reading.PRESENT) {
            if (!sawPollen) {
                sawPollen = true;
                phase.reset();
            }
            if (phase.seconds() >= BiobuzzMechanisms.GARDEN_STUCK_SECONDS) {
                return finishUncertain("throat stayed blocked, count uncertain");
            }
            return holdIntake();
        }
        if (sawPollen) {
            gained = true;
            return finish();
        }
        if (atCap) {
            return phase.seconds() < CAP_DWELL_SECONDS ? holdIntake() : finish();
        }
        if (phase.seconds() < CycleRoute.INTAKE_LEAD_SECONDS) {
            return holdIntake();
        }

        // The slow motion profile is bounded even when the sensor sees nothing.
        if (push.run(packet)) {
            return true;
        }
        atCap = true;
        phase.reset();
        return holdIntake();
    }

    private boolean holdIntake() {
        host.commandShot(0.0, BiobuzzMechanisms.INTAKE_FEED_POWER, 0.0);
        host.refreshFeedback();
        return true;
    }

    private boolean finishUncertain(String note) {
        uncertain = true;
        host.stageNote = note;
        return finish();
    }

    private boolean finish() {
        host.commandShot(0.0, 0.0, 0.0);
        return false;
    }
}
