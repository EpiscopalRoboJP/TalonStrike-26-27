package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import java.util.List;

/** Robot adapter: each checked leg starts at the latest localized pose. */
final class CycleMotion implements Action {
    private final BiobuzzAutoBase host;
    private final CycleRoute route;
    private final List<CycleRoute.Step> steps;
    private final String stage;
    private int index;
    private CycleRoute.Step active;
    private Action follow;

    CycleMotion(BiobuzzAutoBase host, CycleRoute route, List<CycleRoute.Step> steps,
                 String stage) {
        this.host = host;
        this.route = route;
        this.steps = steps;
        this.stage = stage;
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        host.stage = stage;
        while (index < steps.size()) {
            if (follow == null) {
                host.drive.updatePoseEstimate();
                active = route.checkedFrom(steps.get(index), host.drive.localizer.getPose());
                if (CycleRoute.noMotion(active)) {
                    index++;
                    continue;
                }
                host.drive.settleEndpoints = !active.isPush() && !active.turn;
                follow = active.append(host.drive.actionBuilder(active.from)).build();
            } else {
                route.checkFollowing(active, host.drive.localizer.getPose());
            }
            if (follow.run(packet)) {
                host.refreshFeedback();
                return true;
            }
            follow = null;
            index++;
        }
        host.drive.settleEndpoints = false;
        host.drive.updatePoseEstimate();
        host.refreshFeedback();
        return false;
    }

    /** Conservative planning sketch for distinct stop-to-stop legs, not stopwatch data. */
    static double sketchSeconds(List<CycleRoute.Step> steps) {
        MecanumDrive.Params params = MecanumDrive.PARAMS;
        double settle = Math.max(0, Math.min(2.0, params.settleTimeoutSeconds));
        return CycleRoute.sketchSeconds(steps, params.maxWheelVel,
                Math.min(params.maxProfileAccel, -params.minProfileAccel), params.maxAngVel,
                params.maxAngAccel, settle);
    }
}
