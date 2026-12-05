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
    private final boolean launcher;
    private final boolean intake;
    private int index;
    private CycleRoute.Step active;
    private Action follow;

    CycleMotion(BiobuzzAutoBase host, CycleRoute route, List<CycleRoute.Step> steps,
                String stage, boolean launcher, boolean intake) {
        this.host = host;
        this.route = route;
        this.steps = steps;
        this.stage = stage;
        this.launcher = launcher;
        this.intake = intake;
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        host.stage = stage;
        host.setMechanisms(launcher ? host.currentPollenPower() : 0.0,
                intake ? BiobuzzMechanisms.INTAKE_FEED_POWER : 0.0, 0.0);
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
        double result = 0;
        for (CycleRoute.Step step : steps) {
            if (step.turn) {
                result += restToRest(Math.abs(CycleRoute.angleBetween(step.from, step.to)),
                        params.maxAngVel, params.maxAngAccel);
            } else {
                double speed = params.maxWheelVel * 0.5;
                double accel = Math.min(params.maxProfileAccel, -params.minProfileAccel);
                if (step.isPush()) {
                    speed = Math.min(speed, CycleRoute.PUSH_VEL);
                    accel = Math.min(accel, CycleRoute.PUSH_ACCEL);
                } else {
                    result += Math.max(0, Math.min(2.0, params.settleTimeoutSeconds));
                }
                result += restToRest(step.to.position.minus(step.from.position).norm(), speed, accel);
            }
        }
        return result;
    }

    private static double restToRest(double distance, double maxSpeed, double acceleration) {
        if (!(maxSpeed > 0) || !(acceleration > 0)) {
            return Double.POSITIVE_INFINITY;
        }
        double rampDistance = maxSpeed * maxSpeed / acceleration;
        return distance <= rampDistance ? 2 * Math.sqrt(distance / acceleration)
                : 2 * maxSpeed / acceleration + (distance - rampDistance) / maxSpeed;
    }
}
