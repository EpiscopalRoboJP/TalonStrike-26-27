package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.vision.PollenCamera;

import java.util.List;

/**
 * Test route: preload feed, individual Garden pickups, optional second feed, clearance park.
 * Not the match autonomous. Simple stays the fallback until the promotion
 * protocol in docs/biobuzz-promotion.md has actually been run.
 *
 * The hive-safe corridor is kept. The park is the direct clearance pose, not
 * the red-wall slam. Fixed shot poses are used first. Webcam 1, when present,
 * may nudge heading toward the upward cell and can pause a feed during a tip.
 * It does not localize the robot.
 */
@Autonomous(name = "Cycle (test)", group = "TeamCode", preselectTeleOp = "BiobuzzTeleop")
public class BiobuzzAutoCycle extends BiobuzzAutoBase {
    private ThroatSensor throat;
    private HiveCellAim aim;
    private PollenCamera gateCamera;
    private GateCameraIndex gateIndex;
    private CycleRoute route;
    private boolean blue;
    private int held;
    private boolean countTrusted = true;
    private String parkTimeLabel = "not checked";

    @Override
    protected Pose2d startPose() {
        return CycleRoute.start(BiobuzzMechanisms.BLUE_SIDE);
    }

    @Override
    protected void onHardwareReady() {
        throat = ThroatSensor.openIfConfigured(hardwareMap);
        if (BiobuzzMechanisms.GATE_CAMERA_INDEX_ENABLED) {
            gateCamera = PollenCamera.openShared(hardwareMap);
            gateIndex = GateCameraIndex.selected(gateCamera, throat != null);
            aim = HiveCellAim.openSeparate(hardwareMap, () -> blue);
        } else {
            aim = HiveCellAim.openIfConfigured(hardwareMap, () -> blue);
        }
        held = BiobuzzMechanisms.preloadCount();
        countTrusted = true;
        stageNote = "NOT PROMOTED. Simple is the match auto.";
    }

    @Override
    protected void onStopActuators() {
        if (aim != null) {
            aim.close();
        }
        if (gateCamera != null) {
            gateCamera.close();
        }
    }

    @Override
    protected void addExtraTelemetry() {
        telemetry.addData("Promoted", "no");
        telemetry.addData("Held", countTrusted ? Integer.toString(held) : "uncertain");
        telemetry.addData("Throat", throat == null ? "absent" : "sensor_color");
        telemetry.addData("Cell camera", aim == null
                ? "absent"
                : (BiobuzzMechanisms.GATE_CAMERA_INDEX_ENABLED
                        ? HiveCellAim.SEPARATE_CAMERA_NAME
                        : HiveCellAim.CAMERA_NAME));
        if (!BiobuzzMechanisms.GATE_CAMERA_INDEX_ENABLED) {
            telemetry.addData("Gate camera", "off");
        } else if (gateIndex == null) {
            telemetry.addData("Gate camera", "not selected");
        } else {
            String blocked = gateIndex.blockReason();
            telemetry.addData("Gate camera", blocked.length() == 0 ? "indexed" : blocked);
        }
        telemetry.addData("Alliance", (route == null ? BiobuzzMechanisms.BLUE_SIDE : blue) ? "blue" : "red");
        telemetry.addData("Park time", parkTimeLabel);
    }

    @Override
    protected void runAuto() {
        try {
            blue = BiobuzzMechanisms.BLUE_SIDE;
            route = new CycleRoute(blue, pose());
            runCycle();
        } catch (CycleRoute.Unsafe error) {
            stageNote = "clearance: " + error.getMessage();
        }
        parkNow(stageNote);
    }

    private void runCycle() {
        double fromShot = BiobuzzMechanisms.MEASURED_PARK_FROM_SHOT_SECONDS;
        if (!move(route.shot(pose(), route.firstShot()), "approach", true, false, fromShot)) {
            return;
        }
        if (!CycleRoute.atPose(pose(), route.firstShot())) {
            stageNote = "first shot pose missed";
            return;
        }
        if (!fits(feedSeconds(), fromShot, pose())) {
            stageNote = "not enough time to feed and park";
            return;
        }
        if (feed("preload", fromShot) != FastFeeder.Result.COMPLETE
                || !collectionAllowed() || !collect()) {
            return;
        }

        Pose2d second = route.secondShot();
        double fromReturn = BiobuzzMechanisms.MEASURED_PARK_FROM_RETURN_SECONDS;
        List<CycleRoute.Step> returning = route.shot(pose(), second);
        if (!fits(Math.max(CycleMotion.sketchSeconds(returning), BiobuzzMechanisms.MEASURED_RETURN_SECONDS),
                fromReturn, second)) {
            stageNote = "not enough time to return and park";
            return;
        }
        if (!move(returning, "return", true, false, fromReturn)) {
            return;
        }
        if (!CycleRoute.atPose(pose(), second)) {
            stageNote = "second shot pose missed";
            return;
        }
        if (!aimSecondShot(second) || !countTrusted || held <= 0) {
            return;
        }
        double fromAim = BiobuzzMechanisms.MEASURED_PARK_FROM_AIM_SECONDS;
        if (fits(feedSeconds(), fromAim, pose())) {
            feed("second", fromAim);
        } else {
            stageNote = "not enough time for the second feed";
        }
    }

    private boolean collectionAllowed() {
        if (throat == null) {
            stageNote = "no throat sensor, skip collection";
            return false;
        }
        if (!countTrusted) {
            stageNote = "count uncertain, skip collection";
            return false;
        }
        if (held >= 4) {
            stageNote = "already holding 4, skip collection";
            return false;
        }
        return true;
    }

    private boolean collect() {
        int before = held;
        double park = BiobuzzMechanisms.MEASURED_PARK_FROM_GARDEN_SECONDS;
        boolean first = true;
        for (CycleRoute.Pickup pickup : route.pickups()) {
            if (held >= 4) {
                break;
            }
            Pose2d now = pose();
            List<CycleRoute.Step> lineup = route.lineup(now, pickup);
            Pose2d aligned = CycleRoute.end(now, lineup);
            List<CycleRoute.Step> push = route.push(aligned, pickup);
            Pose2d engaged = CycleRoute.end(aligned, push);
            List<CycleRoute.Step> retract = route.retract(engaged);
            double seconds = CycleMotion.sketchSeconds(lineup) + CycleMotion.sketchSeconds(push)
                    + CycleMotion.sketchSeconds(retract) + CycleRoute.INTAKE_LEAD_SECONDS
                    + GardenPass.CAP_DWELL_SECONDS + Math.max(0, BiobuzzMechanisms.GARDEN_STUCK_SECONDS);
            if (first) {
                seconds = Math.max(seconds, BiobuzzMechanisms.MEASURED_GARDEN_SECONDS);
                first = false;
            }
            if (!fits(seconds, park, CycleRoute.end(engaged, retract))) {
                stageNote = "not enough time for another pickup and park";
                return held > before;
            }
            if (!move(lineup, "garden lineup", false, false, park)) {
                return false;
            }
            Action livePush = new CycleMotion(this, route, route.push(pose(), pickup),
                    "pickup push", false, true);
            GardenPass pass = new GardenPass(this, throat, livePush);
            if (!runLeg(pass, park, true)) {
                return false;
            }
            if (pass.uncertain) {
                countTrusted = false;
                return false;
            }
            if (pass.gained) {
                held++;
            }
            if (!move(route.retract(pose()), "garden retract", false, false, park)) {
                return false;
            }
        }
        if (held == before) {
            stageNote = route.pickups().isEmpty() ? "no reachable Garden station" : "empty intake";
            return false;
        }
        return true;
    }

    /**
     * Camera absent: keep the fixed pose. Camera open and stable: heading nudge
     * only. Camera open without a stable upward cell: caller parks.
     */
    private boolean aimSecondShot(Pose2d fixed) {
        if (aim == null) {
            stageNote = "fixed shot pose, camera absent";
            return true;
        }
        HiveCellAim.Sample sample = aim.sample();
        if (sample.kind == HiveCellAim.Kind.TIPPING) {
            ElapsedTime pause = new ElapsedTime();
            while (opModeIsActive()
                    && pause.seconds() < BiobuzzMechanisms.TIP_PAUSE_SECONDS
                    && aim.tipInProgress()) {
                commandShot(currentPollenPower(), 0.0, 0.0);
                stageNote = "paused, hive tip";
                refreshFeedback();
                if (!fits(0.0, BiobuzzMechanisms.MEASURED_PARK_FROM_AIM_SECONDS, pose())) {
                    stageNote = "park reserve during hive tip";
                    return false;
                }
            }
            sample = aim.sample();
        }
        if (sample.kind != HiveCellAim.Kind.UPWARD) {
            stageNote = sample.kind == HiveCellAim.Kind.TIPPING
                    ? "uncertain aim, tip still in progress"
                    : "uncertain aim, upward cell not seen";
            return false;
        }
        double nudgeDeg = aim.headingNudgeDeg(sample);
        double heading = fixed.heading.toDouble() + Math.toRadians(nudgeDeg);
        double park = BiobuzzMechanisms.MEASURED_PARK_FROM_AIM_SECONDS;
        List<CycleRoute.Step> turn = route.aim(pose(), heading);
        if (!fits(CycleMotion.sketchSeconds(turn), park, CycleRoute.end(pose(), turn))) {
            stageNote = "not enough time to aim and park";
            return false;
        }
        stageNote = "cell " + sample.name;
        if (!move(turn, "aim", true, false, park)) {
            return false;
        }
        if (!CycleRoute.atPose(pose(), new Pose2d(fixed.position, heading))) {
            stageNote = "aim pose missed";
            return false;
        }
        return true;
    }

    private boolean fits(double nextActionSeconds, double measuredParkSeconds, Pose2d exitPose) {
        double sketch = CycleMotion.sketchSeconds(route.park(exitPose));
        double parkSeconds = BiobuzzMechanisms.parkSeconds(measuredParkSeconds, sketch);
        parkTimeLabel = BiobuzzMechanisms.parkSecondsAreMeasured(measuredParkSeconds, sketch)
                ? "stopwatch" : "SKETCH";
        double remaining = BiobuzzMechanisms.AUTO_PLAN_DEADLINE_SECONDS - autoTimer.seconds();
        return remaining >= nextActionSeconds + parkSeconds + BiobuzzMechanisms.TIME_BUFFER_SECONDS;
    }

    private double feedSeconds() {
        if (BiobuzzMechanisms.MEASURED_FEED_SECONDS >= 0.0) {
            return BiobuzzMechanisms.MEASURED_FEED_SECONDS;
        }
        return BiobuzzMechanisms.FOUR_BALL_FEED_BUDGET_SECONDS;
    }

    private FastFeeder.Result feed(String label, double parkSeconds) {
        FastFeeder feeder = new FastFeeder(() -> !fits(0, parkSeconds, pose()));
        FastFeeder.Result result = feeder.run(this, held, aim, throat, gateIndex);
        if (result == FastFeeder.Result.COMPLETE) {
            held = clampHeld(held - feeder.exited);
        } else {
            countTrusted = false;
        }
        stageNote = label + " feed " + result;
        if (feeder.detail != null && feeder.detail.length() > 0) {
            stageNote = stageNote + " " + feeder.detail;
        }
        return result;
    }

    private Pose2d pose() {
        return drive.localizer.getPose();
    }

    private boolean move(List<CycleRoute.Step> steps, String name, boolean launcher,
            boolean intake, double measuredPark) {
        stage = name;
        return runLeg(new CycleMotion(this, route, steps, name, launcher, intake), measuredPark, true);
    }

    private boolean runLeg(Action action, double measuredPark, boolean reservePark) {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        TelemetryPacket packet = new TelemetryPacket();
        while (opModeIsActive()) {
            if (reservePark && !fits(0.0, measuredPark, pose())) {
                stageNote = "park reserve during " + stage;
                commandShot(0.0, 0.0, 0.0);
                return false;
            }
            if (!action.run(packet)) {
                return true;
            }
            dashboard.sendTelemetryPacket(packet);
            packet = new TelemetryPacket();
        }
        return false;
    }

    private void parkNow(String why) {
        commandShot(0.0, 0.0, 0.0);
        drive.settleEndpoints = false;
        if (!opModeIsActive() || route == null) {
            refreshFeedback();
            return;
        }
        stageNote = why;
        try {
            if (runLeg(new CycleMotion(this, route, route.park(pose()), "park", false, false), 0, false)) {
                stage = "parked";
            }
        } catch (CycleRoute.Unsafe error) {
            stageNote = "park stopped: " + error.getMessage();
        } finally {
            drive.settleEndpoints = false;
            commandShot(0.0, 0.0, 0.0);
            refreshFeedback();
        }
    }

    private static int clampHeld(int count) {
        if (count < 0) {
            return 0;
        }
        if (count > 4) {
            return 4;
        }
        return count;
    }
}
