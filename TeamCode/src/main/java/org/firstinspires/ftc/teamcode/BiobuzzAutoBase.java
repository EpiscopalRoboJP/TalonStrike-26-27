package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.vision.GatePocketVision;
import org.firstinspires.ftc.teamcode.vision.PollenCamera;
import org.firstinspires.ftc.teamcode.vision.PollenVisionProcessor;

import java.util.List;

/** Shared runner for the Driver Station autonomous choices. */
public abstract class BiobuzzAutoBase extends LinearOpMode {
    private static final PoseVelocity2d STOP = new PoseVelocity2d(new Vector2d(0, 0), 0);
    private static final double POLLEN_CONFIRM_SECONDS = 0.5;

    private final ElapsedTime timer = new ElapsedTime();
    private final BiobuzzMechanisms.LauncherSpeedTracker launcherSpeed =
            new BiobuzzMechanisms.LauncherSpeedTracker();
    private final GatePocketIndex gateIndex = new GatePocketIndex();
    private DcMotorEx launcher;
    private CRServo intake;
    private CRServo gate;
    private PollenCamera camera;
    private RgbIndicator indicator;
    private CycleRoute route;
    MecanumDrive drive;
    String stage = "init";
    private String note = "";
    private double parkFloor = -1;
    private double launcherTicks;
    private boolean launcherReady;
    private boolean shakeUsed;
    private long nextTelemetry;
    private String lastLoggedStage;
    private String lastLoggedNote;

    protected abstract CycleRoute.Mode mode();

    protected boolean blueSide() {
        return BiobuzzMechanisms.BLUE_SIDE;
    }

    protected void onInitLoop() {
    }

    @Override
    public final void runOpMode() {
        try {
            AutoTuningStore.loadOnce();
            initHardware();
            while (opModeInInit()) {
                onInitLoop();
                updateTuning();
                refreshFeedback();
                idle();
            }
            if (!opModeIsActive()) {
                return;
            }

            timer.reset();
            shakeUsed = false;
            Pose2d start = CycleRoute.start(mode(), blueSide());
            drive.localizer.setPose(start);
            intake.setPower(BiobuzzMechanisms.INTAKE_FEED_POWER);
            try {
                route = new CycleRoute(mode(), blueSide(), start);
                runSelectedRoute();
            } catch (CycleRoute.Unsafe error) {
                note = error.getMessage();
            } finally {
                stopShot();
                stopDrive();
            }
            park();
            while (opModeIsActive() && timer.seconds() < AutoProfile.PARTY_UNTIL_SECONDS) {
                refreshFeedback();
                idle();
            }
        } finally {
            try {
                stopShot();
                stopDrive();
                if (intake != null) {
                    intake.setPower(0);
                }
                if (indicator != null) {
                    indicator.off();
                }
            } finally {
                if (camera != null) {
                    camera.close();
                }
            }
        }
    }

    private void initHardware() {
        intake = hardwareMap.get(CRServo.class, "Intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setPower(0);
        launcher = hardwareMap.get(DcMotorEx.class, "Laucher");
        launcher.setDirection(DcMotor.Direction.FORWARD);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        gate = hardwareMap.get(CRServo.class, "Gate");
        stopShot();
        drive = new MecanumDrive(hardwareMap, CycleRoute.start(mode(), blueSide()));
        indicator = RgbIndicator.attach(hardwareMap);
        if (mode() != CycleRoute.Mode.PARK) {
            camera = PollenCamera.openMatch(hardwareMap, null);
        }
    }

    private void runSelectedRoute() {
        if (mode() == CycleRoute.Mode.PARK) {
            return;
        }
        parkFloor = BiobuzzMechanisms.MEASURED_PARK_FROM_SHOT_SECONDS;
        if (mode() == CycleRoute.Mode.DELAY) {
            stage = "wait";
            while (opModeIsActive() && timer.seconds() < AutoProfile.DELAY_SECONDS
                    && fits(0, pose())) {
                refreshFeedback();
                idle();
            }
        }
        if (!opModeIsActive()) {
            return;
        }
        if (!moveToShot(route.firstShot(), "approach")
                || !feed(route.firstShot(), BiobuzzMechanisms.preloadCount())) {
            return;
        }
        if (route.pickups().isEmpty()) {
            return;
        }

        parkFloor = BiobuzzMechanisms.MEASURED_PARK_FROM_GARDEN_SECONDS;
        int collected = collect();
        if (mode() != CycleRoute.Mode.CYCLE || collected <= 0 || !opModeIsActive()) {
            return;
        }
        Pose2d shot = route.secondShot();
        double returnFloor = BiobuzzMechanisms.MEASURED_PARK_FROM_RETURN_SECONDS;
        List<CycleRoute.Step> returning = route.shot(pose(), shot);
        double returnTime = Math.max(CycleMotion.sketchSeconds(returning),
                BiobuzzMechanisms.MEASURED_RETURN_SECONDS);
        if (!fits(returnTime, shot, returnFloor)
                || !move(returning, "return", true) || !CycleRoute.atPose(pose(), shot)) {
            note = "return missed pose or park reserve";
            return;
        }
        parkFloor = returnFloor;
        feed(shot, collected);
    }

    private boolean moveToShot(Pose2d shot, String label) {
        List<CycleRoute.Step> steps = route.shot(pose(), shot);
        if (!fits(CycleMotion.sketchSeconds(steps), shot)) {
            note = label + ": insufficient park reserve";
            return false;
        }
        if (!steps.isEmpty() && !move(steps, label, true)) {
            return false;
        }
        if (!CycleRoute.atPose(pose(), shot)) {
            note = label + ": shot pose missed (" + drive.lastSettleResult + ")";
            return false;
        }
        return true;
    }

    private boolean feed(Pose2d shot, int limit) {
        stage = "feed";
        stopDrive();
        FastFeeder feeder = new FastFeeder(limit, System.nanoTime());
        double cutoff = mode() == CycleRoute.Mode.DELAY ? AutoProfile.DELAY_SHOOT_CUTOFF_SECONDS
                : BiobuzzMechanisms.SHOOT_CUTOFF_SECONDS;
        double onePocket = GatePocketIndex.MAX_INDEX_SECONDS
                + FastFeeder.PASSAGE_TIMEOUT_NANOS * 1e-9;
        double measured = BiobuzzMechanisms.MEASURED_FEED_SECONDS;
        if (measured > 0) {
            onePocket = Math.max(onePocket, measured / PollenCount.CAPACITY);
        }
        try {
            while (opModeIsActive() && timer.seconds() < cutoff && fits(0, pose())) {
                PollenCount.Sample sample = pollen();
                GatePocketVision.Reading gateFrame = camera == null ? null : camera.gateReading();
                long now = System.nanoTime();
                GatePocketIndex.State gateState = gateIndex.state();
                double gatePower = 0;
                if (gateState == GatePocketIndex.State.MOVING || gateState == GatePocketIndex.State.SETTLING) {
                    gatePower = gateIndex.updateAutomatic(false, gateFrame, now);
                    gateState = gateIndex.state();
                } else if (gateState != GatePocketIndex.State.FAULT
                        && !GatePocketIndex.usable(gateFrame, now)) {
                    gateState = GatePocketIndex.State.VISION_LOST;
                }
                launcher.setPower(feeder.launcherOn() ? BiobuzzMechanisms.pollenPower(hardwareMap) : 0);
                updateLauncher();
                boolean timed = feeder.timed() || gateState == GatePocketIndex.State.VISION_LOST
                        || sample == null || !sample.fresh(now);
                double nextFeed = timed ? FastFeeder.timedFeedSeconds() + FastFeeder.timedRecoverySeconds()
                        : onePocket;
                FastFeeder.Step step = feeder.update(now, sample, launcherReady, gateState,
                        fits(nextFeed, pose()) && timer.seconds() + nextFeed <= cutoff);
                note = feeder.note();
                if (step == FastFeeder.Step.COMPLETE || step == FastFeeder.Step.PARK) {
                    if (gateIndex.state() == GatePocketIndex.State.FAULT) {
                        note = gateIndex.status();
                    }
                    // Without confirmed counts, skip Garden collection and park.
                    return step == FastFeeder.Step.COMPLETE && !feeder.timed();
                }
                if (step == FastFeeder.Step.START_INDEX) {
                    gatePower = gateIndex.updateAutomatic(true, gateFrame, System.nanoTime());
                } else if (step == FastFeeder.Step.TIMED_FEED) {
                    gatePower = BiobuzzMechanisms.GATE_POWER;
                } else if (step == FastFeeder.Step.SHAKE) {
                    stopShot();
                    boolean recovered = shake(cutoff) && CycleRoute.atPose(pose(), shot);
                    feeder.finishShake(System.nanoTime(), recovered);
                    stage = "feed";
                }
                gate.setPower(gatePower);
                drive.updatePoseEstimate();
                refreshFeedback();
                idle();
            }
            note = "feed cutoff or park reserve";
            return false;
        } finally {
            stopShot();
        }
    }

    private int collect() {
        stage = "garden";
        int initial = awaitStorage();
        int held = initial;
        for (CycleRoute.Pickup pickup : route.pickups()) {
            if (held < 0 || held >= PollenCount.CAPACITY || !opModeIsActive()) {
                break;
            }
            Pose2d from = pose();
            List<CycleRoute.Step> lineup = route.lineup(from, pickup);
            Pose2d aligned = CycleRoute.end(from, lineup);
            List<CycleRoute.Step> push = route.push(aligned, pickup);
            Pose2d cap = CycleRoute.end(aligned, push);
            List<CycleRoute.Step> retract = route.retract(cap);
            double seconds = CycleMotion.sketchSeconds(lineup) + CycleMotion.sketchSeconds(push)
                    + CycleMotion.sketchSeconds(retract) + FastFeeder.PASSAGE_TIMEOUT_NANOS * 1e-9;
            if (!fits(Math.max(seconds, BiobuzzMechanisms.MEASURED_GARDEN_SECONDS),
                    CycleRoute.end(cap, retract))) {
                note = "not enough time for another pickup";
                break;
            }
            if (!move(lineup, "garden lineup", true)) {
                return 0;
            }
            int before = awaitStorage();
            if (before < 0 || before >= PollenCount.CAPACITY) {
                return before >= PollenCount.CAPACITY && before > initial ? before : 0;
            }
            GardenPass pass = new GardenPass(this,
                    new CycleMotion(this, route, route.push(pose(), pickup), "pickup push"), before);
            if (!runLeg(pass, true) || !move(route.retract(pose()), "garden retract", true)) {
                return 0;
            }
            if (pass.uncertain) {
                note = "pickup count uncertain";
                return 0;
            }
            PollenCount.Sample afterRetract = awaitBay(pass.stuck);
            if (afterRetract == null || afterRetract.storage < before) {
                note = "pickup count uncertain";
                return 0;
            }
            held = afterRetract.storage;
            if (pass.stuck && held == before && afterRetract.front > 0) {
                if (!shake(BiobuzzMechanisms.AUTO_PLAN_DEADLINE_SECONDS)) {
                    note = "intake blocked; shake unavailable";
                    return 0;
                }
                held = awaitStorage();
                if (held <= before) {
                    note = "pollen still stuck at intake";
                    return 0;
                }
                break;
            }
        }
        return held > initial && initial >= 0 ? held : 0;
    }

    private int awaitStorage() {
        PollenCount.Sample sample = awaitBay(false);
        return sample == null ? -1 : sample.storage;
    }

    private PollenCount.Sample awaitBay(boolean requireFrontConfirmation) {
        long start = System.nanoTime();
        PollenCount count = new PollenCount(start);
        while (opModeIsActive() && (System.nanoTime() - start) * 1e-9 < POLLEN_CONFIRM_SECONDS
                && fits(0, pose())) {
            PollenCount.Sample sample = pollen();
            int visible = count.observe(System.nanoTime(), sample);
            if (visible >= 0 && (!requireFrontConfirmation || count.frontPresence() >= 0)) {
                return sample;
            }
            refreshFeedback();
            idle();
        }
        return null;
    }

    private boolean shake(double cutoff) {
        if (shakeUsed) {
            return false;
        }
        List<CycleRoute.Step> steps = route.recoveryShake(pose());
        double seconds = CycleMotion.sketchSeconds(steps) + FastFeeder.PASSAGE_TIMEOUT_NANOS * 1e-9;
        if (steps.isEmpty() || !fits(seconds, CycleRoute.end(pose(), steps))
                || timer.seconds() + seconds >= cutoff) {
            return false;
        }
        shakeUsed = true;
        return move(steps, "pollen shake", true);
    }

    private boolean fits(double actionSeconds, Pose2d exit) {
        return fits(actionSeconds, exit, parkFloor);
    }

    private boolean fits(double actionSeconds, Pose2d exit, double measuredPark) {
        double sketch = CycleMotion.sketchSeconds(route.park(exit));
        double parkSeconds = BiobuzzMechanisms.parkSeconds(measuredPark, sketch);
        return BiobuzzMechanisms.AUTO_PLAN_DEADLINE_SECONDS - timer.seconds()
                >= actionSeconds + parkSeconds + BiobuzzMechanisms.TIME_BUFFER_SECONDS;
    }

    private boolean move(List<CycleRoute.Step> steps, String label, boolean reserve) {
        stage = label;
        return runLeg(new CycleMotion(this, route, steps, label), reserve);
    }

    private boolean runLeg(Action motion, boolean reserve) {
        try {
            while (opModeIsActive()) {
                if (reserve && !fits(0, pose())) {
                    note = "park reserve during " + stage;
                    return false;
                }
                TelemetryPacket packet = new TelemetryPacket();
                if (!motion.run(packet)) {
                    return true;
                }
                FtcDashboard.getInstance().sendTelemetryPacket(packet);
            }
            return false;
        } finally {
            stopDrive();
        }
    }

    private void park() {
        if (route == null || !opModeIsActive()) {
            return;
        }
        try {
            if (move(route.park(pose()), "park", false)) {
                stage = "parked";
            }
        } catch (CycleRoute.Unsafe error) {
            note = "park stopped: " + error.getMessage();
        }
    }

    private Pose2d pose() {
        return drive.localizer.getPose();
    }

    PollenCount.Sample pollen() {
        PollenVisionProcessor.Reading reading = camera == null ? null : camera.pollenReading();
        return reading == null ? null : new PollenCount.Sample(reading.timestamp,
                reading.result.frontCount, reading.result.storageCount);
    }

    void stopDrive() {
        if (drive != null) {
            drive.settleEndpoints = false;
            drive.setDrivePowers(STOP);
            drive.updatePoseEstimate();
        }
    }

    private void stopShot() {
        if (gate != null) {
            gate.setPower(0);
        }
        if (launcher != null) {
            launcher.setPower(0);
        }
        launcherReady = false;
    }

    private void updateLauncher() {
        launcherTicks = Math.abs(launcher.getVelocity());
        launcherReady = launcherSpeed.atShootSpeed(launcher.getPower(),
                BiobuzzMechanisms.pollenPower(hardwareMap), launcherTicks);
    }

    private void updateTuning() {
        if (BiobuzzMechanisms.SAVE_TUNING_TO_HUB) {
            BiobuzzMechanisms.SAVE_TUNING_TO_HUB = false;
            AutoTuningStore.saveCurrent();
        }
        if (BiobuzzMechanisms.CLEAR_SAVED_TUNING) {
            BiobuzzMechanisms.CLEAR_SAVED_TUNING = false;
            AutoTuningStore.clearSaved();
        }
    }

    void refreshFeedback() {
        long now = System.nanoTime();
        if (now < nextTelemetry) {
            return;
        }
        nextTelemetry = now + 100_000_000L;
        Pose2d pose = pose();
        telemetry.addData("Stage", stage);
        telemetry.addData("Note", note);
        telemetry.addData("Tuning", AutoTuningStore.statusLabel());
        telemetry.addData("Alliance", blueSide() ? "blue" : "red");
        if (mode() == CycleRoute.Mode.PARK) {
            telemetry.addData("Start", blueSide() ? "D1 (A)" : "C6 (B)");
        }
        telemetry.addData("Auto time", "%.1f s", opModeIsActive() ? timer.seconds() : 0);
        telemetry.addData("Launcher", "%.2f power  %.0f ticks/s", launcher.getPower(), launcherTicks);
        telemetry.addData("Gate", "%s (power %+.2f)", gateIndex.status(), gate.getPower());
        PollenCount.Sample pollen = pollen();
        telemetry.addData("Pollen", pollen == null ? "no fresh reading"
                : "front " + pollen.front + "  storage " + pollen.storage);
        telemetry.addData("Camera", camera == null ? "unavailable" : camera.state());
        telemetry.addData("Pose", "%.1f, %.1f @ %.1f°", pose.position.x, pose.position.y,
                Math.toDegrees(pose.heading.toDouble()));
        if (!stage.equals(lastLoggedStage) || !note.equals(lastLoggedNote)) {
            android.util.Log.i("BiobuzzAuto", mode() + " " + stage + ": " + note
                    + "; flywheel=" + launcher.getPower() + " gate=" + gate.getPower()
                    + "; storage=" + (pollen == null ? "unavailable" : pollen.storage));
            lastLoggedStage = stage;
            lastLoggedNote = note;
        }
        if (indicator != null) {
            boolean moving = Math.abs(drive.leftFront.getPower()) > BiobuzzMechanisms.MOVE_COMMAND
                    || Math.abs(drive.leftBack.getPower()) > BiobuzzMechanisms.MOVE_COMMAND
                    || Math.abs(drive.rightFront.getPower()) > BiobuzzMechanisms.MOVE_COMMAND
                    || Math.abs(drive.rightBack.getPower()) > BiobuzzMechanisms.MOVE_COMMAND;
            indicator.update(moving, intake.getPower() != 0, launcher.getPower() != 0,
                    false, false, false, launcherReady, stage.equals("parked") || stage.equals("wait"));
        }
        telemetry.update();
    }
}
