package org.firstinspires.ftc.teamcode;

import android.graphics.Bitmap;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.vision.GateFrameCapture;
import org.firstinspires.ftc.teamcode.vision.GateSweepCamera;
import org.firstinspires.ftc.teamcode.vision.GateSweepModel;
import org.json.JSONObject;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Bench-only positional gate servo control and camera sweep.
 *
 * This OpMode expects the Gate servo to be reprogrammed to positional
 * (360 degree / multi-turn) mode and accessed as a Servo, not a CRServo.
 * It does not change the match code. Do not run match OpModes while the
 * physical Gate servo is in positional mode.
 *
 * It jogs the servo in precise steps, sweeps the full range in 10 degree
 * steps in both directions, captures bursts from Webcam 1, and saves JPEGs
 * plus a CSV labeled with the commanded servo angle.
 */
@TeleOp(name = "Gate Servo Sweep", group = "TeamCode")
@Config
public class GateServoBench extends LinearOpMode {
    public static double SWEEP_STEP_DEG = 10.0;
    private static final double SWEEP_SETTLE_SECONDS = 0.65;
    private static final double MANUAL_SETTLE_SECONDS = 0.35;
    private static final double FRAME_TIMEOUT_SECONDS = 1.5;
    private static final int BURST_FRAMES = 5;
    private static final int JPEG_QUALITY = 92;
    private static final double[] JOG_STEPS = {0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0};
    private static final int DEFAULT_JOG_STEP_INDEX = 3;

    private Servo gate;
    private GateServoAxis axis;
    private GateSweepCamera camera;
    private GateFrameCapture capture;

    private double targetAngleDeg;
    private double commandedPosition;
    private int jogStepIndex = DEFAULT_JOG_STEP_INDEX;
    private String status = "ready";
    private String storeStatus = "";
    private String modelStatus;

    private boolean sweepRunning;
    private boolean poseStarted;
    private boolean waitingForFrames;
    private List<GateServoAxis.SweepPose> sweepPlan;
    private int sweepIndex;
    private double sweepStepDeg;
    private boolean manualPending;

    private final ElapsedTime settleTimer = new ElapsedTime();
    private final ElapsedTime burstTimer = new ElapsedTime();
    private final ElapsedTime manualTimer = new ElapsedTime();

    private String runId;
    private File runFolder;
    private BufferedWriter csv;
    private int manualCaptureIndex;

    private boolean prevA;
    private boolean prevB;
    private boolean prevX;
    private boolean prevY;
    private boolean prevLeft;
    private boolean prevRight;
    private boolean prevUp;
    private boolean prevDown;
    private boolean prevLeftBumper;
    private boolean prevRightBumper;
    private boolean prevBack;

    @Override
    public void runOpMode() {
        axis = new GateServoAxis(GateServoStore.load());
        storeStatus = GateServoStore.status();
        try {
            gate = hardwareMap.get(Servo.class, "Gate");
        } catch (RuntimeException exception) {
            gate = null;
            status = "Gate missing or not configured as Servo";
        }
        GateSweepModel model = null;
        File modelFile = AppUtil.getInstance().getSettingsFile(GateSweepModel.FILE_NAME);
        modelStatus = "model file missing";
        if (modelFile.isFile()) {
            try {
                model = GateSweepModel.load(modelFile);
                modelStatus = "loaded";
            } catch (IOException exception) {
                modelStatus = exception.getMessage();
            }
        }
        camera = GateSweepCamera.open(hardwareMap, model);
        capture = camera == null ? null : camera.capture();
        targetAngleDeg = axis.clampAngle(0.0);
        commandedPosition = axis.positionForAngle(targetAngleDeg);

        while (!isStarted() && !isStopRequested()) {
            showInitTelemetry();
            sleep(50);
        }
        if (isStopRequested()) {
            closeAll();
            return;
        }
        if (gate != null) {
            commandTarget();
        }
        settleTimer.reset();

        while (opModeIsActive()) {
            readInput();
            updateSweep();
            updateManualCapture();
            showTelemetry();
            sleep(20);
        }
        stopSweep("stopped");
        closeAll();
    }

    private void readInput() {
        boolean a = gamepad1.a;
        boolean b = gamepad1.b;
        boolean x = gamepad1.x;
        boolean y = gamepad1.y;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean leftBumper = gamepad1.left_bumper;
        boolean rightBumper = gamepad1.right_bumper;
        boolean back = gamepad1.back;

        if (leftBumper && !prevLeftBumper) {
            jogStepIndex = Math.max(0, jogStepIndex - 1);
            status = String.format(Locale.US, "jog step %.2f deg", currentStep());
        }
        if (rightBumper && !prevRightBumper) {
            jogStepIndex = Math.min(JOG_STEPS.length - 1, jogStepIndex + 1);
            status = String.format(Locale.US, "jog step %.2f deg", currentStep());
        }
        if (left && !prevLeft) {
            jog(-currentStep());
        }
        if (right && !prevRight) {
            jog(currentStep());
        }
        if (up && !prevUp) {
            jog(-10.0);
        }
        if (down && !prevDown) {
            jog(10.0);
        }
        if (b && !prevB) {
            startManualCapture();
        }
        if (y && !prevY) {
            setZeroHere();
        }
        if (x && !prevX) {
            flipDirection();
        }
        if (a && !prevA) {
            toggleSweep();
        }
        if (back && !prevBack) {
            stopSweep("paused at pose " + sweepIndex);
        }

        prevA = a;
        prevB = b;
        prevX = x;
        prevY = y;
        prevLeft = left;
        prevRight = right;
        prevUp = up;
        prevDown = down;
        prevLeftBumper = leftBumper;
        prevRightBumper = rightBumper;
        prevBack = back;
    }

    private double currentStep() {
        return JOG_STEPS[jogStepIndex];
    }

    private void jog(double deltaDeg) {
        if (gate == null) {
            status = "Gate servo missing";
            return;
        }
        stopSweep("paused");
        double before = targetAngleDeg;
        targetAngleDeg = axis.clampAngle(targetAngleDeg + deltaDeg);
        commandTarget();
        settleTimer.reset();
        if (Math.abs(targetAngleDeg - before) < 1e-9) {
            status = "angle limit reached";
        } else {
            status = String.format(Locale.US, "target %+.2f deg", targetAngleDeg);
        }
    }

    private void toggleSweep() {
        if (gate == null) {
            status = "Gate servo missing";
            return;
        }
        if (capture == null) {
            status = "Webcam 1 missing; sweep needs camera";
            return;
        }
        if (sweepRunning) {
            stopSweep("sweep paused at pose " + sweepIndex);
            return;
        }
        if (capture.framesSeen() <= 0) {
            status = "camera not ready; wait for preview";
            return;
        }
        if (sweepPlan == null || sweepIndex >= sweepPlan.size()) {
            closeLog();
            if (!ensureLogOpen()) {
                return;
            }
            double requestedStep = SWEEP_STEP_DEG;
            sweepStepDeg = Double.isNaN(requestedStep) || Double.isInfinite(requestedStep)
                    ? 10.0 : GateServoAxis.clamp(requestedStep, 0.5, 90.0);
            sweepPlan = axis.sweep(sweepStepDeg, true);
            sweepIndex = 0;
        }
        manualPending = false;
        capture.cancelBurst();
        sweepRunning = true;
        startPose(sweepIndex);
        status = "sweep running";
    }

    private void startPose(int index) {
        if (sweepPlan == null || index < 0 || index >= sweepPlan.size()) {
            return;
        }
        GateServoAxis.SweepPose pose = sweepPlan.get(index);
        targetAngleDeg = axis.clampAngle(pose.angleDeg);
        commandTarget();
        settleTimer.reset();
        waitingForFrames = false;
        poseStarted = true;
    }

    private void updateSweep() {
        if (!sweepRunning || sweepPlan == null) {
            return;
        }
        if (sweepIndex >= sweepPlan.size()) {
            sweepRunning = false;
            status = "sweep done";
            return;
        }
        if (!poseStarted) {
            startPose(sweepIndex);
            return;
        }
        GateServoAxis.SweepPose pose = sweepPlan.get(sweepIndex);
        if (!waitingForFrames) {
            if (settleTimer.seconds() >= SWEEP_SETTLE_SECONDS) {
                capture.requestBurst(BURST_FRAMES);
                burstTimer.reset();
                waitingForFrames = true;
            }
            return;
        }
        if (capture.burstComplete() || burstTimer.seconds() >= FRAME_TIMEOUT_SECONDS) {
            List<GateFrameCapture.CapturedFrame> frames = capture.takeBurst();
            String prefix = String.format(Locale.US, "pose_%03d_%s", sweepIndex, pose.leg);
            saveFrames(prefix, pose.index, pose.leg, pose.angleDeg, frames);
            waitingForFrames = false;
            poseStarted = false;
            sweepIndex++;
            if (sweepIndex >= sweepPlan.size()) {
                sweepRunning = false;
                status = String.format(Locale.US, "sweep done: %d poses", sweepPlan.size());
                flushCsv();
            } else {
                startPose(sweepIndex);
            }
        }
    }

    private void startManualCapture() {
        stopSweep("paused");
        if (capture == null) {
            status = "Webcam 1 missing";
            return;
        }
        if (capture.framesSeen() <= 0) {
            status = "camera not ready; wait for preview";
            return;
        }
        manualPending = true;
        manualTimer.reset();
        status = "manual capture settling";
    }

    private void updateManualCapture() {
        if (!manualPending || capture == null) {
            return;
        }
        if (!waitingForFrames) {
            if (manualTimer.seconds() < MANUAL_SETTLE_SECONDS) {
                return;
            }
            capture.requestBurst(BURST_FRAMES);
            burstTimer.reset();
            waitingForFrames = true;
            return;
        }
        if (capture.burstComplete() || burstTimer.seconds() >= FRAME_TIMEOUT_SECONDS) {
            List<GateFrameCapture.CapturedFrame> frames = capture.takeBurst();
            String prefix = String.format(Locale.US, "manual_%03d", manualCaptureIndex);
            saveFrames(prefix, manualCaptureIndex, "manual", targetAngleDeg, frames);
            manualCaptureIndex++;
            manualPending = false;
            waitingForFrames = false;
            status = "manual capture saved";
        }
    }

    private void stopSweep(String reason) {
        boolean wasActive = sweepRunning || waitingForFrames || manualPending;
        sweepRunning = false;
        waitingForFrames = false;
        manualPending = false;
        poseStarted = false;
        if (capture != null) {
            capture.cancelBurst();
        }
        if (reason != null && wasActive) {
            status = reason;
        }
    }

    private void commandTarget() {
        targetAngleDeg = axis.clampAngle(targetAngleDeg);
        commandedPosition = axis.positionForAngle(targetAngleDeg);
        if (gate != null) {
            gate.setPosition(commandedPosition);
        }
    }

    private void setZeroHere() {
        if (gate == null) {
            status = "Gate servo missing";
            return;
        }
        stopSweep("paused");
        GateServoAxis.Config config = axis.config();
        config.zeroPosition = commandedPosition;
        axis = new GateServoAxis(config);
        targetAngleDeg = 0.0;
        commandTarget();
        sweepPlan = null;
        sweepIndex = 0;
        closeLog();
        GateServoStore.save(axis.config());
        storeStatus = GateServoStore.status();
        status = String.format(Locale.US, "zero set at servo pos %.4f; %s", commandedPosition, storeStatus);
    }

    private void flipDirection() {
        if (gate == null) {
            status = "Gate servo missing";
            return;
        }
        stopSweep("paused");
        double currentPosition = commandedPosition;
        GateServoAxis.Config config = axis.config();
        config.direction = -config.direction;
        axis = new GateServoAxis(config);
        targetAngleDeg = axis.angleForPosition(currentPosition);
        commandTarget();
        sweepPlan = null;
        sweepIndex = 0;
        closeLog();
        GateServoStore.save(axis.config());
        storeStatus = GateServoStore.status();
        status = String.format(Locale.US, "direction %+d; %s", axis.config().direction, storeStatus);
    }

    private boolean ensureLogOpen() {
        if (csv != null) {
            return true;
        }
        try {
            File anchor = AppUtil.getInstance().getSettingsFile("gate_sweep_anchor");
            File parent = anchor.getParentFile();
            if (parent == null) {
                parent = new File(".");
            }
            if (!parent.exists()) {
                parent.mkdirs();
            }
            SimpleDateFormat format = new SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US);
            runId = "gate_sweep_" + format.format(new Date());
            runFolder = new File(parent, runId);
            if (!runFolder.exists() && !runFolder.mkdirs()) {
                status = "cannot create " + runFolder.getAbsolutePath();
                runFolder = null;
                runId = null;
                return false;
            }
            csv = new BufferedWriter(new FileWriter(new File(runFolder, "sweep.csv"), false));
            csv.write("run_id,pose_index,leg,pose_angle_signed_deg,pose_angle_wrapped_deg,"
                    + "servo_position,frame_index,frame_timestamp_ns,frame_file\n");
            csv.flush();
            writeMeta();
            status = "logging to " + runFolder.getName();
            return true;
        } catch (IOException exception) {
            status = "log open error: " + exception.getMessage();
            csv = null;
            runFolder = null;
            runId = null;
            return false;
        }
    }

    private void writeMeta() {
        if (runFolder == null) {
            return;
        }
        try {
            JSONObject meta = new JSONObject();
            meta.put("run_id", runId);
            meta.put("created_unix_ms", System.currentTimeMillis());
            if (sweepPlan != null) {
                meta.put("sweep_step_deg", sweepStepDeg);
            }
            meta.put("sweep_settle_seconds", SWEEP_SETTLE_SECONDS);
            meta.put("burst_frames", BURST_FRAMES);
            meta.put("jpeg_quality", JPEG_QUALITY);
            GateServoAxis.Config config = axis.config();
            meta.put("zero_position", config.zeroPosition);
            meta.put("degrees_per_unit", config.degreesPerUnit);
            meta.put("direction", config.direction);
            meta.put("min_position", config.minPosition);
            meta.put("max_position", config.maxPosition);
            meta.put("min_angle_deg", axis.minAngleDeg());
            meta.put("max_angle_deg", axis.maxAngleDeg());
            meta.put("frame_width", capture == null ? 0 : capture.width());
            meta.put("frame_height", capture == null ? 0 : capture.height());
            FileWriter writer = new FileWriter(new File(runFolder, "meta.json"));
            try {
                writer.write(meta.toString(2));
            } finally {
                writer.close();
            }
        } catch (Exception exception) {
            status = "meta error: " + exception.getMessage();
        }
    }

    private void saveFrames(
            String prefix,
            int poseIndex,
            String leg,
            double angleSignedDeg,
            List<GateFrameCapture.CapturedFrame> frames) {
        if (!ensureLogOpen()) {
            return;
        }
        double servoPosition = axis.positionForAngle(angleSignedDeg);
        if (frames == null || frames.isEmpty()) {
            writeCsvRow(poseIndex, leg, angleSignedDeg, servoPosition, -1, 0L, "");
            flushCsv();
            status = "no camera frames at pose " + poseIndex;
            return;
        }
        for (int i = 0; i < frames.size(); i++) {
            GateFrameCapture.CapturedFrame frame = frames.get(i);
            String name = prefix + "_" + i + ".jpg";
            File file = new File(runFolder, name);
            try {
                saveJpeg(frame, file);
            } catch (IOException exception) {
                status = "jpeg error: " + exception.getMessage();
                continue;
            }
            writeCsvRow(poseIndex, leg, angleSignedDeg, servoPosition, i, frame.timestampNanos, name);
        }
        flushCsv();
    }

    private void writeCsvRow(
            int poseIndex,
            String leg,
            double angleSignedDeg,
            double servoPosition,
            int frameIndex,
            long timestampNanos,
            String frameFile) {
        if (csv == null) {
            return;
        }
        try {
            csv.write(String.format(
                    Locale.US,
                    "%s,%d,%s,%.4f,%.4f,%.6f,%d,%d,%s%n",
                    runId,
                    poseIndex,
                    leg,
                    angleSignedDeg,
                    GateServoAxis.wrap360(angleSignedDeg),
                    servoPosition,
                    frameIndex,
                    timestampNanos,
                    frameFile));
        } catch (IOException exception) {
            status = "csv error: " + exception.getMessage();
        }
    }

    private void flushCsv() {
        if (csv == null) {
            return;
        }
        try {
            csv.flush();
        } catch (IOException exception) {
            status = "csv flush error: " + exception.getMessage();
        }
    }

    private void closeLog() {
        if (csv != null) {
            try {
                csv.flush();
                csv.close();
            } catch (IOException exception) {
                status = "csv close error: " + exception.getMessage();
            }
            csv = null;
        }
        runFolder = null;
        runId = null;
    }

    private static void saveJpeg(GateFrameCapture.CapturedFrame frame, File output) throws IOException {
        int count = frame.width * frame.height;
        int[] pixels = new int[count];
        byte[] rgb = frame.rgb;
        for (int i = 0, j = 0; i < count; i++, j += 3) {
            int red = rgb[j] & 0xff;
            int green = rgb[j + 1] & 0xff;
            int blue = rgb[j + 2] & 0xff;
            pixels[i] = 0xff000000 | (red << 16) | (green << 8) | blue;
        }
        Bitmap bitmap = Bitmap.createBitmap(pixels, frame.width, frame.height, Bitmap.Config.ARGB_8888);
        FileOutputStream stream = new FileOutputStream(output);
        try {
            if (!bitmap.compress(Bitmap.CompressFormat.JPEG, JPEG_QUALITY, stream)) {
                throw new IOException("JPEG compress failed");
            }
        } finally {
            try {
                stream.close();
            } finally {
                bitmap.recycle();
            }
        }
    }

    private void showInitTelemetry() {
        telemetry.clear();
        telemetry.addLine("Gate Servo Sweep - BENCH ONLY positional servo");
        telemetry.addLine("Reprogram Gate for positional 360/multi-turn control first.");
        telemetry.addLine("Do not run match OpModes while Gate is positional.");
        telemetry.addData("Axis", "zero %.4f  deg/unit %.1f  dir %+d  range %.1f..%.1f",
                axis.config().zeroPosition,
                axis.config().degreesPerUnit,
                axis.config().direction,
                axis.minAngleDeg(),
                axis.maxAngleDeg());
        telemetry.addData("Gate", gate == null ? "missing" : "Servo Gate ready");
        telemetry.addData("Store", storeStatus);
        addCameraTelemetry();
        telemetry.addLine("Press Start: servo will hold at 0 deg (red face-on).");
        telemetry.update();
    }

    private void addCameraTelemetry() {
        telemetry.addData("Camera model", modelStatus);
        if (camera == null || capture == null) {
            telemetry.addData("Camera", "Webcam 1 missing");
            return;
        }
        telemetry.addData(
                "Camera",
                "%s  %dx%d  frames %d  waiting %d  %s",
                camera.state(),
                capture.width(),
                capture.height(),
                capture.framesSeen(),
                capture.framesWaiting(),
                capture.error() == null ? "ok" : capture.error());
        double angle = capture.modelAngle();
        telemetry.addData("Camera command-equivalent",
                Double.isNaN(angle) ? "--" : String.format(Locale.US, "%+.2f deg", angle));
    }

    private void showTelemetry() {
        telemetry.addData("Status", status);
        if (gate == null) {
            telemetry.addData("Gate", "missing / not configured as Servo");
        } else {
            telemetry.addData(
                    "Angle",
                    "%+.2f deg (wrapped %.2f)  pos %.4f",
                    targetAngleDeg,
                    GateServoAxis.wrap360(targetAngleDeg),
                    commandedPosition);
        }
        telemetry.addData(
                "Axis",
                "zero %.4f  deg/unit %.1f  dir %+d  range %.1f..%.1f",
                axis.config().zeroPosition,
                axis.config().degreesPerUnit,
                axis.config().direction,
                axis.minAngleDeg(),
                axis.maxAngleDeg());
        telemetry.addData("Jog step", "%.2f deg", currentStep());
        if (sweepPlan == null) {
            telemetry.addData("Sweep", sweepRunning ? "running" : "idle");
        } else {
            String pose = sweepIndex < sweepPlan.size()
                    ? String.format(
                            Locale.US,
                            "%d/%d %s %.1f deg",
                            sweepIndex,
                            sweepPlan.size(),
                            sweepPlan.get(sweepIndex).leg,
                            sweepPlan.get(sweepIndex).angleDeg)
                    : String.format(Locale.US, "%d/%d done", sweepIndex, sweepPlan.size());
            telemetry.addData("Sweep", "%s  %s", sweepRunning ? "RUN" : "PAUSED", pose);
        }
        addCameraTelemetry();
        telemetry.addData(
                "Log",
                runFolder == null ? "not started" : runFolder.getAbsolutePath());
        telemetry.addData("Store", storeStatus);
        telemetry.addLine("A sweep/pause  B capture pose  Y set zero here  X flip direction");
        telemetry.addLine("Dpad L/R fine jog  U/D 10 deg  LB/RB jog step  Back pause");
        telemetry.update();
    }

    private void closeAll() {
        closeLog();
        if (camera != null) {
            camera.close();
            camera = null;
        }
        capture = null;
    }
}
