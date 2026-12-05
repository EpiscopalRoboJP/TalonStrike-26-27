package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.vision.GateAngleCalibration;
import org.firstinspires.ftc.teamcode.vision.GateAngleEstimator;
import org.firstinspires.ftc.teamcode.vision.GateAngleSample;
import org.firstinspires.ftc.teamcode.vision.GateCalibrationStore;
import org.firstinspires.ftc.teamcode.vision.GateEstimateLimits;
import org.firstinspires.ftc.teamcode.vision.GateFeature;
import org.firstinspires.ftc.teamcode.vision.GateMaskDashboard;
import org.firstinspires.ftc.teamcode.vision.GatePaint;
import org.firstinspires.ftc.teamcode.vision.GatePose;
import org.firstinspires.ftc.teamcode.vision.GateVisionProcessor;
import org.firstinspires.ftc.teamcode.vision.PollenCamera;
import org.firstinspires.ftc.teamcode.vision.PollenVisionResult;

import java.util.List;

/**
 * Labels paddle views on Webcam 1 and can creep to the next learned paddle.
 * Init only reads. The gate stays stopped until a next-paddle command after start.
 * Ball boxes stay on the same portal.
 */
@TeleOp(name = "Gate Paddle Bench", group = "TeamCode")
public class GatePaddleBench extends LinearOpMode {
    private static final double ROI_STEP = 0.02;
    private static final double ANGLE_STEP = 15.0;

    private PollenCamera camera;
    private CRServo gate;
    private GateAngleCalibration calibration = new GateAngleCalibration();
    private final GateEstimateLimits limits = GateEstimateLimits.defaults();
    private GatePose previous;
    private double labelDeg;
    private String note = "Place the ROI on the paddles. Init does not move the gate.";
    private String seekNote = "no pocket commanded";

    private boolean lastLeft;
    private boolean lastRight;
    private boolean lastUp;
    private boolean lastDown;
    private boolean lastA;
    private boolean lastB;
    private boolean lastX;
    private boolean lastY;
    private boolean lastStick;
    private boolean lastLock;
    private boolean lastApply;
    private boolean waitingBackground;

    @Override
    public void runOpMode() {
        camera = PollenCamera.openShared(hardwareMap);
        try {
            gate = hardwareMap.get(CRServo.class, "Gate");
        } catch (RuntimeException exception) {
            gate = null;
        }
        if (gate != null) {
            gate.setPower(0);
        }
        if (camera != null && camera.gateProcessor() != null) {
            calibration = GateCalibrationStore.load();
            GateMaskDashboard.copyFrom(calibration.masks());
            camera.gateProcessor().apply(calibration);
            labelDeg = calibration.referenceDeg();
        }

        while (!isStarted() && !isStopRequested()) {
            paint(false);
        }
        if (isStopRequested() || camera == null) {
            stopGate();
            if (camera != null) {
                camera.close();
            }
            return;
        }

        while (opModeIsActive()) {
            buttons();
            paint(true);
        }
        stopGate();
        camera.close();
    }

    private void buttons() {
        GateVisionProcessor processor = camera.gateProcessor();
        boolean resize = gamepad1.left_bumper;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        if (resize) {
            if (right && !lastRight) {
                nudge(processor, 0, 0, ROI_STEP, 0);
            } else if (left && !lastLeft) {
                nudge(processor, 0, 0, -ROI_STEP, 0);
            } else if (up && !lastUp) {
                nudge(processor, 0, 0, 0, -ROI_STEP);
            } else if (down && !lastDown) {
                nudge(processor, 0, 0, 0, ROI_STEP);
            }
        } else {
            if (right && !lastRight) {
                nudge(processor, ROI_STEP, 0, 0, 0);
            } else if (left && !lastLeft) {
                nudge(processor, -ROI_STEP, 0, 0, 0);
            } else if (up && !lastUp) {
                nudge(processor, 0, -ROI_STEP, 0, 0);
            } else if (down && !lastDown) {
                nudge(processor, 0, ROI_STEP, 0, 0);
            }
        }
        boolean angleUp = gamepad1.right_bumper;
        boolean angleDown = gamepad1.left_trigger > 0.5;
        if (!resize && angleUp && !lastStick) {
            labelDeg = GatePose.wrap(labelDeg + ANGLE_STEP);
            calibration.setReferenceDeg(labelDeg);
            note = "label " + Math.round(labelDeg) + " is the angle you are naming";
        }
        if (angleDown && !lastLock) {
            labelDeg = GatePose.wrap(labelDeg - ANGLE_STEP);
            calibration.setReferenceDeg(labelDeg);
            note = "label " + Math.round(labelDeg);
        }
        if (gamepad1.a && !lastA) {
            captureLabel(processor);
        }
        if (gamepad1.b && !lastB) {
            processor.requestBackground();
            waitingBackground = true;
            note = "background requested; point the ROI at the empty holder";
        }
        if (waitingBackground) {
            int[] grabbed = processor.capturedBackground();
            if (grabbed != null) {
                calibration.setBackground(grabbed[0], grabbed[1], grabbed[2]);
                processor.setBackground(calibration.background());
                waitingBackground = false;
                note = "background " + grabbed[0] + " " + grabbed[1] + " " + grabbed[2];
            }
        }
        if (gamepad1.x && !lastX) {
            note = GateCalibrationStore.save(calibration)
                    ? "saved " + GateCalibrationStore.FILE_NAME
                    : GateCalibrationStore.status();
        }
        if (gamepad1.y && !lastY) {
            calibration.clearSamples();
            previous = null;
            note = "labels cleared";
        }
        if (gamepad1.back && !lastApply) {
            calibration.setMasks(GateMaskDashboard.current());
            calibration.clearSamples();
            previous = null;
            processor.setMasks(calibration.masks());
            note = "dashboard masks applied, recapture labels";
        }
        if (gamepad1.start && !lastLock) {
            calibration.setFrame(processor.frameWidth(), processor.frameHeight());
            calibration.lockRoi();
            note = "ROI locked at " + processor.frameWidth() + "x" + processor.frameHeight();
        }
        if (gamepad1.right_stick_button && !lastStick && !angleUp) {
            commandNext(processor);
        }
        lastLeft = left;
        lastRight = right;
        lastUp = up;
        lastDown = down;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastStick = gamepad1.right_stick_button || angleUp;
        lastLock = gamepad1.start || angleDown;
        lastApply = gamepad1.back;
    }

    private void nudge(GateVisionProcessor processor, double dx, double dy, double dw, double dh) {
        if (dw != 0.0 || dh != 0.0) {
            calibration.setRoi(calibration.roi().resized(dw, dh));
        } else {
            calibration.setRoi(calibration.roi().moved(dx, dy));
        }
        calibration.clearSamples();
        previous = null;
        processor.setRoi(calibration.roi());
        note = "ROI moved, labels cleared, lock it again";
    }

    private void captureLabel(GateVisionProcessor processor) {
        GateFeature feature = processor.feature();
        if (feature.clipped || feature.blend || feature.dominant == null || feature.confidence < limits.minConfidence) {
            note = "not a clean paddle; no label stored";
            return;
        }
        calibration.setFrame(processor.frameWidth(), processor.frameHeight());
        calibration.add(new GateAngleSample(labelDeg, feature));
        note = "labeled " + Math.round(labelDeg) + " " + feature.dominant.name();
    }

    private void commandNext(GateVisionProcessor processor) {
        if (gate == null) {
            seekNote = "Gate servo absent";
            return;
        }
        List<String> problems = calibration.problems(limits);
        if (!problems.isEmpty()) {
            seekNote = "not enabled; " + problems.get(0);
            return;
        }
        GatePose pose = readPose(processor, null);
        ElapsedTime settle = new ElapsedTime();
        while (opModeIsActive() && settle.seconds() < BiobuzzMechanisms.GATE_CAMERA_SETTLE_SECONDS) {
            pose = readPose(processor, null);
            gate.setPower(0);
            if (pose.kind != GatePose.Kind.STALE && pose.kind != GatePose.Kind.MISSING) {
                break;
            }
            paint(true);
        }
        if (!pose.known()) {
            gate.setPower(0);
            seekNote = "position unknown, gate not moved: " + pose.detail;
            return;
        }
        GatePaint target = calibration.nextPaint(pose.paint);
        if (target == null) {
            gate.setPower(0);
            seekNote = "order unknown, gate not moved";
            return;
        }
        ElapsedTime move = new ElapsedTime();
        int streak = 0;
        int need = Math.max(1, BiobuzzMechanisms.GATE_CAMERA_DEBOUNCE_READS);
        GatePose previousPose = pose;
        while (opModeIsActive() && move.seconds() < BiobuzzMechanisms.GATE_CAMERA_TIMEOUT_SECONDS) {
            if (gamepad1.left_stick_button) {
                gate.setPower(0);
                seekNote = "cancelled";
                return;
            }
            pose = readPose(processor, previousPose);
            if (!pose.known()) {
                gate.setPower(0);
                seekNote = "tracking lost: " + pose.detail;
                return;
            }
            previousPose = pose;
            if (pose.paint == target) {
                streak++;
            } else {
                streak = 0;
            }
            if (streak >= need) {
                break;
            }
            gate.setPower(BiobuzzMechanisms.GATE_BENCH_POWER);
            paint(true);
        }
        gate.setPower(0);
        seekNote = streak >= need
                ? "command " + target.name() + " sensed " + pose.paint.name()
                        + " at " + Math.round(pose.angleDeg)
                : "timeout, gate stopped";
    }

    private GatePose readPose(GateVisionProcessor processor, GatePose history) {
        GatePose pose = GateAngleEstimator.estimate(
                processor.feature(),
                processor.receivedNanos(),
                System.nanoTime(),
                calibration,
                history,
                processor.frameWidth(),
                processor.frameHeight(),
                processor.roi(),
                processor.masks(),
                limits);
        if (pose.known()) {
            previous = pose;
        }
        return pose;
    }

    private void paint(boolean started) {
        if (camera == null) {
            telemetry.addLine("Name the ball camera Webcam 1");
            telemetry.update();
            return;
        }
        PollenVisionResult balls = camera.result();
        GateVisionProcessor processor = camera.gateProcessor();
        GateFeature feature = processor.feature();
        GatePose pose = readPose(processor, previous);
        List<String> problems = calibration.problems(limits);
        telemetry.addData("Front", balls.frontCount);
        telemetry.addData("Storage", balls.storageCount);
        telemetry.addData("ROI", "x %.2f y %.2f w %.2f h %.2f %s",
                calibration.roi().x, calibration.roi().y, calibration.roi().w, calibration.roi().h,
                calibration.roiLocked() ? "locked" : "UNLOCKED");
        telemetry.addData("Areas", "R %.3f  B %.3f  K %.3f", feature.redArea, feature.blueArea, feature.blackArea);
        telemetry.addData("Centroid", "%.2f %.2f", feature.centroidX, feature.centroidY);
        telemetry.addData("Coverage", "%.3f", feature.coverage);
        telemetry.addData("Confidence", "%.3f", feature.confidence);
        telemetry.addData("Angle", pose.known() ? String.format("%.0f", pose.angleDeg) : "unknown");
        telemetry.addData("Paddle", pose.paint == null ? "unknown" : pose.paint.name());
        telemetry.addData("Pose", pose.kind + " " + pose.detail);
        telemetry.addData("Label", "%.0f  samples %d", labelDeg, calibration.samples().size());
        telemetry.addData("Order", orderText());
        telemetry.addData("Enabled", problems.isEmpty() ? "yes" : problems.get(0));
        telemetry.addData("Match index", BiobuzzMechanisms.GATE_CAMERA_INDEX_ENABLED ? "ON" : "OFF until bench is proven");
        telemetry.addData("Note", note);
        telemetry.addData("Pocket", seekNote);
        telemetry.addLine("Dpad moves ROI. Hold left bumper and dpad resizes.");
        telemetry.addLine("Right bumper / left trigger: label angle. A stores that view.");
        telemetry.addLine("B background on the empty holder. Back applies dashboard masks.");
        telemetry.addLine("Start locks ROI. X saves. Y clears labels.");
        if (started) {
            telemetry.addLine("Right stick click: one next paddle at low speed, or stop if unsure.");
        } else {
            telemetry.addLine("Start the OpMode before any gate motion.");
        }
        telemetry.update();
    }

    private String orderText() {
        List<GatePaint> order = calibration.learnedOrder();
        if (order.isEmpty()) {
            return "not learned";
        }
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < order.size(); i++) {
            if (i > 0) {
                text.append(" -> ");
            }
            text.append(order.get(i).name());
        }
        return text.toString();
    }

    private void stopGate() {
        if (gate != null) {
            gate.setPower(0);
        }
    }
}
