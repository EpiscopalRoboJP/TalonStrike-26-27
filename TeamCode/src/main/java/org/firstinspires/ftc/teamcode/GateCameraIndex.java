package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.vision.GateAngleCalibration;
import org.firstinspires.ftc.teamcode.vision.GateAngleEstimator;
import org.firstinspires.ftc.teamcode.vision.GateCalibrationStore;
import org.firstinspires.ftc.teamcode.vision.GateEstimateLimits;
import org.firstinspires.ftc.teamcode.vision.GatePaint;
import org.firstinspires.ftc.teamcode.vision.GatePose;
import org.firstinspires.ftc.teamcode.vision.GateVisionProcessor;
import org.firstinspires.ftc.teamcode.vision.PollenCamera;

import java.util.List;

/**
 * Reads the shared ball-and-gate camera. It never powers the gate.
 * Cycle builds one only when camera indexing is explicitly enabled.
 */
public final class GateCameraIndex {
    private final PollenCamera camera;
    private final GateAngleCalibration calibration;
    private final boolean throatPresent;
    private long poseTimestamp;
    private final GateEstimateLimits limits = GateEstimateLimits.defaults();

    private GateCameraIndex(PollenCamera camera, GateAngleCalibration calibration, boolean throatPresent) {
        this.camera = camera;
        this.calibration = calibration;
        this.throatPresent = throatPresent;
    }

    public static GateCameraIndex selected(PollenCamera camera, boolean throatPresent) {
        GateAngleCalibration calibration = GateCalibrationStore.load();
        if (camera != null && camera.gateProcessor() != null) {
            camera.gateProcessor().apply(calibration);
        }
        return new GateCameraIndex(camera, calibration, throatPresent);
    }

    public String blockReason() {
        if (!throatPresent) {
            return "needs throat sensor";
        }
        if (camera == null || camera.gateProcessor() == null) {
            return "Webcam 1 absent";
        }
        List<String> problems = calibration.problems(limits);
        if (!problems.isEmpty()) {
            return problems.get(0);
        }
        return "";
    }

    public GatePose pose(GatePose previous) {
        GateVisionProcessor processor = camera == null ? null : camera.gateProcessor();
        if (processor == null) {
            return GatePose.of(GatePose.Kind.MISSING, "Webcam 1 absent");
        }
        // Pair the feature and capture time from a single camera callback.
        GateVisionProcessor.Observation observation = processor.observation();
        poseTimestamp = observation.timestamp;
        return GateAngleEstimator.estimate(
                observation.feature,
                poseTimestamp,
                System.nanoTime(),
                calibration,
                previous,
                processor.frameWidth(),
                processor.frameHeight(),
                processor.roi(),
                processor.masks(),
                limits);
    }

    long poseTimestamp() {
        return poseTimestamp;
    }

    public GatePaint nextPaint(GatePaint current) {
        return calibration.nextPaint(current);
    }

    public double power() {
        double commanded = BiobuzzMechanisms.GATE_CAMERA_INDEX_POWER;
        if (commanded < 0.0) {
            return 0.0;
        }
        if (commanded > 1.0) {
            return 1.0;
        }
        return commanded;
    }
}
