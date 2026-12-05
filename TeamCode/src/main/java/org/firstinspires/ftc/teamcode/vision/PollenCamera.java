package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

/**
 * Downward pollen camera used by teleop. Missing from the robot configuration
 * is normal: openIfConfigured returns null and the caller leaves ball-count
 * lights off.
 */
public final class PollenCamera {
    public static final String WEBCAM_NAME = "Webcam 1";

    private final VisionPortal portal;
    private final PollenVisionProcessor processor;
    private final GateVisionProcessor gate;

    private PollenCamera(VisionPortal portal, PollenVisionProcessor processor, GateVisionProcessor gate) {
        this.portal = portal;
        this.processor = processor;
        this.gate = gate;
    }

    /** Ball camera only. TeleOp uses this and does not run the gate mask. */
    public static PollenCamera openIfConfigured(HardwareMap hardwareMap) {
        return open(hardwareMap, false);
    }

    /**
     * One portal for ball boxes and the gate ROI. Do not also open Webcam 1
     * for AprilTags; the SDK keeps a single portal per camera.
     */
    public static PollenCamera openShared(HardwareMap hardwareMap) {
        return open(hardwareMap, true);
    }

    private static PollenCamera open(HardwareMap hardwareMap, boolean withGate) {
        WebcamName webcam;
        try {
            webcam = hardwareMap.get(WebcamName.class, WEBCAM_NAME);
        } catch (RuntimeException exception) {
            return null;
        }

        PollenVisionConfig config = loadConfig(hardwareMap);
        PollenVisionProcessor processor = new PollenVisionProcessor(config);
        GateVisionProcessor gate = null;
        if (withGate) {
            gate = new GateVisionProcessor();
            gate.apply(GateCalibrationStore.load());
        }
        try {
            VisionPortal.Builder builder = new VisionPortal.Builder()
                    .addProcessor(processor)
                    .setCamera(webcam)
                    .setCameraResolution(new Size(config.width, config.height))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG);
            if (gate != null) {
                builder.addProcessor(gate);
            }
            return new PollenCamera(builder.build(), processor, gate);
        } catch (RuntimeException exception) {
            processor.close();
            if (gate != null) {
                gate.close();
            }
            return null;
        }
    }

    public boolean hasReading() {
        return processor.hasReading();
    }

    public PollenVisionResult result() {
        return processor.getResult();
    }

    public GateVisionProcessor gateProcessor() {
        return gate;
    }

    public void close() {
        portal.close();
        processor.close();
        if (gate != null) {
            gate.close();
        }
    }

    private static PollenVisionConfig loadConfig(HardwareMap hardwareMap) {
        try {
            return PollenVisionConfig.load(hardwareMap.appContext);
        } catch (Exception exception) {
            return PollenVisionConfig.defaults();
        }
    }
}
