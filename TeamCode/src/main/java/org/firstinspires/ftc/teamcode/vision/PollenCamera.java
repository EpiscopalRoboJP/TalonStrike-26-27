package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;
import android.util.Log;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.vision.VisionPortal;

import java.io.File;
import java.io.IOException;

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
    private final GatePocketVision pockets;
    private String pocketStatus = "References unavailable";

    private PollenCamera(VisionPortal portal, PollenVisionProcessor processor, GateVisionProcessor gate,
                         GatePocketVision pockets) {
        this.portal = portal;
        this.processor = processor;
        this.gate = gate;
        this.pockets = pockets;
    }

    /** Ball camera only. TeleOp uses this and does not run the gate mask. */
    public static PollenCamera openIfConfigured(HardwareMap hardwareMap) {
        return openIfConfigured(hardwareMap, null);
    }

    public static PollenCamera openIfConfigured(HardwareMap hardwareMap, PollenPracticeRecorder recorder) {
        return open(hardwareMap, false, recorder, true, null);
    }

    public static PollenCamera openMatch(HardwareMap hardwareMap, PollenPracticeRecorder recorder) {
        File directory = AppUtil.getInstance().getSettingsFile(GatePocketVision.DIRECTORY);
        GatePocketVision pockets = null;
        String error = null;
        if (directory.isDirectory()) {
            try {
                pockets = GatePocketVision.load(directory);
            } catch (IOException | RuntimeException exception) {
                error = exception.getMessage();
            }
        }
        PollenCamera camera = open(hardwareMap, false, recorder, true, pockets);
        if (camera == null && pockets != null) {
            pockets.close();
        } else if (camera != null && error != null) {
            camera.pocketStatus = error;
        }
        return camera;
    }

    /**
     * One portal for ball boxes and the gate ROI. Do not also open Webcam 1
     * for AprilTags; the SDK keeps a single portal per camera.
     */
    public static PollenCamera openShared(HardwareMap hardwareMap) {
        return open(hardwareMap, true, null, false, null);
    }

    private static PollenCamera open(HardwareMap hardwareMap, boolean withGate,
                                     PollenPracticeRecorder recorder, boolean useCenters,
                                     GatePocketVision pockets) {
        WebcamName webcam;
        try {
            webcam = hardwareMap.get(WebcamName.class, WEBCAM_NAME);
        } catch (RuntimeException exception) {
            return null;
        }

        PollenVisionConfig config = loadConfig(hardwareMap);
        PollenCenterModel model = useCenters ? loadCenters(config) : null;
        PollenVisionProcessor processor = new PollenVisionProcessor(config, model);
        GateVisionProcessor gate = null;
        if (withGate) {
            gate = new GateVisionProcessor();
            gate.apply(GateCalibrationStore.load());
        }
        try {
            VisionPortal.Builder builder = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new Size(config.width, config.height))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG);
            if (recorder != null) {
                builder.addProcessor(recorder);
            }
            if (pockets != null) {
                builder.addProcessor(pockets);
            }
            if (gate != null) {
                builder.addProcessor(gate);
            }
            // Pollen draws overlays in place. All gate processing needs raw pixels.
            builder.addProcessor(processor);
            return new PollenCamera(builder.build(), processor, gate, pockets);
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

    public VisionPortal.CameraState state() {
        return portal.getCameraState();
    }

    public boolean usesLearnedCenters() {
        return processor.usesLearnedCenters();
    }

    public PollenVisionResult result() {
        return processor.getResult();
    }

    public PollenVisionProcessor.Reading pollenReading() {
        return processor.reading();
    }

    public GatePocketVision.Reading gateReading() {
        return pockets == null ? null : pockets.reading();
    }

    public String pocketStatus() {
        return pocketStatus;
    }

    public GateVisionProcessor gateProcessor() {
        return gate;
    }

    public void close() {
        try {
            portal.close();
        } finally {
            processor.close();
            if (gate != null) {
                gate.close();
            }
            if (pockets != null) {
                pockets.close();
            }
        }
    }

    private static PollenVisionConfig loadConfig(HardwareMap hardwareMap) {
        try {
            return PollenVisionConfig.load(hardwareMap.appContext);
        } catch (Exception exception) {
            return PollenVisionConfig.defaults();
        }
    }

    private static PollenCenterModel loadCenters(PollenVisionConfig config) {
        File model = AppUtil.getInstance().getSettingsFile(PollenCenterModel.FILE_NAME);
        if (config.width == 1280 && config.height == 720 && model.isFile()) {
            try {
                return PollenCenterModel.load(model);
            } catch (IOException exception) {
                Log.w("PollenCamera", "Cannot load pollen centers", exception);
            }
        }
        return null;
    }
}
