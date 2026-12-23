package org.firstinspires.ftc.teamcode.vision;

import android.util.Log;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.vision.VisionPortal;

import java.io.File;
import java.io.IOException;

/**
 * Pollen-only camera shared by TeleOp and Auto. Missing from the robot
 * configuration is normal: openIfConfigured returns null and callers leave
 * ball-count lights off.
 */
public final class PollenCamera {
    public static final String WEBCAM_NAME = "Webcam 1";

    private final VisionPortal portal;
    private final PollenVisionProcessor processor;

    private PollenCamera(VisionPortal portal, PollenVisionProcessor processor) {
        this.portal = portal;
        this.processor = processor;
    }

    /** Ball camera only, with the learned center model when PCM1 is installed. */
    public static PollenCamera openIfConfigured(HardwareMap hardwareMap) {
        return openIfConfigured(hardwareMap, null);
    }

    public static PollenCamera openIfConfigured(HardwareMap hardwareMap, PollenPracticeRecorder recorder) {
        return open(hardwareMap, recorder);
    }

    public static PollenCamera openMatch(HardwareMap hardwareMap, PollenPracticeRecorder recorder) {
        return open(hardwareMap, recorder);
    }

    private static PollenCamera open(HardwareMap hardwareMap, PollenPracticeRecorder recorder) {
        WebcamName webcam;
        try {
            webcam = hardwareMap.get(WebcamName.class, WEBCAM_NAME);
        } catch (RuntimeException exception) {
            return null;
        }

        PollenVisionConfig config = loadConfig(hardwareMap);
        PollenCenterModel model = loadCenters(config);
        PollenVisionProcessor processor = new PollenVisionProcessor(config, model);
        try {
            VisionPortal.Builder builder = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new android.util.Size(config.width, config.height))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG);
            if (recorder != null) {
                builder.addProcessor(recorder);
            }
            builder.addProcessor(processor);
            return new PollenCamera(builder.build(), processor);
        } catch (RuntimeException exception) {
            processor.close();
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

    public String detectorError() {
        return processor.getError();
    }

    public String detectorSummary() {
        return processor.detectorSummary();
    }

    public PollenVisionResult result() {
        return processor.getResult();
    }

    public PollenVisionProcessor.Reading pollenReading() {
        return processor.reading();
    }

    public void close() {
        try {
            portal.close();
        } finally {
            processor.close();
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
