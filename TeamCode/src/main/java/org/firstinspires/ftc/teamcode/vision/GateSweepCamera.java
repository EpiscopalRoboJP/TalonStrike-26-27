package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

/**
 * Owns Webcam 1 for the bench-only gate servo sweep. Do not open this beside
 * PollenCamera or AprilTags on the same camera.
 */
public final class GateSweepCamera {
    public static final String WEBCAM_NAME = "Webcam 1";
    // This HD USB Camera (32e4:4689) exposes MJPEG at 640x360, 1280x720,
    // and 1920x1080 only. 640x480 fails asynchronously in the SDK.
    public static final int DEFAULT_WIDTH = 1280;
    public static final int DEFAULT_HEIGHT = 720;

    private final VisionPortal portal;
    private final GateFrameCapture capture;

    private GateSweepCamera(VisionPortal portal, GateFrameCapture capture) {
        this.portal = portal;
        this.capture = capture;
    }

    public static GateSweepCamera open(HardwareMap hardwareMap, GateSweepModel model) {
        WebcamName webcam;
        try {
            webcam = hardwareMap.get(WebcamName.class, WEBCAM_NAME);
        } catch (RuntimeException exception) {
            return null;
        }
        GateFrameCapture capture = new GateFrameCapture(model);
        try {
            VisionPortal portal = new VisionPortal.Builder()
                    .addProcessor(capture)
                    .setCamera(webcam)
                    .setCameraResolution(new Size(DEFAULT_WIDTH, DEFAULT_HEIGHT))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .build();
            return new GateSweepCamera(portal, capture);
        } catch (RuntimeException exception) {
            capture.close();
            return null;
        }
    }

    public GateFrameCapture capture() {
        return capture;
    }

    public String state() {
        try {
            VisionPortal.CameraState state = portal.getCameraState();
            return state == null ? "UNKNOWN" : state.name();
        } catch (RuntimeException exception) {
            return "ERR " + exception.getClass().getSimpleName();
        }
    }

    public void close() {
        portal.close();
        capture.close();
    }
}
