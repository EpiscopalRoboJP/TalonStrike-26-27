package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Canvas;
import android.util.Log;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.List;

/**
 * Runs PollenDetector on the ELP preview. Boxes are drawn on the frame
 * so the Driver Station camera stream shows them.
 */
public class PollenVisionProcessor implements VisionProcessor {
    private final PollenDetector detector;
    private final PollenVisionConfig config;
    private final PollenCenterModel centerModel;
    private PollenVisionResult centerResult = PollenVisionResult.empty();
    private long lastCenterUpdate;
    private volatile PollenVisionResult result = PollenVisionResult.empty();
    private volatile String error;
    private volatile boolean showMask;
    private volatile boolean sawFrame;
    private boolean closed;

    public PollenVisionProcessor(PollenVisionConfig config) {
        this(config, null);
    }

    public PollenVisionProcessor(PollenVisionConfig config, PollenCenterModel centerModel) {
        this.config = config;
        this.centerModel = centerModel;
        detector = new PollenDetector(config);
    }

    public void setShowMask(boolean showMask) {
        this.showMask = showMask;
    }

    public boolean getShowMask() {
        return showMask;
    }

    public boolean usesLearnedCenters() {
        return centerModel != null;
    }

    public PollenVisionResult getResult() {
        return result;
    }

    public String getError() {
        return error;
    }

    /**
     * True after at least one frame has been counted and the latest frame did not throw.
     * An empty count is a real reading. A missing camera is not.
     */
    public boolean hasReading() {
        return sawFrame && error == null;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public synchronized Object processFrame(Mat frame, long captureTimeNanos) {
        if (closed) {
            return null;
        }
        try {
            boolean mask = showMask;
            result = centerModel != null && !mask
                    ? processCenters(frame, captureTimeNanos) : detector.process(frame, mask);
            error = null;
            sawFrame = true;
        } catch (RuntimeException exception) {
            error = exception.getClass().getSimpleName() + ": " + exception.getMessage();
        }
        return null;
    }

    private PollenVisionResult processCenters(Mat frame, long timestamp) {
        if (lastCenterUpdate == 0 || timestamp - lastCenterUpdate >= 100_000_000L) {
            int width = frame.cols();
            int height = frame.rows();
            Rect frontRect = config.front.toRect(width, height);
            Rect storageRect = config.storage.toRect(width, height);
            List<PollenVisionResult.Ball> front = new ArrayList<>();
            List<PollenVisionResult.Ball> storage = new ArrayList<>();
            for (Point point : centerModel.predict(frame)) {
                PollenVisionResult.Ball ball = new PollenVisionResult.Ball(
                        Double.NaN, Double.NaN, point.x, point.y, Double.NaN);
                if (frontRect.contains(point)) {
                    front.add(ball);
                } else if (storageRect.contains(point)) {
                    storage.add(ball);
                }
            }
            centerResult = new PollenVisionResult(
                    new PollenVisionResult.Zone(config.front.name, frontRect, front),
                    new PollenVisionResult.Zone(config.storage.name, storageRect, storage), width, height);
            if (lastCenterUpdate == 0) {
                Log.i("PollenVision", "Center model first frame: front=" + front.size()
                        + ", storage=" + storage.size());
            }
            lastCenterUpdate = timestamp;
        }
        Scalar color = new Scalar(0, 255, 255, 255);
        drawCenters(frame, centerResult.front, color);
        drawCenters(frame, centerResult.storage, color);
        return centerResult;
    }

    private static void drawCenters(Mat frame, PollenVisionResult.Zone zone, Scalar color) {
        Imgproc.rectangle(frame, zone.rect.tl(), zone.rect.br(), color, 2);
        for (PollenVisionResult.Ball ball : zone.balls) {
            Imgproc.drawMarker(frame, new Point(ball.centerX, ball.centerY), color,
                    Imgproc.MARKER_CROSS, 28, 3);
        }
    }

    @Override
    public void onDrawFrame(
            Canvas canvas,
            int onscreenWidth,
            int onscreenHeight,
            float scaleBmpPxToCanvasPx,
            float scaleCanvasDensity,
            Object userContext) {
    }

    public synchronized void close() {
        if (closed) {
            return;
        }
        closed = true;
        detector.close();
        if (centerModel != null) {
            centerModel.close();
        }
    }
}
