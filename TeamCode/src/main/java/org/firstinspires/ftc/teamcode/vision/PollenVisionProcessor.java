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
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.ExecutionException;

/**
 * Runs PollenDetector on the ELP preview. Boxes are drawn on the frame
 * so the Driver Station camera stream shows them.
 */
public class PollenVisionProcessor implements VisionProcessor {
    public static final class Reading {
        public final PollenVisionResult result;
        public final long timestamp;

        private Reading(PollenVisionResult result, long timestamp) {
            this.result = result;
            this.timestamp = timestamp;
        }
    }

    private final PollenDetector detector;
    private final PollenVisionConfig config;
    private final PollenCenterModel centerModel;
    private final ExecutorService worker;
    private Future<PollenVisionResult> pending;
    private volatile boolean modelFailed;
    private long firstCapture;
    private long lastCenterUpdate;
    private long lastLog;
    private volatile Reading latest = new Reading(PollenVisionResult.empty(), 0);
    private volatile String error;
    private volatile boolean showMask;
    private boolean closed;

    public PollenVisionProcessor(PollenVisionConfig config) {
        this(config, null);
    }

    public PollenVisionProcessor(PollenVisionConfig config, PollenCenterModel centerModel) {
        this.config = config;
        this.centerModel = centerModel;
        worker = centerModel == null ? null : Executors.newSingleThreadExecutor();
        detector = new PollenDetector(config);
    }

    public void setShowMask(boolean showMask) {
        this.showMask = showMask;
    }

    public boolean getShowMask() {
        return showMask;
    }

    public boolean usesLearnedCenters() {
        return centerModel != null && !modelFailed;
    }

    public PollenVisionResult getResult() {
        return latest.result;
    }

    public String detectorSummary() {
        if (centerModel != null && !modelFailed) {
            return String.format("PCM1 threshold %.3f", centerModel.threshold());
        }
        if (centerModel != null) {
            return "yellow fallback (center model failed)";
        }
        return String.format("yellow detector min area %.4f circularity %.2f",
                config.minAreaFraction, config.minCircularity);
    }

    public String getError() {
        return error;
    }

    /**
     * True after at least one frame has been counted and the latest frame did not throw.
     * An empty count is a real reading. A missing camera is not.
     */
    public boolean hasReading() {
        return reading() != null;
    }

    public Reading reading() {
        Reading reading = latest;
        long age = System.nanoTime() - reading.timestamp;
        return reading.timestamp > 0 && error == null && age >= 0 && age < 500_000_000L
                ? reading : null;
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
            if (usesLearnedCenters() && !mask) {
                processCenters(frame, captureTimeNanos);
                return null;
            }
            latest = new Reading(detector.process(frame, mask), captureTimeNanos);
            error = null;
        } catch (RuntimeException exception) {
            error = exception.getClass().getSimpleName() + ": " + exception.getMessage();
        }
        return null;
    }

    private void processCenters(Mat frame, long timestamp) {
        // Initial auto-exposure frames produced phantom balls in an empty bay.
        if (firstCapture == 0) {
            firstCapture = timestamp;
        }
        if (timestamp - firstCapture < 700_000_000L) {
            return;
        }
        if (pending != null && pending.isDone()) {
            try {
                latest = new Reading(pending.get(), lastCenterUpdate);
                error = null;
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
                return;
            } catch (ExecutionException failure) {
                modelFailed = true;
                error = "Center model failed; switching to yellow detector";
                Log.w("PollenVision", error, failure.getCause());
                return;
            }
            pending = null;
        }
        // Never queue old frames or let a worker access the portal's mutable Mat.
        if (pending == null && (lastCenterUpdate == 0 || timestamp - lastCenterUpdate >= 100_000_000L)) {
            int width = frame.cols();
            int height = frame.rows();
            centerModel.capture(frame);
            pending = worker.submit(() -> predictCenters(width, height, timestamp));
            lastCenterUpdate = timestamp;
        }
        if (hasReading()) {
            Scalar color = new Scalar(0, 255, 255, 255);
            drawCenters(frame, latest.result.front, color);
            drawCenters(frame, latest.result.storage, color);
        }
    }

    private PollenVisionResult predictCenters(int width, int height, long timestamp) {
        Rect frontRect = config.front.toRect(width, height);
        Rect storageRect = config.storage.toRect(width, height);
        List<PollenVisionResult.Ball> front = new ArrayList<>();
        List<PollenVisionResult.Ball> storage = new ArrayList<>();
        for (Point point : centerModel.predictCaptured()) {
            PollenVisionResult.Ball ball = new PollenVisionResult.Ball(
                    Double.NaN, Double.NaN, point.x, point.y, Double.NaN);
            if (frontRect.contains(point)) {
                front.add(ball);
            } else if (storageRect.contains(point)) {
                storage.add(ball);
            }
        }
        if (timestamp - lastLog >= 1_000_000_000L) {
            Log.i("PollenVision", "front=" + front.size() + ", storage=" + storage.size()
                    + ", ageMs=" + (System.nanoTime() - timestamp) / 1_000_000);
            lastLog = timestamp;
        }
        return new PollenVisionResult(
                new PollenVisionResult.Zone(config.front.name, frontRect, front),
                new PollenVisionResult.Zone(config.storage.name, storageRect, storage), width, height);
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
            // FIFO: release native buffers only after the final inference returns.
            worker.execute(centerModel::close);
            worker.shutdown();
        }
    }
}
