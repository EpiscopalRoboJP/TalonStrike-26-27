package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Canvas;
import android.util.Log;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.List;

/**
 * Holds a short burst of raw RGB frames on request for the gate servo bench.
 * The vision thread only copies the requested frames; disk writes happen on
 * the OpMode thread after the burst is collected.
 */
public final class GateFrameCapture implements VisionProcessor {
    private static final String TAG = "GateFrameCapture";

    public static final class CapturedFrame {
        public final byte[] rgb;
        public final int width;
        public final int height;
        public final long timestampNanos;

        public CapturedFrame(byte[] rgb, int width, int height, long timestampNanos) {
            this.rgb = rgb;
            this.width = width;
            this.height = height;
            this.timestampNanos = timestampNanos;
        }
    }

    private final Mat rgb = new Mat();
    private final Object lock = new Object();
    private final List<CapturedFrame> frames = new ArrayList<CapturedFrame>();
    private int requested;
    private volatile int frameWidth;
    private volatile int frameHeight;
    private volatile long framesSeen;
    private volatile long lastTimestampNanos;
    private volatile String error;
    private final GateSweepModel model;
    private volatile double modelAngle = Double.NaN;
    private volatile long modelUpdated;
    private boolean closed;

    public GateFrameCapture(GateSweepModel model) {
        this.model = model;
    }

    public double modelAngle() {
        return System.nanoTime() - modelUpdated < 500_000_000L ? modelAngle : Double.NaN;
    }

    /** Start collecting exactly count frames, discarding any older burst. */
    public void requestBurst(int count) {
        synchronized (lock) {
            frames.clear();
            requested = Math.max(1, count);
        }
    }

    public void cancelBurst() {
        synchronized (lock) {
            requested = 0;
            frames.clear();
        }
    }

    public boolean burstComplete() {
        synchronized (lock) {
            return requested == 0;
        }
    }

    public int framesWaiting() {
        synchronized (lock) {
            return frames.size();
        }
    }

    /** Take the collected frames and end the burst. */
    public List<CapturedFrame> takeBurst() {
        synchronized (lock) {
            List<CapturedFrame> copy = new ArrayList<CapturedFrame>(frames);
            frames.clear();
            requested = 0;
            return copy;
        }
    }

    public int width() {
        return frameWidth;
    }

    public int height() {
        return frameHeight;
    }

    public long framesSeen() {
        return framesSeen;
    }

    public long lastTimestampNanos() {
        return lastTimestampNanos;
    }

    public String error() {
        return error;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        frameWidth = width;
        frameHeight = height;
        Log.i(TAG, "camera init " + width + "x" + height);
    }

    @Override
    public synchronized Object processFrame(Mat frame, long captureTimeNanos) {
        if (closed) {
            return null;
        }
        try {
            if (frame == null || frame.empty() || frame.cols() < 2 || frame.rows() < 2) {
                return null;
            }
            frameWidth = frame.cols();
            frameHeight = frame.rows();
            framesSeen++;
            if (framesSeen == 1 || framesSeen % 120 == 0) {
                Log.i(TAG, "frames=" + framesSeen + " size=" + frameWidth + "x" + frameHeight
                        + " channels=" + frame.channels()
                        + (model == null ? "" : " command-equivalent=" + modelAngle()));
            }
            lastTimestampNanos = captureTimeNanos;
            long now = System.nanoTime();
            if (model != null && (modelUpdated == 0 || now - modelUpdated >= 100_000_000L)) {
                modelAngle = model.estimate(frame);
                if (modelUpdated == 0) {
                    Log.i(TAG, "Gate model first live command-equivalent angle: " + modelAngle);
                }
                modelUpdated = now;
            }
            int want;
            synchronized (lock) {
                want = requested;
            }
            if (want <= 0) {
                return null;
            }
            byte[] data = toRgb(frame);
            if (data == null) {
                return null;
            }
            synchronized (lock) {
                if (requested > 0) {
                    frames.add(new CapturedFrame(data, frameWidth, frameHeight, captureTimeNanos));
                    if (frames.size() >= requested) {
                        requested = 0;
                    }
                }
            }
            error = null;
        } catch (RuntimeException exception) {
            error = exception.getClass().getSimpleName() + ": " + exception.getMessage();
            Log.e(TAG, "processFrame error: " + error);
        }
        return null;
    }

    private byte[] toRgb(Mat frame) {
        int channels = frame.channels();
        Mat source;
        if (channels == 4) {
            Imgproc.cvtColor(frame, rgb, Imgproc.COLOR_RGBA2RGB);
            source = rgb;
        } else if (channels == 3) {
            source = frame;
        } else if (channels == 1) {
            Imgproc.cvtColor(frame, rgb, Imgproc.COLOR_GRAY2RGB);
            source = rgb;
        } else {
            return null;
        }
        int width = source.cols();
        int height = source.rows();
        byte[] data = new byte[width * height * 3];
        source.get(0, 0, data);
        return data;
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
        synchronized (lock) {
            requested = 0;
            frames.clear();
        }
        rgb.release();
    }
}
