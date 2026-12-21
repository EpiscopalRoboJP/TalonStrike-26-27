package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.core.Rect;
import org.opencv.imgproc.Imgproc;

/**
 * Gate ROI on the same frame the pollen processor already uses.
 * This does not draw into the Mat, so the ball mask still sees the camera.
 */
public final class GateVisionProcessor implements VisionProcessor {
    private static final double MIN_BLOB = 0.02;
    private static final double BLEND_BLOB = 0.04;

    private final Mat hsv = new Mat();
    private final Mat rgb = new Mat();
    private final Mat hsvRoi = new Mat();
    private final Mat rgbRoi = new Mat();
    private final Paint boxPaint = new Paint();

    private volatile GateRoi roi = GateRoi.starting();
    private volatile GateMaskThresholds masks = GateMaskThresholds.starting();
    private volatile int[] background;
    private volatile boolean captureBackground;
    private volatile int[] capturedBackground;
    private volatile GateFeature feature = emptyFeature();
    private volatile long receivedNanos;
    public static final class Observation {
        public final GateFeature feature;
        public final long timestamp;

        private Observation(GateFeature feature, long timestamp) {
            this.feature = feature;
            this.timestamp = timestamp;
        }
    }

    private volatile Observation observation = new Observation(emptyFeature(), 0);

    public Observation observation() {
        return observation;
    }
    private volatile int frameWidth;
    private volatile int frameHeight;
    private volatile String error;
    private boolean closed;

    public GateVisionProcessor() {
        boxPaint.setStyle(Paint.Style.STROKE);
        boxPaint.setStrokeWidth(3f);
        boxPaint.setColor(Color.CYAN);
    }

    public void apply(GateAngleCalibration calibration) {
        if (calibration == null) {
            return;
        }
        roi = calibration.roi();
        masks = calibration.masks();
        background = calibration.background();
    }

    public void setRoi(GateRoi roi) {
        if (roi != null) {
            this.roi = roi;
        }
    }

    public void setMasks(GateMaskThresholds masks) {
        if (masks != null) {
            this.masks = masks;
        }
    }

    public void setBackground(int[] background) {
        this.background = background == null ? null : new int[] {background[0], background[1], background[2]};
    }

    /** Average the next ROI. The bench stores that average as the measured background. */
    public void requestBackground() {
        capturedBackground = null;
        captureBackground = true;
    }

    public int[] capturedBackground() {
        return capturedBackground == null
                ? null
                : new int[] {capturedBackground[0], capturedBackground[1], capturedBackground[2]};
    }

    public GateRoi roi() {
        return roi;
    }

    public GateMaskThresholds masks() {
        return masks;
    }

    public GateFeature feature() {
        return feature;
    }

    public long receivedNanos() {
        return receivedNanos;
    }

    public int frameWidth() {
        return frameWidth;
    }

    public int frameHeight() {
        return frameHeight;
    }

    public String getError() {
        return error;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        frameWidth = width;
        frameHeight = height;
    }

    @Override
    public synchronized Object processFrame(Mat frame, long captureTimeNanos) {
        if (closed) {
            return null;
        }
        try {
            read(frame, captureTimeNanos);
            error = null;
        } catch (RuntimeException exception) {
            error = exception.getClass().getSimpleName();
            feature = emptyFeature();
        }
        observation = new Observation(feature, receivedNanos);
        return null;
    }

    private void read(Mat frame, long captureTimeNanos) {
        if (frame == null || frame.empty() || frame.cols() < 2 || frame.rows() < 2) {
            feature = emptyFeature();
            return;
        }
        frameWidth = frame.cols();
        frameHeight = frame.rows();
        Mat source = frame;
        if (frame.channels() == 4) {
            Imgproc.cvtColor(frame, rgb, Imgproc.COLOR_RGBA2RGB);
            source = rgb;
        }
        Imgproc.cvtColor(source, hsv, Imgproc.COLOR_RGB2HSV);
        int[] bounds = roi.pixels(frameWidth, frameHeight);
        Rect rect = new Rect(bounds[0], bounds[1], bounds[2], bounds[3]);
        Mat hsvView = new Mat(hsv, rect);
        Mat rgbView = new Mat(source, rect);
        hsvView.copyTo(hsvRoi);
        rgbView.copyTo(rgbRoi);
        hsvView.release();
        rgbView.release();
        int width = hsvRoi.cols();
        int height = hsvRoi.rows();
        int hsvChannels = hsvRoi.channels();
        int rgbChannels = rgbRoi.channels();
        if (width < 2 || height < 2 || hsvChannels < 3 || rgbChannels < 3) {
            feature = emptyFeature();
            return;
        }
        byte[] hue = new byte[width * height * hsvChannels];
        byte[] color = new byte[width * height * rgbChannels];
        hsvRoi.get(0, 0, hue);
        rgbRoi.get(0, 0, color);
        GateMaskThresholds liveMasks = masks;
        int[] liveBackground = background;
        GateMaskSummary summary = new GateMaskSummary(width, height, MIN_BLOB, BLEND_BLOB);
        boolean grabBackground = captureBackground;
        long sumRed = 0;
        long sumGreen = 0;
        long sumBlue = 0;
        int counted = 0;
        for (int y = 0; y < height; y++) {
            for (int x = 0; x < width; x++) {
                int hsvIndex = (y * width + x) * hsvChannels;
                int rgbIndex = (y * width + x) * rgbChannels;
                int red = color[rgbIndex] & 0xff;
                int green = color[rgbIndex + 1] & 0xff;
                int blue = color[rgbIndex + 2] & 0xff;
                if (grabBackground) {
                    sumRed += red;
                    sumGreen += green;
                    sumBlue += blue;
                    counted++;
                }
                GatePaint paint = GatePixel.classify(red, green, blue, liveMasks, liveBackground);
                summary.add(x, y, paint);
            }
        }
        if (grabBackground && counted > 0) {
            capturedBackground = new int[] {
                    (int) (sumRed / counted),
                    (int) (sumGreen / counted),
                    (int) (sumBlue / counted)
            };
            captureBackground = false;
        }
        feature = summary.feature();
        receivedNanos = captureTimeNanos;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        if (canvas == null || frameWidth <= 0 || frameHeight <= 0) {
            return;
        }
        int[] bounds = roi.pixels(frameWidth, frameHeight);
        float scale = scaleBmpPxToCanvasPx;
        canvas.drawRect(
                bounds[0] * scale,
                bounds[1] * scale,
                (bounds[0] + bounds[2]) * scale,
                (bounds[1] + bounds[3]) * scale,
                boxPaint);
    }

    public synchronized void close() {
        if (closed) {
            return;
        }
        closed = true;
        hsv.release();
        rgb.release();
        hsvRoi.release();
        rgbRoi.release();
    }

    private static GateFeature emptyFeature() {
        return new GateFeature(0, 0, 0, Double.NaN, Double.NaN, null, 0, 0, false, false);
    }
}
