package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Canvas;
import android.util.Log;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;

import java.io.File;
import java.io.IOException;

/** Recognizes the three saved pocket stops, with no angle extrapolation between them. */
public final class GatePocketVision implements VisionProcessor, AutoCloseable {
    public static final String DIRECTORY = "gate_pockets";
    private static final int CELLS = 24 * 40;
    private static final Size SMALL = new Size(24, 40);
    private static final Size AUTO = new Size(0, 0);
    private static final double MAX_MATCH_ERROR = .060;
    private static final double MIN_MARGIN = .055;

    public static final class Reading {
        public final int pocket;
        public final int closest;
        public final double error;
        public final long timestamp;

        private Reading(int pocket, int closest, double error, long timestamp) {
            this.pocket = pocket;
            this.closest = closest;
            this.error = error;
            this.timestamp = timestamp;
        }
    }

    private final float[][] references = new float[3][];
    private final Mat small = new Mat();
    private final Mat gray = new Mat(40, 24, CvType.CV_32F);
    private final Mat blurredGray = new Mat();
    private final float[] pixels = new float[4 * CELLS];
    private final float[] light = new float[CELLS];
    private final float[] blur = new float[CELLS];
    private final float[] feature = new float[3 * CELLS];
    private volatile Reading reading = new Reading(-1, -1, Double.POSITIVE_INFINITY, 0);
    private boolean closed;

    public static GatePocketVision load(File directory) throws IOException {
        GatePocketVision vision = new GatePocketVision();
        try {
            for (int i = 0; i < 3; i++) {
                File file = new File(directory, "pocket_" + (i + 1) + ".png");
                Mat frame = Imgcodecs.imread(file.getAbsolutePath(), Imgcodecs.IMREAD_COLOR);
                try {
                    if (!vision.extract(frame, true)) {
                        throw new IOException("Expected a 1280x720 reference: " + file.getName());
                    }
                    vision.references[i] = vision.feature.clone();
                } finally {
                    frame.release();
                }
            }
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < i; j++) {
                    if (distance(vision.references[i], vision.references[j]) < 2 * MAX_MATCH_ERROR) {
                        throw new IOException("Gate reference images are too similar");
                    }
                }
            }
            return vision;
        } catch (IOException | RuntimeException exception) {
            vision.close();
            throw exception;
        }
    }

    public Reading reading() {
        return reading;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public synchronized Object processFrame(Mat frame, long captureTimeNanos) {
        // Analyze raw pixels, before any pollen overlay is drawn.
        if (closed || !extract(frame, false)) {
            return null;
        }
        double best = Double.POSITIVE_INFINITY;
        double second = best;
        int closest = -1;
        for (int i = 0; i < references.length; i++) {
            double error = distance(feature, references[i]);
            if (error < best) {
                second = best;
                best = error;
                closest = i;
            } else {
                second = Math.min(second, error);
            }
        }
        int pocket = best <= MAX_MATCH_ERROR && second - best >= MIN_MARGIN ? closest : -1;
        if (reading.timestamp == 0) {
            Log.i("GatePocketVision", "First frame: pocket=" + (pocket + 1) + ", closest="
                    + (closest + 1) + ", error=" + best);
        }
        reading = new Reading(pocket, closest, best, captureTimeNanos);
        return null;
    }

    private boolean extract(Mat frame, boolean bgr) {
        int channels = frame.channels();
        if (frame.cols() != 1280 || frame.rows() != 720 || (channels != 3 && channels != 4)) {
            return false;
        }
        // Keep the central gate surface and its lower edge, away from balls on either side.
        Mat crop = frame.submat(80, 462, 500, 728);
        try {
            Imgproc.resize(crop, small, SMALL, 0, 0, Imgproc.INTER_AREA);
        } finally {
            crop.release();
        }
        small.convertTo(small, CvType.CV_32F, 1.0 / 255);
        Imgproc.GaussianBlur(small, small, AUTO, 1);
        small.get(0, 0, pixels);
        for (int i = 0; i < CELLS; i++) {
            int offset = channels * i;
            float red = pixels[offset + (bgr ? 2 : 0)];
            float green = pixels[offset + 1];
            float blue = pixels[offset + (bgr ? 0 : 2)];
            light[i] = (red + green + blue) / 3;
            feature[i] = red - green;
            feature[CELLS + i] = blue - red;
        }
        gray.put(0, 0, light);
        Imgproc.GaussianBlur(gray, blurredGray, AUTO, 4);
        blurredGray.get(0, 0, blur);
        for (int i = 0; i < CELLS; i++) {
            feature[2 * CELLS + i] = light[i] - blur[i];
        }
        return true;
    }

    private static double distance(float[] a, float[] b) {
        double squared = 0;
        for (int i = 0; i < a.length; i++) {
            double difference = a[i] - b[i];
            squared += difference * difference;
        }
        return Math.sqrt(squared / a.length);
    }

    @Override
    public void onDrawFrame(Canvas canvas, int width, int height, float scale, float density, Object context) {
    }

    @Override
    public synchronized void close() {
        // VisionPortal.close() is asynchronous; a late callback must not touch released Mats.
        if (closed) {
            return;
        }
        closed = true;
        small.release();
        gray.release();
        blurredGray.release();
    }
}
