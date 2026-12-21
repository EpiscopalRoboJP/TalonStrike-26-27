package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Canvas;
import android.util.Log;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.CvType;
import org.opencv.core.Core;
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
    private static final double MAX_MATCH_ERROR = .080;
    private static final int EDGE_TOLERANCE_PX = 8;
    private static final double MIN_MARGIN = .055;

    public static final class Reading {
        public final int pocket;
        public final int closest;
        public final double error;
        public final long timestamp;
        public final int edgeOffsetPx;
        public final double phase;

        public Reading(int pocket, int closest, double error, long timestamp, int edgeOffsetPx) {
            this(pocket, closest, error, timestamp, edgeOffsetPx, Double.NaN);
        }

        public Reading(int pocket, int closest, double error, long timestamp, int edgeOffsetPx, double phase) {
            this.phase = phase;
            this.pocket = pocket;
            this.closest = closest;
            this.error = error;
            this.timestamp = timestamp;
            this.edgeOffsetPx = edgeOffsetPx;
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
    public static final int NO_EDGE = Integer.MIN_VALUE;
    private final int[] referenceEdges = new int[3];
    private final Mat profile = new Mat();
    private final float[] rows = new float[366 * 4];
    private final int[] referenceSeams = new int[3];
    private int seam;
    private int edge;
    private long lastLog;
    private volatile Reading reading = new Reading(-1, -1, Double.POSITIVE_INFINITY, 0, NO_EDGE);
    private boolean closed;
    private GatePhase model;

    public boolean hasPhaseModel() {
        return model != null;
    }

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
                    if (vision.edge == NO_EDGE) {
                        throw new IOException("No paddle edge in " + file.getName());
                    }
                    vision.referenceEdges[i] = vision.edge;
                    vision.referenceSeams[i] = vision.seam;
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
            File phase = new File(directory, "gate_phase.bin");
            if (phase.isFile()) vision.model = new GatePhase(phase);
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
        int offset = edge == NO_EDGE ? NO_EDGE : edge - referenceEdges[closest];
        // The lower edge can cross the same row twice. Check the upper seam
        // on paddles where it was distinct in the reference (black and blue).
        boolean aligned = referenceSeams[closest] == NO_EDGE
                || (seam != NO_EDGE && Math.abs(seam - referenceSeams[closest]) <= 4);
        // Red shifts with exposure in an empty bay. Require both the red upper
        // surface and tighter geometry before accepting a larger color residual.
        boolean red = closest == 0 && offset >= -5 && offset <= 5 && best <= .14
                && upperRed(feature) && upperRed(references[0]);
        int pocket = (best <= MAX_MATCH_ERROR || red) && second - best >= MIN_MARGIN
                && aligned && offset != NO_EDGE && Math.abs(offset) <= EDGE_TOLERANCE_PX ? closest : -1;
        double phase = model == null ? Double.NaN : model.estimate(frame);
        if (model != null) {
            int sector = (int) Math.round(phase / 120);
            pocket = Math.abs(phase - 120 * sector) <= 4 ? (3 - sector) % 3 : -1;
        }
        if (reading.pocket != pocket || captureTimeNanos - lastLog >= 500_000_000L) {
            Log.i("GatePocketVision", "pocket=" + (pocket + 1) + ", closest="
                    + (closest + 1) + ", error=" + best + ", edgePx=" + offset
                    + ", phase=" + phase + ", rms=" + (model == null ? "-" : model.residual)
                    + ", ageMs=" + (System.nanoTime() - captureTimeNanos) / 1_000_000);
            lastLog = captureTimeNanos;
        }
        reading = new Reading(pocket, closest, best, captureTimeNanos, offset, phase);
        return null;
    }

    private boolean extract(Mat frame, boolean bgr) {
        int channels = frame.channels();
        if (frame.cols() != 1280 || frame.rows() != 720 || (channels != 3 && channels != 4)) {
            return false;
        }
        // Average across the paddle to suppress holes, glare and individual ball edges.
        Mat strip = frame.submat(124, 490, 500, 728);
        try {
            Core.reduce(strip, profile, 1, Core.REDUCE_AVG, CvType.CV_32F);
            profile.get(0, 0, rows);
        } finally {
            strip.release();
        }
        seam = NO_EDGE;
        double rise = 15 * 3;
        for (int y = 0; y < 70; y++) {
            double delta = 0;
            for (int c = 0; c < 3; c++) {
                delta += rows[(y + 6) * channels + c] - rows[y * channels + c];
            }
            if (delta > rise) {
                rise = delta;
                seam = 127 + y;
            }
        }
        edge = NO_EDGE;
        double strongest = 60 * 60;
        for (int y = 216; y < 360; y++) {
            double strength = 0;
            for (int c = 0; c < 3; c++) {
                double delta = rows[(y + 6) * channels + c] - rows[y * channels + c];
                strength += delta * delta;
            }
            if (strength > strongest) {
                strongest = strength;
                edge = 127 + y;
            }
        }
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

    private static boolean upperRed(float[] sample) {
        double sum = 0;
        for (int i = 0; i < CELLS / 4; i++) {
            sum += sample[i];
        }
        return sum / (CELLS / 4) > .35;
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
        profile.release();
        if (model != null) model.close();
        gray.release();
        blurredGray.release();
    }
}
