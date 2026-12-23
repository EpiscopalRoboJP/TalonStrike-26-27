package org.firstinspires.ftc.teamcode.vision;

import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

import java.io.BufferedInputStream;
import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;

/** Fixed-camera pose matcher. File format and features match vision/paddle_sweep.py. */
public final class GateSweepModel {
    public static final String FILE_NAME = "gate_sweep_model.bin";
    private static final int CELLS = 48 * 40;
    private static final int FEATURES = 3 * CELLS;
    private final float[] angles;
    private final float[][] templates;
    private final float[][] deltas;
    private final double[] norms;
    private final double[] candidates;
    private final double[] scores;
    private final float blur;
    private final float detailWeight;

    private GateSweepModel(float[] angles, float[][] templates, float blur, float detailWeight)
            throws IOException {
        this.angles = angles;
        this.templates = templates;
        this.blur = blur;
        this.detailWeight = detailWeight;
        int segments = angles.length - 1;
        deltas = new float[segments][FEATURES];
        norms = new double[segments];
        candidates = new double[segments];
        scores = new double[segments];
        for (int i = 0; i < segments; i++) {
            for (int j = 0; j < FEATURES; j++) {
                float delta = templates[i + 1][j] - templates[i][j];
                deltas[i][j] = delta;
                norms[i] += (double) delta * delta;
            }
            if (Double.isInfinite(norms[i]) || norms[i] <= 1e-9) {
                throw new IOException("Invalid adjacent gate templates");
            }
        }
    }

    public static GateSweepModel load(File file) throws IOException {
        try (DataInputStream input = new DataInputStream(
                new BufferedInputStream(new FileInputStream(file)))) {
            int magic = input.readInt();
            boolean legacy = magic == 0x47534d31;
            if (!legacy && magic != 0x47534d32) {
                throw new IOException("Invalid gate sweep model header");
            }
            int count = input.readInt();
            int headerSize = legacy ? 8 : 16;
            if (count < 2 || count > 1000
                    || file.length() != headerSize + 4L * count * (FEATURES + 1)) {
                throw new IOException("Invalid gate sweep model size");
            }
            float blur = legacy ? 2 : readFinite(input);
            float detailWeight = legacy ? 3 : readFinite(input);
            if (blur < 0 || blur > 4 || detailWeight <= 0 || detailWeight > 4) {
                throw new IOException("Invalid gate sweep feature parameters");
            }
            float[] angles = new float[count];
            float[][] templates = new float[count][FEATURES];
            for (int i = 0; i < count; i++) {
                angles[i] = readFinite(input);
                if (i > 0 && angles[i] <= angles[i - 1]) {
                    throw new IOException("Gate sweep model angles must increase");
                }
                for (int j = 0; j < FEATURES; j++) {
                    templates[i][j] = readFinite(input);
                }
            }
            return new GateSweepModel(angles, templates, blur, detailWeight);
        }
    }

    private static float readFinite(DataInputStream input) throws IOException {
        float value = input.readFloat();
        if (Float.isInfinite(value) || Float.isNaN(value)) {
            throw new IOException("Non-finite gate sweep model value");
        }
        return value;
    }

    /** Returns signed commanded-equivalent degrees, or NaN for a poor or ambiguous match. */
    public double estimate(Mat frame) {
        if (frame.cols() != 1280 || frame.rows() != 720
                || (frame.channels() != 3 && frame.channels() != 4)) {
            return Double.NaN;
        }
        Mat crop = frame.submat(0, 480, 320, 896);
        Mat small = new Mat();
        Mat gray = new Mat(40, 48, CvType.CV_32F);
        try {
            Imgproc.resize(crop, small, new Size(48, 40), 0, 0, Imgproc.INTER_AREA);
            small.convertTo(small, CvType.CV_32F, 1.0 / 255);
            Size automatic = new Size(0, 0);
            if (blur > 0) {
                Imgproc.GaussianBlur(small, small, automatic, blur);
            }
            int channels = small.channels();
            float[] pixels = new float[CELLS * channels];
            float[] luminance = new float[CELLS];
            float[] blurred = new float[CELLS];
            float[] features = new float[FEATURES];
            small.get(0, 0, pixels);
            for (int i = 0; i < CELLS; i++) {
                int pixel = i * channels;
                float red = pixels[pixel];
                float green = pixels[pixel + 1];
                float blue = pixels[pixel + 2];
                features[i] = red - green;
                features[CELLS + i] = blue - red;
                luminance[i] = (red + green + blue) / 3;
            }
            gray.put(0, 0, luminance);
            Imgproc.GaussianBlur(gray, gray, automatic, 4);
            gray.get(0, 0, blurred);
            for (int i = 0; i < CELLS; i++) {
                features[2 * CELLS + i] = detailWeight * (luminance[i] - blurred[i]);
            }
            return match(features);
        } finally {
            gray.release();
            small.release();
            crop.release();
        }
    }

    double match(float[] features) {
        int best = 0;
        for (int i = 0; i < deltas.length; i++) {
            double dot = 0;
            double squared = 0;
            for (int j = 0; j < FEATURES; j++) {
                double offset = features[j] - templates[i][j];
                dot += offset * deltas[i][j];
                squared += offset * offset;
            }
            double fraction = Math.max(0, Math.min(1, dot / norms[i]));
            scores[i] = Math.max(0, squared - 2 * fraction * dot + fraction * fraction * norms[i])
                    / FEATURES;
            candidates[i] = angles[i] + fraction * (angles[i + 1] - angles[i]);
            if (scores[i] < scores[best]) {
                best = i;
            }
        }
        double angle = candidates[best];
        double other = Double.POSITIVE_INFINITY;
        for (int i = 0; i < candidates.length; i++) {
            if (Math.abs(candidates[i] - angle) > 20) {
                other = Math.min(other, scores[i]);
            }
        }
        double separation = 1 - scores[best] / Math.max(other, 1e-12);
        return Math.sqrt(scores[best]) <= 0.07 && separation >= 0.10 ? angle : Double.NaN;
    }
}
