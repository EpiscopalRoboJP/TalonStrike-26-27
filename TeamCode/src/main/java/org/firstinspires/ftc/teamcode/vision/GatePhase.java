package org.firstinspires.ftc.teamcode.vision;

import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

import java.io.BufferedInputStream;
import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;

/** Timing-calibrated visual phase, positive in the direction of positive CR power. */
final class GatePhase implements AutoCloseable {
    private static final int CROP_TOP = 0;
    private static final int CROP_BOTTOM = 500;
    private static final int CROP_LEFT = 500;
    private static final int CROP_RIGHT = 728;
    private static final int ROWS = 100;
    private static final int FEATURES = 3;
    private static final int MIN_VISIBLE_ROWS = 60;
    private static final double MAX_CHANNEL_SHIFT = .15;
    private static final Size STRIP_SIZE = new Size(1, ROWS);

    private final float[][] samples = new float[180][300];
    private final double[] errors = new double[180];
    private final float[] query = new float[FEATURES * ROWS];
    private final byte[] rgb = new byte[ROWS * 3];
    private final byte[] rgba = new byte[ROWS * 4];
    private final byte[] cropPixels = new byte[(CROP_BOTTOM - CROP_TOP) * (CROP_RIGHT - CROP_LEFT) * 4];
    private final boolean[] visible = new boolean[ROWS];
    private final Mat strip = new Mat();
    double residual;

    GatePhase(File file) throws IOException {
        try (DataInputStream in = new DataInputStream(new BufferedInputStream(new FileInputStream(file)))) {
            if (file.length() != 216004 || in.readInt() != 0x47504831) {
                throw new IOException("Invalid gate phase file");
            }
            for (float[] sample : samples) {
                for (int i = 0; i < sample.length; i++) {
                    float value = in.readFloat();
                    if (!(Math.abs(value) <= 1)) throw new IOException("Invalid gate phase sample");
                    sample[i] = value;
                }
            }
        } catch (IOException failure) {
            close();
            throw failure;
        }
    }

    double estimate(Mat frame) {
        Mat crop = frame.submat(CROP_TOP, CROP_BOTTOM, CROP_LEFT, CROP_RIGHT);
        try {
            Imgproc.resize(crop, strip, STRIP_SIZE, 0, 0, Imgproc.INTER_AREA);
            readQuery(crop.channels());
            matchUnmodified();
            double phase = bestMatch();
            if (Double.isFinite(phase)) {
                return phase;
            }

            int visibleRows = findVisibleRows(crop);
            if (visibleRows < MIN_VISIBLE_ROWS) {
                return Double.NaN;
            }
            matchVisibleRows(visibleRows);
            return bestMatch();
        } finally {
            crop.release();
        }
    }

    private void readQuery(int channels) {
        byte[] pixels = channels == 3 ? rgb : rgba;
        strip.get(0, 0, pixels);
        for (int i = 0; i < ROWS; i++) {
            int j = i * channels;
            float r = (pixels[j] & 255) / 255f;
            float g = (pixels[j + 1] & 255) / 255f;
            float b = (pixels[j + 2] & 255) / 255f;
            query[i] = r - g;
            query[i + ROWS] = b - r;
            query[i + 2 * ROWS] = .2f * (r + g + b);
        }
    }

    private void matchUnmodified() {
        for (int i = 0; i < samples.length; i++) {
            double sum = 0;
            float[] sample = samples[i];
            for (int j = 0; j < query.length; j++) {
                double delta = query[j] - sample[j];
                sum += delta * delta;
            }
            errors[i] = sum / query.length;
        }
    }

    private int findVisibleRows(Mat crop) {
        int channels = crop.channels();
        int pixelsPerRow = crop.rows() / ROWS * crop.cols();
        crop.get(0, 0, cropPixels);

        int count = 0;
        for (int row = 0; row < ROWS; row++) {
            int yellow = 0;
            int end = (row + 1) * pixelsPerRow * channels;
            for (int p = row * pixelsPerRow * channels; p < end; p += channels) {
                int r = cropPixels[p] & 255;
                int g = cropPixels[p + 1] & 255;
                int b = cropPixels[p + 2] & 255;
                if (r > 130 && g > .68 * r && r - b > 35 && g - b > 30) {
                    yellow++;
                }
            }
            // Each feature row averages five image rows. Skip bins obscured by pollen.
            visible[row] = yellow <= pixelsPerRow / 10;
            if (visible[row]) count++;
        }
        return count;
    }

    private void matchVisibleRows(int visibleRows) {
        for (int i = 0; i < samples.length; i++) {
            float[] sample = samples[i];
            double squaredError = 0;
            for (int feature = 0; feature < FEATURES; feature++) {
                int start = feature * ROWS;
                double sum = 0;
                double squares = 0;
                for (int row = 0; row < ROWS; row++) {
                    if (!visible[row]) continue;
                    double delta = query[start + row] - sample[start + row];
                    sum += delta;
                    squares += delta * delta;
                }
                // Fit a bounded per-channel shift for changes in light and color balance.
                double shift = Math.max(-MAX_CHANNEL_SHIFT, Math.min(MAX_CHANNEL_SHIFT, sum / visibleRows));
                squaredError += squares - 2 * shift * sum + visibleRows * shift * shift;
            }
            errors[i] = Math.max(0, squaredError) / (FEATURES * visibleRows);
        }
    }

    private double bestMatch() {
        int best = 0;
        for (int i = 1; i < errors.length; i++) {
            if (errors[i] < errors[best]) best = i;
        }
        residual = Math.sqrt(errors[best]);
        if (residual > .055) return Double.NaN;
        for (int i = 0; i < samples.length; i++) {
            int gap = Math.abs(i - best);
            if (gap > 8 && gap < 172 && Math.sqrt(errors[i]) < residual + .008) return Double.NaN;
        }
        double left = errors[(best + 179) % 180];
        double right = errors[(best + 1) % 180];
        double offset = .5 * (left - right) / Math.max(1e-10, left + right - 2 * errors[best]);
        return (360 + 2 * (best + offset)) % 360;
    }

    @Override public void close() {
        strip.release();
    }
}
