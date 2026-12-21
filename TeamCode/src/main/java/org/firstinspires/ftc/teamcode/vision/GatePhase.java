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
    private final float[][] samples = new float[180][300];
    private final double[] errors = new double[180];
    private final float[] query = new float[300];
    private final byte[] pixels = new byte[400];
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
        Mat crop = frame.submat(0, 500, 500, 728);
        try {
            Imgproc.resize(crop, strip, new Size(1, 100), 0, 0, Imgproc.INTER_AREA);
        } finally {
            crop.release();
        }
        strip.get(0, 0, pixels);
        int channels = frame.channels();
        for (int i = 0; i < 100; i++) {
            int j = i * channels;
            float r = (pixels[j] & 255) / 255f;
            float g = (pixels[j + 1] & 255) / 255f;
            float b = (pixels[j + 2] & 255) / 255f;
            query[i] = r - g;
            query[i + 100] = b - r;
            query[i + 200] = .2f * (r + g + b);
        }
        int best = 0;
        for (int i = 0; i < samples.length; i++) {
            double sum = 0;
            float[] sample = samples[i];
            for (int j = 0; j < query.length; j++) {
                double delta = query[j] - sample[j];
                sum += delta * delta;
            }
            errors[i] = sum / query.length;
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
