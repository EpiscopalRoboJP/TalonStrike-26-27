package org.firstinspires.ftc.teamcode.vision;

import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/** Bench-only center scorer. The PCM1 format and feature order match vision/pollen_centers.py. */
public final class PollenCenterModel implements AutoCloseable {
    public static final String FILE_NAME = "pollen_centers.bin";
    private static final int WIDTH = 160;
    private static final int HEIGHT = 90;
    private static final int PIXELS = WIDTH * HEIGHT;
    private static final int CHANNELS = 7;
    private static final int[] SPACING = {5, 9};
    private static final int[] SIGMA = {2, 5};
    private static final int KERNEL_COUNT = CHANNELS * SPACING.length;
    private static final Size SIZE = new Size(WIDTH, HEIGHT);
    private static final Size AUTO = new Size(0, 0);

    private final float threshold;
    private final float bias;
    private final Mat[] kernels = new Mat[KERNEL_COUNT];
    private final Mat thumbnail = new Mat();
    private final Mat plane = new Mat(HEIGHT, WIDTH, CvType.CV_32F);
    private final Mat smooth = new Mat();
    private final Mat filtered = new Mat();
    private final Mat scores = new Mat(HEIGHT, WIDTH, CvType.CV_32F);
    private final Mat peaks = new Mat();
    private final Mat peakWindow = Mat.ones(13, 13, CvType.CV_8U);
    private final byte[] pixels = new byte[PIXELS * 4];
    private final float[][] planes = new float[CHANNELS][PIXELS];
    private final float[] scoreValues = new float[PIXELS];
    private final float[] peakValues = new float[PIXELS];

    private PollenCenterModel(float threshold, float[] weights) {
        this.threshold = threshold;
        bias = weights[weights.length - 1];
        for (int i = 0; i < kernels.length; i++) {
            int spacing = SPACING[i % SPACING.length];
            int side = 4 * spacing + 1;
            float[] values = new float[side * side];
            for (int y = 0; y < 5; y++) {
                for (int x = 0; x < 5; x++) {
                    values[y * spacing * side + x * spacing] = weights[25 * i + 5 * y + x];
                }
            }
            kernels[i] = new Mat(side, side, CvType.CV_32F);
            kernels[i].put(0, 0, values);
        }
    }

    public float threshold() {
        return threshold;
    }

    public static PollenCenterModel load(File file) throws IOException {
        float[] weights = new float[KERNEL_COUNT * 25 + 1];
        try (DataInputStream input = new DataInputStream(new FileInputStream(file))) {
            if (file.length() != 8 + weights.length * 4 || input.readInt() != 0x50434d31) {
                throw new IOException("Invalid pollen center model file");
            }
            float threshold = input.readFloat();
            if (!(threshold > 0 && threshold < 1)) {
                throw new IOException("Invalid pollen center threshold");
            }
            for (int i = 0; i < weights.length; i++) {
                weights[i] = input.readFloat();
                if (Float.isNaN(weights[i]) || Float.isInfinite(weights[i])) {
                    throw new IOException("Invalid pollen center weight");
                }
            }
            return new PollenCenterModel(threshold, weights);
        }
    }

    void capture(Mat frame) {
        int channels = frame.channels();
        if (frame.cols() != 1280 || frame.rows() != 720 || frame.depth() != CvType.CV_8U
                || (channels != 3 && channels != 4)) {
            throw new IllegalArgumentException("Pollen center model requires 1280x720 RGB(A)");
        }
        Imgproc.resize(frame, thumbnail, SIZE, 0, 0, Imgproc.INTER_AREA);
    }

    /** The caller owns the thumbnail exclusively until prediction completes. */
    List<Point> predictCaptured() {
        int channels = thumbnail.channels();
        thumbnail.get(0, 0, pixels);
        for (int i = 0; i < PIXELS; i++) {
            int offset = channels * i;
            float red = (pixels[offset] & 255) / 255f;
            float green = (pixels[offset + 1] & 255) / 255f;
            float blue = (pixels[offset + 2] & 255) / 255f;
            float brightness = (red + green) / 2;
            float yellow = unit((Math.min(red, green) - blue) * 8)
                    * unit(1 - Math.abs(red - green) * 6);
            planes[0][i] = yellow;
            planes[1][i] = yellow * unit((brightness - .35f) * 3);
            planes[2][i] = yellow * unit((.85f - brightness) * 3);
            planes[3][i] = unit((brightness - .65f) * 3);
            planes[4][i] = brightness;
            planes[5][i] = unit((red - green) * 4);
            planes[6][i] = unit((blue - red) * 4);
        }
        scores.setTo(new Scalar(bias));
        Point center = new Point(-1, -1);
        for (int i = 0; i < CHANNELS; i++) {
            plane.put(0, 0, planes[i]);
            for (int scale = 0; scale < SPACING.length; scale++) {
                Imgproc.GaussianBlur(plane, smooth, AUTO, SIGMA[scale]);
                Imgproc.filter2D(smooth, filtered, -1, kernels[i * SPACING.length + scale],
                        center, 0, Core.BORDER_REPLICATE);
                Core.add(scores, filtered, scores);
            }
        }
        Imgproc.dilate(scores, peaks, peakWindow);
        scores.get(0, 0, scoreValues);
        peaks.get(0, 0, peakValues);
        List<Point> result = new ArrayList<>();
        for (int y = 3; y < HEIGHT; y++) {
            for (int x = 25; x < 145; x++) {
                int index = WIDTH * y + x;
                if (scoreValues[index] >= threshold && scoreValues[index] == peakValues[index]) {
                    result.add(new Point(8 * x, 8 * y));
                }
            }
        }
        return result;
    }

    private static float unit(float value) {
        return Math.max(0, Math.min(1, value));
    }

    @Override
    public void close() {
        for (Mat kernel : kernels) {
            kernel.release();
        }
        thumbnail.release();
        plane.release();
        smooth.release();
        filtered.release();
        scores.release();
        peaks.release();
        peakWindow.release();
    }
}
