package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Canvas;
import android.util.Log;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.core.MatOfInt;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;

import java.io.File;
import java.io.IOException;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;

/** Saves raw camera frames without putting image encoding or disk I/O on the drive loop. */
public final class PollenPracticeRecorder implements VisionProcessor, AutoCloseable {
    private final long interval;
    private final boolean gateCrop;
    private static final long MIN_FREE_BYTES = 64L * 1024 * 1024;
    private final File directory;
    private final ExecutorService writer = Executors.newSingleThreadExecutor();
    private final AtomicBoolean busy = new AtomicBoolean();
    private volatile boolean recording;
    private volatile String error;
    private volatile int saved;
    private long nextCapture;

    public PollenPracticeRecorder(File directory) {
        this(directory, false);
    }

    public PollenPracticeRecorder(File directory, boolean gateCrop) {
        this.directory = directory;
        this.gateCrop = gateCrop;
        interval = gateCrop ? 1 : TimeUnit.SECONDS.toNanos(1);
    }

    public void start() {
        recording = true;
    }

    public int saved() {
        return saved;
    }

    public String status() {
        return error == null ? directory.getName() : error;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (!recording || error != null || captureTimeNanos < nextCapture
                || !busy.compareAndSet(false, true)) {
            return null;
        }
        Mat snapshot = null;
        try {
            if (gateCrop) {
                Mat strip = frame.submat(0, 500, 500, 728);
                try {
                    snapshot = strip.clone();
                } finally {
                    strip.release();
                }
            } else {
                snapshot = frame.clone();
            }
            Mat captured = snapshot;
            writer.execute(() -> write(captured, captureTimeNanos));
            if (nextCapture == 0) {
                nextCapture = captureTimeNanos + interval;
            } else {
                nextCapture += ((captureTimeNanos - nextCapture) / interval + 1) * interval;
            }
        } catch (RuntimeException exception) {
            if (snapshot != null) {
                snapshot.release();
            }
            fail(exception);
            busy.set(false);
        }
        return null;
    }

    private void write(Mat rgb, long timestamp) {
        Mat bgr = null;
        MatOfInt params = null;
        File partial = new File(directory, ".writing.jpg");
        try {
            if (!directory.isDirectory() && !directory.mkdirs()) {
                throw new IOException("Cannot create " + directory);
            }
            if (directory.getUsableSpace() < MIN_FREE_BYTES) {
                throw new IOException("Less than 64 MB free");
            }
            bgr = new Mat();
            params = new MatOfInt(Imgcodecs.IMWRITE_JPEG_QUALITY, 92);
            Imgproc.cvtColor(rgb, bgr, rgb.channels() == 4 ? Imgproc.COLOR_RGBA2BGR : Imgproc.COLOR_RGB2BGR);
            File target = new File(directory,
                    String.format(Locale.US, "frame_%05d_%d.jpg", saved + 1, timestamp));
            if (!Imgcodecs.imwrite(partial.getAbsolutePath(), bgr, params) || !partial.renameTo(target)) {
                throw new IOException("Cannot save " + target.getName());
            }
            saved++;
        } catch (IOException | RuntimeException exception) {
            fail(exception);
        } finally {
            if (partial.isFile() && !partial.delete()) {
                Log.w("PollenPractice", "Could not remove incomplete image " + partial);
            }
            if (params != null) {
                params.release();
            }
            if (bgr != null) {
                bgr.release();
            }
            rgb.release();
            busy.set(false);
        }
    }

    private void fail(Exception exception) {
        error = exception.getMessage() == null ? exception.getClass().getSimpleName() : exception.getMessage();
        Log.e("PollenPractice", error, exception);
    }

    @Override
    public void onDrawFrame(Canvas canvas, int width, int height, float scale, float density, Object context) {
    }

    @Override
    public void close() {
        recording = false;
        writer.shutdown();
    }
}
