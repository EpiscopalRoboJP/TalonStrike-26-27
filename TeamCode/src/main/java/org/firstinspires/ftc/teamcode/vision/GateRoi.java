package org.firstinspires.ftc.teamcode.vision;

/**
 * Normalized gate window inside the ball-camera frame. The starting box is
 * only a placeholder. Match indexing stays off until the bench locks a box
 * the driver has actually placed on the paddles.
 */
public final class GateRoi {
    public static final double START_X = 0.30;
    public static final double START_Y = 0.30;
    public static final double START_W = 0.40;
    public static final double START_H = 0.40;

    public final double x;
    public final double y;
    public final double w;
    public final double h;

    public GateRoi(double x, double y, double w, double h) {
        this.w = clamp(w, 0.05, 1.0);
        this.h = clamp(h, 0.05, 1.0);
        this.x = clamp(x, 0.0, 1.0 - this.w);
        this.y = clamp(y, 0.0, 1.0 - this.h);
    }

    public static GateRoi starting() {
        return new GateRoi(START_X, START_Y, START_W, START_H);
    }

    public GateRoi moved(double dx, double dy) {
        return new GateRoi(x + dx, y + dy, w, h);
    }

    public GateRoi resized(double dw, double dh) {
        return new GateRoi(x, y, w + dw, h + dh);
    }

    public boolean same(GateRoi other) {
        if (other == null) {
            return false;
        }
        return Math.abs(x - other.x) <= 0.002
                && Math.abs(y - other.y) <= 0.002
                && Math.abs(w - other.w) <= 0.002
                && Math.abs(h - other.h) <= 0.002;
    }

    /** Left, top, width, height in pixels. */
    public int[] pixels(int imageWidth, int imageHeight) {
        int left = clampInt((int) Math.round(x * imageWidth), 0, Math.max(0, imageWidth - 2));
        int top = clampInt((int) Math.round(y * imageHeight), 0, Math.max(0, imageHeight - 2));
        int right = clampInt((int) Math.round((x + w) * imageWidth), left + 1, Math.max(left + 1, imageWidth));
        int bottom = clampInt((int) Math.round((y + h) * imageHeight), top + 1, Math.max(top + 1, imageHeight));
        return new int[] {left, top, right - left, bottom - top};
    }

    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }

    private static int clampInt(int value, int low, int high) {
        return Math.max(low, Math.min(high, value));
    }
}
