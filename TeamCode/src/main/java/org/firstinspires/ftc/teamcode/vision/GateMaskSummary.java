package org.firstinspires.ftc.teamcode.vision;

/**
 * Counts classified ROI pixels. Small specks drop out. Two large colors are a
 * blend, not a paddle. A paddle pixel on the ROI border marks the view clipped.
 */
public final class GateMaskSummary {
    private final int width;
    private final int height;
    private final double minFraction;
    private final double blendFraction;
    private int red;
    private int blue;
    private int black;
    private long redX;
    private long redY;
    private long blueX;
    private long blueY;
    private long blackX;
    private long blackY;
    private boolean clipped;

    public GateMaskSummary(int width, int height, double minFraction, double blendFraction) {
        this.width = Math.max(1, width);
        this.height = Math.max(1, height);
        this.minFraction = minFraction;
        this.blendFraction = blendFraction;
    }

    public void add(int x, int y, GatePaint paint) {
        if (paint == null) {
            return;
        }
        if (x <= 0 || y <= 0 || x >= width - 1 || y >= height - 1) {
            clipped = true;
        }
        if (paint == GatePaint.RED) {
            red++;
            redX += x;
            redY += y;
        } else if (paint == GatePaint.BLUE) {
            blue++;
            blueX += x;
            blueY += y;
        } else if (paint == GatePaint.BLACK) {
            black++;
            blackX += x;
            blackY += y;
        }
    }

    public GateFeature feature() {
        int pixels = width * height;
        double redArea = countArea(red, pixels);
        double blueArea = countArea(blue, pixels);
        double blackArea = countArea(black, pixels);
        double[] areas = new double[] {redArea, blueArea, blackArea};
        GatePaint[] paints = new GatePaint[] {GatePaint.RED, GatePaint.BLUE, GatePaint.BLACK};
        int best = -1;
        int second = -1;
        for (int i = 0; i < areas.length; i++) {
            if (areas[i] < minFraction) {
                continue;
            }
            if (best < 0 || areas[i] > areas[best]) {
                second = best;
                best = i;
            } else if (second < 0 || areas[i] > areas[second]) {
                second = i;
            }
        }
        if (best < 0) {
            return empty(redArea, blueArea, blackArea);
        }
        double secondArea = second < 0 ? 0.0 : areas[second];
        boolean blend = secondArea >= blendFraction && secondArea >= areas[best] * 0.40;
        double coverage = redArea + blueArea + blackArea;
        GatePaint dominant = blend ? null : paints[best];
        double confidence = 0.0;
        if (!blend && !clipped && areas[best] > 0.0) {
            confidence = areas[best] * (1.0 - secondArea / areas[best]);
            if (confidence > 1.0) {
                confidence = 1.0;
            }
        }
        double[] centroid = centroid(paints[best]);
        return new GateFeature(redArea, blueArea, blackArea, centroid[0], centroid[1], dominant,
                coverage, confidence, clipped, blend);
    }

    private GateFeature empty(double redArea, double blueArea, double blackArea) {
        return new GateFeature(redArea, blueArea, blackArea, Double.NaN, Double.NaN, null,
                redArea + blueArea + blackArea, 0.0, clipped, false);
    }

    private double countArea(int count, int pixels) {
        return pixels <= 0 ? 0.0 : (double) count / (double) pixels;
    }

    private double[] centroid(GatePaint paint) {
        int count;
        long sumX;
        long sumY;
        if (paint == GatePaint.RED) {
            count = red;
            sumX = redX;
            sumY = redY;
        } else if (paint == GatePaint.BLUE) {
            count = blue;
            sumX = blueX;
            sumY = blueY;
        } else {
            count = black;
            sumX = blackX;
            sumY = blackY;
        }
        if (count <= 0) {
            return new double[] {Double.NaN, Double.NaN};
        }
        double meanX = (double) sumX / (double) count;
        double meanY = (double) sumY / (double) count;
        double signedX = width <= 1 ? 0.0 : (meanX / (double) (width - 1) - 0.5) * 2.0;
        double signedY = height <= 1 ? 0.0 : (meanY / (double) (height - 1) - 0.5) * 2.0;
        return new double[] {signedX, signedY};
    }
}
