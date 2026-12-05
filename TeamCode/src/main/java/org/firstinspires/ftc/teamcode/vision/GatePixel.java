package org.firstinspires.ftc.teamcode.vision;

/**
 * One RGB pixel in the gate ROI. Hue matches OpenCV's 0-180 8-bit HSV.
 */
public final class GatePixel {
    public final double hue;
    public final double saturation;
    public final double value;

    private GatePixel(double hue, double saturation, double value) {
        this.hue = hue;
        this.saturation = saturation;
        this.value = value;
    }

    public static GatePixel fromRgb(int red, int green, int blue) {
        double r = clamp255(red) / 255.0;
        double g = clamp255(green) / 255.0;
        double b = clamp255(blue) / 255.0;
        double max = Math.max(r, Math.max(g, b));
        double min = Math.min(r, Math.min(g, b));
        double delta = max - min;
        double hue = 0.0;
        if (delta > 0.0) {
            if (max == r) {
                hue = (g - b) / delta;
                if (g < b) {
                    hue += 6.0;
                }
            } else if (max == g) {
                hue = (b - r) / delta + 2.0;
            } else {
                hue = (r - g) / delta + 4.0;
            }
            hue /= 6.0;
        }
        double saturation = max == 0.0 ? 0.0 : delta / max;
        return new GatePixel(hue * 180.0, saturation * 255.0, max * 255.0);
    }

    /**
     * @param backgroundRgb measured background, or null when it has not been captured
     * @return null for background, for color outside red and blue, and for darkness
     *         that is not inside the black value band and darker than the background
     */
    public static GatePaint classify(int red, int green, int blue, GateMaskThresholds masks,
            int[] backgroundRgb) {
        if (masks == null) {
            return null;
        }
        GatePixel pixel = fromRgb(red, green, blue);
        boolean redHue = pixel.hue <= masks.redHueLowMax || pixel.hue >= masks.redHueHighMin;
        if (redHue && pixel.saturation >= masks.redSatMin && pixel.value >= masks.redValMin) {
            return GatePaint.RED;
        }
        if (pixel.hue >= masks.blueHueLow && pixel.hue <= masks.blueHueHigh
                && pixel.saturation >= masks.blueSatMin && pixel.value >= masks.blueValMin) {
            return GatePaint.BLUE;
        }
        if (backgroundRgb == null || backgroundRgb.length < 3) {
            return null;
        }
        if (pixel.saturation > masks.blackSatMax
                || pixel.value < masks.blackValMin
                || pixel.value > masks.blackValMax) {
            return null;
        }
        GatePixel holder = fromRgb(backgroundRgb[0], backgroundRgb[1], backgroundRgb[2]);
        if (pixel.value > holder.value - masks.blackContrastMin) {
            return null;
        }
        return GatePaint.BLACK;
    }

    private static int clamp255(int channel) {
        if (channel < 0) {
            return 0;
        }
        if (channel > 255) {
            return 255;
        }
        return channel;
    }
}
