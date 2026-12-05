package org.firstinspires.ftc.teamcode.vision;

/**
 * Untuned HSV gates for the three paints. They are not measurements of this
 * robot's paddles. Red uses both ends of hue. Black is a dark band only:
 * low saturation, value between the min and max, and darker than the captured
 * background by the contrast gap. A dull bright pixel or a soft shadow is not black.
 * Hue is OpenCV's 0-180 range. Saturation and value are 0-255.
 */
public final class GateMaskThresholds {
    public static final double START_RED_HUE_LOW = 10;
    public static final double START_RED_HUE_HIGH = 170;
    public static final double START_RED_SAT = 80;
    public static final double START_RED_VAL = 50;
    public static final double START_BLUE_HUE_LOW = 90;
    public static final double START_BLUE_HUE_HIGH = 130;
    public static final double START_BLUE_SAT = 80;
    public static final double START_BLUE_VAL = 50;
    public static final double START_BLACK_SAT = 50;
    public static final double START_BLACK_VAL_MIN = 0;
    public static final double START_BLACK_VAL_MAX = 70;
    public static final double START_BLACK_CONTRAST = 40;

    public final double redHueLowMax;
    public final double redHueHighMin;
    public final double redSatMin;
    public final double redValMin;
    public final double blueHueLow;
    public final double blueHueHigh;
    public final double blueSatMin;
    public final double blueValMin;
    public final double blackSatMax;
    public final double blackValMin;
    public final double blackValMax;
    public final double blackContrastMin;

    public GateMaskThresholds(double redHueLowMax, double redHueHighMin, double redSatMin,
            double redValMin, double blueHueLow, double blueHueHigh, double blueSatMin,
            double blueValMin, double blackSatMax, double blackValMin, double blackValMax,
            double blackContrastMin) {
        this.redHueLowMax = redHueLowMax;
        this.redHueHighMin = redHueHighMin;
        this.redSatMin = redSatMin;
        this.redValMin = redValMin;
        this.blueHueLow = blueHueLow;
        this.blueHueHigh = blueHueHigh;
        this.blueSatMin = blueSatMin;
        this.blueValMin = blueValMin;
        this.blackSatMax = blackSatMax;
        this.blackValMin = blackValMin;
        this.blackValMax = blackValMax;
        this.blackContrastMin = blackContrastMin;
    }

    public static GateMaskThresholds starting() {
        return new GateMaskThresholds(
                START_RED_HUE_LOW,
                START_RED_HUE_HIGH,
                START_RED_SAT,
                START_RED_VAL,
                START_BLUE_HUE_LOW,
                START_BLUE_HUE_HIGH,
                START_BLUE_SAT,
                START_BLUE_VAL,
                START_BLACK_SAT,
                START_BLACK_VAL_MIN,
                START_BLACK_VAL_MAX,
                START_BLACK_CONTRAST);
    }

    public boolean same(GateMaskThresholds other) {
        if (other == null) {
            return false;
        }
        return near(redHueLowMax, other.redHueLowMax)
                && near(redHueHighMin, other.redHueHighMin)
                && near(redSatMin, other.redSatMin)
                && near(redValMin, other.redValMin)
                && near(blueHueLow, other.blueHueLow)
                && near(blueHueHigh, other.blueHueHigh)
                && near(blueSatMin, other.blueSatMin)
                && near(blueValMin, other.blueValMin)
                && near(blackSatMax, other.blackSatMax)
                && near(blackValMin, other.blackValMin)
                && near(blackValMax, other.blackValMax)
                && near(blackContrastMin, other.blackContrastMin);
    }

    private static boolean near(double left, double right) {
        return Math.abs(left - right) <= 0.5;
    }
}
