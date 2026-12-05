package org.firstinspires.ftc.teamcode.vision;

import com.acmerobotics.dashboard.config.Config;

/**
 * Live mask numbers for the bench. Starting values are untuned hue bands,
 * not a measurement of the red, blue, or black paddles. Save from the bench
 * after the mask actually sits on the paint.
 */
@Config
public final class GateMaskDashboard {
    public static double RED_HUE_LOW = GateMaskThresholds.START_RED_HUE_LOW;
    public static double RED_HUE_HIGH = GateMaskThresholds.START_RED_HUE_HIGH;
    public static double RED_SAT = GateMaskThresholds.START_RED_SAT;
    public static double RED_VAL = GateMaskThresholds.START_RED_VAL;
    public static double BLUE_HUE_LOW = GateMaskThresholds.START_BLUE_HUE_LOW;
    public static double BLUE_HUE_HIGH = GateMaskThresholds.START_BLUE_HUE_HIGH;
    public static double BLUE_SAT = GateMaskThresholds.START_BLUE_SAT;
    public static double BLUE_VAL = GateMaskThresholds.START_BLUE_VAL;
    public static double BLACK_SAT = GateMaskThresholds.START_BLACK_SAT;
    public static double BLACK_VAL_MIN = GateMaskThresholds.START_BLACK_VAL_MIN;
    public static double BLACK_VAL_MAX = GateMaskThresholds.START_BLACK_VAL_MAX;
    public static double BLACK_CONTRAST = GateMaskThresholds.START_BLACK_CONTRAST;

    private GateMaskDashboard() {
    }

    public static GateMaskThresholds current() {
        return new GateMaskThresholds(
                RED_HUE_LOW, RED_HUE_HIGH, RED_SAT, RED_VAL,
                BLUE_HUE_LOW, BLUE_HUE_HIGH, BLUE_SAT, BLUE_VAL,
                BLACK_SAT, BLACK_VAL_MIN, BLACK_VAL_MAX, BLACK_CONTRAST);
    }

    public static void copyFrom(GateMaskThresholds masks) {
        if (masks == null) {
            return;
        }
        RED_HUE_LOW = masks.redHueLowMax;
        RED_HUE_HIGH = masks.redHueHighMin;
        RED_SAT = masks.redSatMin;
        RED_VAL = masks.redValMin;
        BLUE_HUE_LOW = masks.blueHueLow;
        BLUE_HUE_HIGH = masks.blueHueHigh;
        BLUE_SAT = masks.blueSatMin;
        BLUE_VAL = masks.blueValMin;
        BLACK_SAT = masks.blackSatMax;
        BLACK_VAL_MIN = masks.blackValMin;
        BLACK_VAL_MAX = masks.blackValMax;
        BLACK_CONTRAST = masks.blackContrastMin;
    }
}
