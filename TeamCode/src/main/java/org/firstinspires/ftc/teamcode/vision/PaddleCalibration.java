package org.firstinspires.ftc.teamcode.vision;

import java.util.ArrayList;
import java.util.List;

/**
 * Wide window, color thresholds, and the face-on outline for the paddle angle.
 * Numbers match vision/paddle_calibration.json.
 */
public final class PaddleCalibration {
    public double roiX = 0.18;
    public double roiY = 0.0;
    public double roiW = 0.64;
    public double roiH = 0.70;

    public double refTop = 278.3;
    public double refBottom = 161.0;
    public double refHeight = 151.5;
    public double keystoneDeadzone = 0.08;
    public int perspectiveSign = 1;

    public int redHLowMax = 12;
    public int redHHighMin = 168;
    public int redSMin = 90;
    public int redVMin = 70;

    public int blueHLow = 95;
    public int blueHHigh = 130;
    public int blueSMin = 90;
    public int blueVMin = 50;

    public int blackSMax = 45;
    public int blackVMin = 0;
    public int blackVMax = 45;

    public double scaleRed = 0.8335227272727272;
    public double scaleBlack = 0.8335227272727272;
    public double scaleBlue = 0.8335227272727272;

    public double presence = 0.08;
    public double minTotal = 0.08;
    public String balanceAxis = "y";
    public int balanceSign = 1;
    public double centroidDeadzone = 0.08;

    public double neutralXRed = 0.008778459441036057;
    public double neutralXBlack = 0.0;
    public double neutralXBlue = 0.0;
    public double neutralYRed = -0.11772479395178792;
    public double neutralYBlack = 0.0;
    public double neutralYBlue = 0.0;

    public final List<Sample> samples = new ArrayList<>();

    public static final class Sample {
        public double angle;
        public double geometric;
        public double red;
        public double black;
        public double blue;
        public double balanceRed;
        public double balanceBlack;
        public double balanceBlue;
    }

    public static PaddleCalibration baseline() {
        return new PaddleCalibration();
    }

    public double scale(String color) {
        if ("red".equals(color)) {
            return scaleRed;
        }
        if ("black".equals(color)) {
            return scaleBlack;
        }
        return scaleBlue;
    }

    public double neutral(String color) {
        boolean horizontal = "x".equals(balanceAxis);
        if ("red".equals(color)) {
            return horizontal ? neutralXRed : neutralYRed;
        }
        if ("black".equals(color)) {
            return horizontal ? neutralXBlack : neutralYBlack;
        }
        return horizontal ? neutralXBlue : neutralYBlue;
    }

    public int[] bounds(int width, int height) {
        int x = (int) Math.round(roiX * width);
        int y = (int) Math.round(roiY * height);
        int w = (int) Math.round(roiW * width);
        int h = (int) Math.round(roiH * height);
        if (x < 0) {
            x = 0;
        }
        if (y < 0) {
            y = 0;
        }
        if (x >= width) {
            x = width - 1;
        }
        if (y >= height) {
            y = height - 1;
        }
        if (x + w > width) {
            w = width - x;
        }
        if (y + h > height) {
            h = height - y;
        }
        if (w < 1) {
            w = 1;
        }
        if (h < 1) {
            h = 1;
        }
        return new int[] {x, y, w, h};
    }
}
