package org.firstinspires.ftc.teamcode.vision;

import java.util.ArrayList;
import java.util.List;

/**
 * Angle of the three-face paddle from the outline of each visible face.
 *
 * 0 degrees is maximal red. Positive rotation shows black at 120 degrees,
 * then blue at 240, then red again. The quadrilateral's taper, compared
 * with the face-on red face, is how far that face is turned. A second
 * color chooses which way. HSV matches OpenCV, and the perspective math
 * matches vision/paddle_angle.py.
 */
public final class PaddleAngle {
    private static final String[] COLORS = {"red", "black", "blue"};
    private static final double SQRT3 = Math.sqrt(3.0);
    private static final int HSV_SHIFT = 12;
    private static final int[] SDIV = new int[256];
    private static final int[] HDIV = new int[256];

    static {
        for (int i = 1; i < 256; i++) {
            SDIV[i] = roundPositive((255 << HSV_SHIFT) / (double) i);
            HDIV[i] = roundPositive((180 << HSV_SHIFT) / (6.0 * i));
        }
    }

    private PaddleAngle() {
    }

    public static final class View {
        public final double red;
        public final double black;
        public final double blue;
        public final double balanceRed;
        public final double balanceBlack;
        public final double balanceBlue;
        public final int redCount;
        public final int blackCount;
        public final int blueCount;
        public final int roiPixels;
        public final int x;
        public final int y;
        public final int width;
        public final int height;

        public View(
                double red,
                double black,
                double blue,
                double balanceRed,
                double balanceBlack,
                double balanceBlue,
                int redCount,
                int blackCount,
                int blueCount,
                int roiPixels,
                int x,
                int y,
                int width,
                int height) {
            this.red = red;
            this.black = black;
            this.blue = blue;
            this.balanceRed = balanceRed;
            this.balanceBlack = balanceBlack;
            this.balanceBlue = balanceBlue;
            this.redCount = redCount;
            this.blackCount = blackCount;
            this.blueCount = blueCount;
            this.roiPixels = roiPixels;
            this.x = x;
            this.y = y;
            this.width = width;
            this.height = height;
        }

        public static View fractions(
                double red,
                double black,
                double blue,
                double balanceRed,
                double balanceBlack,
                double balanceBlue) {
            return new View(red, black, blue, balanceRed, balanceBlack, balanceBlue, 0, 0, 0, 0, 0, 0, 0, 0);
        }
    }

    public static final class Estimate {
        public final double angleDeg;
        public final double confidence;
        public final double geometricDeg;
        public final boolean corrected;
        public final double coveredRed;
        public final double coveredBlack;
        public final double coveredBlue;

        public Estimate(
                double angleDeg,
                double confidence,
                double geometricDeg,
                boolean corrected,
                double coveredRed,
                double coveredBlack,
                double coveredBlue) {
            this.angleDeg = angleDeg;
            this.confidence = confidence;
            this.geometricDeg = geometricDeg;
            this.corrected = corrected;
            this.coveredRed = coveredRed;
            this.coveredBlack = coveredBlack;
            this.coveredBlue = coveredBlue;
        }

        public boolean valid() {
            return !Double.isNaN(angleDeg);
        }
    }

    public static int[] bgrToHsv(int blue, int green, int red) {
        int value = blue;
        int vmin = blue;
        if (green > value) {
            value = green;
        }
        if (red > value) {
            value = red;
        }
        if (green < vmin) {
            vmin = green;
        }
        if (red < vmin) {
            vmin = red;
        }
        int diff = value - vmin;
        int vr = value == red ? -1 : 0;
        int vg = value == green ? -1 : 0;
        int saturation = (diff * SDIV[value] + (1 << (HSV_SHIFT - 1))) >> HSV_SHIFT;
        int hue = (vr & (green - blue))
                + ((~vr) & ((vg & (blue - red + 2 * diff)) + ((~vg) & (red - green + 4 * diff))));
        hue = (hue * HDIV[diff] + (1 << (HSV_SHIFT - 1))) >> HSV_SHIFT;
        if (hue < 0) {
            hue += 180;
        }
        return new int[] {hue, saturation, value};
    }

    public static String classify(int hue, int saturation, int value, PaddleCalibration cal) {
        if ((hue <= cal.redHLowMax || hue >= cal.redHHighMin)
                && saturation >= cal.redSMin && value >= cal.redVMin) {
            return "red";
        }
        if (hue >= cal.blueHLow && hue <= cal.blueHHigh
                && saturation >= cal.blueSMin && value >= cal.blueVMin) {
            return "blue";
        }
        if (value >= cal.blackVMin && value <= cal.blackVMax && saturation <= cal.blackSMax) {
            return "black";
        }
        return null;
    }

    public static View measure(byte[] bgr, int width, int height, PaddleCalibration cal) {
        int[] bounds = cal.bounds(width, height);
        int x0 = bounds[0];
        int y0 = bounds[1];
        int roiW = bounds[2];
        int roiH = bounds[3];
        int[] counts = new int[3];
        double[] sumX = new double[3];
        double[] sumY = new double[3];
        for (int y = 0; y < roiH; y++) {
            for (int x = 0; x < roiW; x++) {
                int index = ((y0 + y) * width + (x0 + x)) * 3;
                int[] hsv = bgrToHsv(bgr[index] & 0xff, bgr[index + 1] & 0xff, bgr[index + 2] & 0xff);
                int color = colorIndex(classify(hsv[0], hsv[1], hsv[2], cal));
                if (color < 0) {
                    continue;
                }
                counts[color] += 1;
                sumX[color] += x;
                sumY[color] += y;
            }
        }
        int roiPixels = roiW * roiH;
        double[] fractions = new double[3];
        double[] balances = new double[3];
        boolean horizontal = "x".equals(cal.balanceAxis);
        int span = horizontal ? roiW : roiH;
        for (int color = 0; color < 3; color++) {
            fractions[color] = counts[color] / (double) roiPixels;
            double sum = horizontal ? sumX[color] : sumY[color];
            if (counts[color] == 0) {
                balances[color] = 0.0;
            } else {
                balances[color] = (sum / counts[color] + 0.5) / span * 2.0 - 1.0;
            }
        }
        return new View(
                fractions[0], fractions[1], fractions[2],
                balances[0], balances[1], balances[2],
                counts[0], counts[1], counts[2],
                roiPixels, x0, y0, roiW, roiH);
    }

    public static Estimate estimate(View view, PaddleCalibration cal) {
        return estimate(view, cal, true);
    }

    public static Estimate estimate(View view, PaddleCalibration cal, boolean correct) {
        double coveredRed = cover(view.red, cal.scaleRed);
        double coveredBlack = cover(view.black, cal.scaleBlack);
        double coveredBlue = cover(view.blue, cal.scaleBlue);
        String[] ranked = rank(coveredRed, coveredBlack, coveredBlue);
        double strongest = covered(ranked[0], coveredRed, coveredBlack, coveredBlue);
        double total = coveredRed + coveredBlack + coveredBlue;
        if (strongest < cal.presence || total < cal.minTotal) {
            return invalid(coveredRed, coveredBlack, coveredBlue);
        }
        int present = 0;
        if (coveredRed >= cal.presence) {
            present += 1;
        }
        if (coveredBlack >= cal.presence) {
            present += 1;
        }
        if (coveredBlue >= cal.presence) {
            present += 1;
        }
        double geometric;
        double confidence;
        if (present >= 2) {
            double[] signed = new double[3];
            signed[index(ranked[0])] = Math.min(covered(ranked[0], coveredRed, coveredBlack, coveredBlue), 1.5);
            signed[index(ranked[1])] = Math.min(covered(ranked[1], coveredRed, coveredBlack, coveredBlue), 1.5);
            signed[index(ranked[2])] = -(signed[index(ranked[0])] + signed[index(ranked[1])]);
            geometric = decode(signed[0], signed[1], signed[2]);
            confidence = twoColorConfidence(coveredRed, coveredBlack, coveredBlue, signed);
        } else {
            String dominant = ranked[0];
            double amount = covered(dominant, coveredRed, coveredBlack, coveredBlue);
            double magnitude = acosDeg(Math.min(1.0, amount));
            double balance = balanceOf(view, dominant) - cal.neutral(dominant);
            double signedDelta;
            if (Math.abs(balance) < cal.centroidDeadzone) {
                signedDelta = 0.0;
                confidence = Math.min(1.0, amount);
                if (magnitude > 15.0) {
                    confidence *= 0.55;
                }
            } else {
                double direction = balance > 0.0 ? 1.0 : -1.0;
                signedDelta = cal.balanceSign * direction * magnitude;
                confidence = Math.min(1.0, amount);
                if (magnitude > 32.0) {
                    confidence *= 0.45;
                }
            }
            geometric = wrap360(center(dominant) + signedDelta);
        }
        boolean corrected = false;
        double angle = geometric;
        if (correct) {
            double[] adjusted = correctedAngle(geometric, cal);
            angle = adjusted[0];
            corrected = adjusted[1] > 0.5;
        }
        if (confidence < 0.0) {
            confidence = 0.0;
        }
        if (confidence > 1.0) {
            confidence = 1.0;
        }
        return new Estimate(angle, confidence, geometric, corrected, coveredRed, coveredBlack, coveredBlue);
    }

    private static int colorIndex(String color) {
        return index(color);
    }

    private static int index(String color) {
        if ("red".equals(color)) {
            return 0;
        }
        if ("black".equals(color)) {
            return 1;
        }
        if ("blue".equals(color)) {
            return 2;
        }
        return -1;
    }

    private static double cover(double fraction, double scale) {
        if (scale <= 1e-9) {
            return 0.0;
        }
        return fraction / scale;
    }

    private static String[] rank(double red, double black, double blue) {
        String[] colors = {"red", "black", "blue"};
        double[] values = {red, black, blue};
        for (int i = 0; i < 3; i++) {
            for (int j = i + 1; j < 3; j++) {
                if (values[j] > values[i]) {
                    double swap = values[i];
                    values[i] = values[j];
                    values[j] = swap;
                    String name = colors[i];
                    colors[i] = colors[j];
                    colors[j] = name;
                }
            }
        }
        return colors;
    }

    private static double covered(String color, double red, double black, double blue) {
        if ("red".equals(color)) {
            return red;
        }
        if ("black".equals(color)) {
            return black;
        }
        return blue;
    }

    private static double balanceOf(View view, String color) {
        if ("red".equals(color)) {
            return view.balanceRed;
        }
        if ("black".equals(color)) {
            return view.balanceBlack;
        }
        return view.balanceBlue;
    }

    private static double center(String color) {
        if ("red".equals(color)) {
            return 0.0;
        }
        if ("black".equals(color)) {
            return 120.0;
        }
        return 240.0;
    }

    private static double decode(double red, double black, double blue) {
        double sinT = (black - blue) / SQRT3;
        return wrap360(Math.toDegrees(Math.atan2(sinT, red)));
    }

    private static double acosDeg(double value) {
        double clamped = Math.min(1.0, Math.max(0.0, value));
        return Math.toDegrees(Math.acos(clamped));
    }

    private static double twoColorConfidence(double red, double black, double blue, double[] signed) {
        double[] covered = {red, black, blue};
        double error = 0.0;
        for (int i = 0; i < 3; i++) {
            double predicted = signed[i] > 0.0 ? signed[i] : 0.0;
            error += Math.abs(predicted - covered[i]);
        }
        double confidence = 1.0 - error / 1.5;
        if (confidence < 0.0) {
            return 0.0;
        }
        if (confidence > 1.0) {
            return 1.0;
        }
        return confidence;
    }

    static double[] correctedAngle(double geometric, PaddleCalibration cal) {
        if (Double.isNaN(geometric) || cal.samples.size() < 3) {
            return new double[] {geometric, 0.0};
        }
        int count = 0;
        double[] geos = new double[cal.samples.size()];
        double[] errors = new double[cal.samples.size()];
        for (int i = 0; i < cal.samples.size(); i++) {
            PaddleCalibration.Sample sample = cal.samples.get(i);
            if (Double.isNaN(sample.geometric)) {
                continue;
            }
            geos[count] = sample.geometric;
            errors[count] = wrapSigned(sample.angle - sample.geometric);
            count += 1;
        }
        if (count < 3) {
            return new double[] {geometric, 0.0};
        }
        sortPairs(geos, errors, count);
        for (int i = 0; i < count * 3 - 1; i++) {
            int slot = i;
            double start = extended(geos, count, slot);
            double end = extended(geos, count, slot + 1);
            if (start <= geometric && geometric <= end) {
                double span = end - start;
                if (span > 180.0) {
                    continue;
                }
                double err0 = extended(errors, count, slot);
                double error;
                if (span < 1e-6) {
                    error = err0;
                } else {
                    double err1 = extended(errors, count, slot + 1);
                    error = err0 + ((geometric - start) / span) * wrapSigned(err1 - err0);
                }
                return new double[] {wrap360(geometric + error), 1.0};
            }
        }
        return new double[] {geometric, 0.0};
    }

    private static double extended(double[] values, int count, int slot) {
        int cycle = slot / count;
        int index = slot % count;
        double shift = (cycle - 1) * 360.0;
        return values[index] + shift;
    }

    private static void sortPairs(double[] geos, double[] errors, int count) {
        for (int i = 0; i < count; i++) {
            for (int j = i + 1; j < count; j++) {
                if (geos[j] < geos[i]) {
                    double swap = geos[i];
                    geos[i] = geos[j];
                    geos[j] = swap;
                    swap = errors[i];
                    errors[i] = errors[j];
                    errors[j] = swap;
                }
            }
        }
    }

    public static final class Face {
        public final String color;
        public final double top;
        public final double bottom;
        public final double height;
        public final double area;
        public final boolean above;
        public final boolean clipped;

        public Face(String color, double top, double bottom, double height, double area) {
            this(color, top, bottom, height, area, false, false);
        }

        public Face(
                String color,
                double top,
                double bottom,
                double height,
                double area,
                boolean above,
                boolean clipped) {
            this.color = color;
            this.top = top;
            this.bottom = bottom;
            this.height = height;
            this.area = area;
            this.above = above;
            this.clipped = clipped;
        }
    }

    /**
     * Signed degrees from parallel, then the unsigned magnitude.
     * Same formula as vision/paddle_angle.py perspective_delta.
     */
    public static double[] perspectiveDelta(
            double top,
            double bottom,
            double height,
            double refTop,
            double refBottom,
            double refHeight,
            double deadzone,
            int sign) {
        if (Math.min(Math.min(top, bottom), Math.min(height, Math.min(refTop, Math.min(refBottom, refHeight)))) <= 1.0) {
            return new double[] {0.0, 0.0};
        }
        double refRatio = refTop / refBottom;
        double keystone = (top / bottom) / refRatio;
        double refWidth = 0.5 * (refTop + refBottom);
        double obsWidth = 0.5 * (top + bottom);
        double widthScale = refWidth > 1.0 ? obsWidth / refWidth : 1.0;
        double squeeze = (height / refHeight) / Math.max(widthScale, 0.25);
        if (squeeze < 0.0) {
            squeeze = 0.0;
        }
        if (squeeze > 1.0) {
            squeeze = 1.0;
        }
        double magnitude = Math.toDegrees(Math.acos(squeeze));
        double tilt = keystone - 1.0;
        double direction = Math.abs(tilt) < deadzone ? 0.0 : (tilt > 0.0 ? 1.0 : -1.0);
        return new double[] {sign * direction * magnitude, magnitude};
    }

    public static Estimate estimateFaces(List<Face> faces, PaddleCalibration cal, boolean correct) {
        if (faces == null || faces.isEmpty()) {
            return invalid(0.0, 0.0, 0.0);
        }
        double[] magnitudes = new double[faces.size()];
        double[] keystone = new double[faces.size()];
        for (int i = 0; i < faces.size(); i++) {
            Face face = faces.get(i);
            double top = face.top;
            double bottom = face.bottom;
            if (face.above) {
                double swap = top;
                top = bottom;
                bottom = swap;
            }
            double[] delta = perspectiveDelta(
                    top, bottom, face.height,
                    cal.refTop, cal.refBottom, cal.refHeight,
                    cal.keystoneDeadzone, cal.perspectiveSign);
            keystone[i] = delta[0];
            magnitudes[i] = delta[1];
        }
        List<Integer> voters = new ArrayList<Integer>();
        for (int i = 0; i < faces.size(); i++) {
            if (!faces.get(i).clipped) {
                voters.add(i);
            }
        }
        if (voters.isEmpty()) {
            for (int i = 0; i < faces.size(); i++) {
                voters.add(i);
            }
        }
        double sx = 0.0;
        double sy = 0.0;
        double maxMag = 0.0;
        double minMag = 180.0;
        double[] angles = new double[voters.size()];
        for (int v = 0; v < voters.size(); v++) {
            int index = voters.get(v);
            Face face = faces.get(index);
            String other = soleOther(faces, face.color);
            double delta = keystone[index];
            if (other != null) {
                delta = steer(face.color, other) * magnitudes[index];
            }
            double weight = face.area * (0.35 + 0.65 * Math.max(0.0, 1.0 - magnitudes[index] / 80.0));
            if (magnitudes[index] > 18.0 && Math.abs(delta) < 1.0) {
                weight *= 0.35;
            }
            double angle = wrap360(center(face.color) + delta);
            angles[v] = angle;
            sx += weight * Math.cos(Math.toRadians(angle));
            sy += weight * Math.sin(Math.toRadians(angle));
            if (magnitudes[index] > maxMag) {
                maxMag = magnitudes[index];
            }
            if (magnitudes[index] < minMag) {
                minMag = magnitudes[index];
            }
        }
        if (Math.abs(sx) < 1e-9 && Math.abs(sy) < 1e-9) {
            return invalid(0.0, 0.0, 0.0);
        }
        double geometric = wrap360(Math.toDegrees(Math.atan2(sy, sx)));
        double spread = 0.0;
        if (voters.size() > 1) {
            for (int v = 0; v < voters.size(); v++) {
                spread = Math.max(spread, Math.abs(wrapSigned(angles[v] - geometric)));
            }
        }
        double confidence = 1.0 - Math.min(spread, 90.0) / 120.0;
        if (maxMag > 50.0 && minMag > 35.0) {
            confidence *= 0.7;
        }
        if (confidence < 0.0) {
            confidence = 0.0;
        }
        if (confidence > 1.0) {
            confidence = 1.0;
        }
        boolean corrected = false;
        double angle = geometric;
        if (correct) {
            double[] adjusted = correctedAngle(geometric, cal);
            angle = adjusted[0];
            corrected = adjusted[1] > 0.5;
        }
        return new Estimate(angle, confidence, geometric, corrected, 0.0, 0.0, 0.0);
    }

    private static String soleOther(List<Face> faces, String color) {
        String other = null;
        for (int i = 0; i < faces.size(); i++) {
            String candidate = faces.get(i).color;
            if (candidate.equals(color)) {
                continue;
            }
            if (other == null) {
                other = candidate;
            } else if (!other.equals(candidate)) {
                return null;
            }
        }
        return other;
    }

    private static double steer(String color, String other) {
        int index = colorIndex(color);
        if (index < 0) {
            return 0.0;
        }
        if (other.equals(COLORS[(index + 1) % 3])) {
            return 1.0;
        }
        if (other.equals(COLORS[(index + 2) % 3])) {
            return -1.0;
        }
        return 0.0;
    }

    private static Estimate invalid(double red, double black, double blue) {
        return new Estimate(Double.NaN, 0.0, Double.NaN, false, red, black, blue);
    }

    static double wrap360(double deg) {
        double wrapped = deg % 360.0;
        if (wrapped < 0.0) {
            wrapped += 360.0;
        }
        return wrapped;
    }

    static double wrapSigned(double deg) {
        double wrapped = wrap360(deg);
        if (wrapped >= 180.0) {
            wrapped -= 360.0;
        }
        return wrapped;
    }

    private static int roundPositive(double value) {
        return (int) Math.floor(value + 0.5);
    }
}
