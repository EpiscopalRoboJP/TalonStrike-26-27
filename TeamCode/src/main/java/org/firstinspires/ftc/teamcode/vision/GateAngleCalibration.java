package org.firstinspires.ftc.teamcode.vision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Labeled views of the three paddles. Color order is whatever sequence the
 * labels show as the angle increases. It is not taken from a fixed paint list.
 * The 120 degree bins only check that each third of the circle was sampled,
 * because the paddles are 120 degrees apart.
 */
public final class GateAngleCalibration {
    private final List<GateAngleSample> samples = new ArrayList<GateAngleSample>();
    private GateRoi roi = GateRoi.starting();
    private GateMaskThresholds masks = GateMaskThresholds.starting();
    private int[] background;
    private int frameWidth;
    private int frameHeight;
    private double referenceDeg;
    private boolean roiLocked;

    public GateRoi roi() {
        return roi;
    }

    public void setRoi(GateRoi roi) {
        if (roi != null) {
            this.roi = roi;
            roiLocked = false;
        }
    }

    public void lockRoi() {
        roiLocked = true;
    }

    public boolean roiLocked() {
        return roiLocked;
    }

    public GateMaskThresholds masks() {
        return masks;
    }

    public void setMasks(GateMaskThresholds masks) {
        if (masks != null) {
            this.masks = masks;
        }
    }

    public int[] background() {
        return background == null ? null : new int[] {background[0], background[1], background[2]};
    }

    public void setBackground(int red, int green, int blue) {
        background = new int[] {clamp(red), clamp(green), clamp(blue)};
    }

    public boolean hasBackground() {
        return background != null;
    }

    public int frameWidth() {
        return frameWidth;
    }

    public int frameHeight() {
        return frameHeight;
    }

    public void setFrame(int width, int height) {
        frameWidth = width;
        frameHeight = height;
    }

    public double referenceDeg() {
        return referenceDeg;
    }

    public void setReferenceDeg(double referenceDeg) {
        this.referenceDeg = GatePose.wrap(referenceDeg);
    }

    public List<GateAngleSample> samples() {
        return Collections.unmodifiableList(samples);
    }

    public void add(GateAngleSample sample) {
        if (sample != null && sample.feature != null && sample.feature.dominant != null
                && !sample.feature.clipped && !sample.feature.blend) {
            samples.add(sample);
        }
    }

    public void clearSamples() {
        samples.clear();
    }

    public boolean compatible(int width, int height, GateRoi liveRoi, GateMaskThresholds liveMasks) {
        return roiLocked
                && frameWidth == width
                && frameHeight == height
                && width > 0
                && height > 0
                && roi.same(liveRoi)
                && masks.same(liveMasks);
    }

    public List<String> problems(GateEstimateLimits limits) {
        List<String> problems = new ArrayList<String>();
        if (!roiLocked) {
            problems.add("lock the gate ROI");
        }
        if (frameWidth <= 0 || frameHeight <= 0) {
            problems.add("no camera frame yet");
        }
        if (!hasBackground()) {
            problems.add("capture background before black can count");
        }
        int[] counts = new int[3];
        for (int i = 0; i < samples.size(); i++) {
            counts[sector(samples.get(i).angleDeg)]++;
        }
        for (int i = 0; i < 3; i++) {
            if (counts[i] < limits.minPerSector) {
                problems.add("sector " + i + " has " + counts[i]
                        + " labels, needs " + limits.minPerSector);
            }
        }
        for (int i = 0; i < samples.size(); i++) {
            for (int j = i + 1; j < samples.size(); j++) {
                GateAngleSample left = samples.get(i);
                GateAngleSample right = samples.get(j);
                double featureGap = GateFeature.distance(left.feature, right.feature, limits.centroidWeight);
                double angleGap = Math.abs(GatePose.signedDelta(left.angleDeg, right.angleDeg));
                if (featureGap < limits.pairAmbiguity && angleGap > limits.agreeDeg) {
                    problems.add("labels " + Math.round(left.angleDeg) + " and "
                            + Math.round(right.angleDeg) + " look the same");
                }
            }
        }
        if (problems.isEmpty() && learnedOrder().isEmpty()) {
            problems.add("paddle order is not consistent around the circle");
        }
        return problems;
    }

    public boolean canEnable(GateEstimateLimits limits) {
        return problems(limits).isEmpty();
    }

    /**
     * Paints in the order they appear as the labeled angle increases.
     * Empty when the circle does not show three different paddles once each.
     */
    public List<GatePaint> learnedOrder() {
        List<GateAngleSample> ordered = new ArrayList<GateAngleSample>(samples);
        Collections.sort(ordered, new Comparator<GateAngleSample>() {
            @Override
            public int compare(GateAngleSample left, GateAngleSample right) {
                return Double.compare(left.angleDeg, right.angleDeg);
            }
        });
        List<GatePaint> changes = new ArrayList<GatePaint>();
        GatePaint previous = null;
        for (int i = 0; i < ordered.size(); i++) {
            GatePaint paint = ordered.get(i).feature.dominant;
            if (paint == null) {
                continue;
            }
            if (previous == null || paint != previous) {
                changes.add(paint);
                previous = paint;
            }
        }
        if (changes.size() > 1 && changes.get(0) == changes.get(changes.size() - 1)) {
            changes.remove(changes.size() - 1);
        }
        if (changes.size() != 3) {
            return Collections.emptyList();
        }
        if (changes.get(0) == changes.get(1) || changes.get(0) == changes.get(2)
                || changes.get(1) == changes.get(2)) {
            return Collections.emptyList();
        }
        return changes;
    }

    public GatePaint nextPaint(GatePaint current) {
        List<GatePaint> order = learnedOrder();
        int index = order.indexOf(current);
        if (index < 0) {
            return null;
        }
        return order.get((index + 1) % order.size());
    }

    public int sector(double angleDeg) {
        double relative = GatePose.wrap(angleDeg - referenceDeg);
        if (relative < 120.0) {
            return 0;
        }
        if (relative < 240.0) {
            return 1;
        }
        return 2;
    }

    private static int clamp(int channel) {
        if (channel < 0) {
            return 0;
        }
        if (channel > 255) {
            return 255;
        }
        return channel;
    }
}
