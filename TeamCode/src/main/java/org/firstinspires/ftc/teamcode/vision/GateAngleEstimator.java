package org.firstinspires.ftc.teamcode.vision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Picks a labeled angle from measured area and centroid. Two labels that look
 * alike stay unknown unless a fresh previous pose makes one of them the short
 * continuation. There is no raw-area formula.
 */
public final class GateAngleEstimator {
    private GateAngleEstimator() {
    }

    public static GatePose estimate(GateFeature live, long receivedNanos, long nowNanos,
            GateAngleCalibration calibration, GatePose previous, int frameWidth, int frameHeight,
            GateRoi liveRoi, GateMaskThresholds liveMasks, GateEstimateLimits limits) {
        if (live == null || receivedNanos <= 0L) {
            return GatePose.of(GatePose.Kind.MISSING, "no frame");
        }
        if (receivedNanos > nowNanos || nowNanos - receivedNanos > limits.staleNanos) {
            return GatePose.of(GatePose.Kind.STALE, "stale frame");
        }
        if (live.clipped) {
            return GatePose.of(GatePose.Kind.CLIPPED, "paddle clipped by the ROI");
        }
        if (live.blend) {
            return GatePose.of(GatePose.Kind.BLEND, "colors blended");
        }
        if (live.dominant == null || live.coverage < limits.minCoverage) {
            return GatePose.of(GatePose.Kind.OCCLUDED, "paddle not covered");
        }
        if (live.confidence < limits.minConfidence) {
            return GatePose.of(GatePose.Kind.LOW_CONFIDENCE, "low confidence");
        }
        if (calibration == null || !calibration.canEnable(limits)) {
            return GatePose.of(GatePose.Kind.UNCALIBRATED, "not calibrated");
        }
        if (!calibration.compatible(frameWidth, frameHeight, liveRoi, liveMasks)) {
            return GatePose.of(GatePose.Kind.INCOMPATIBLE, "camera or ROI changed");
        }
        return match(live, calibration.samples(), previous, limits);
    }

    public static GatePose match(GateFeature live, List<GateAngleSample> samples, GatePose previous,
            GateEstimateLimits limits) {
        List<Neighbor> neighbors = new ArrayList<Neighbor>();
        for (int i = 0; i < samples.size(); i++) {
            GateAngleSample sample = samples.get(i);
            if (sample.feature == null || sample.feature.dominant == null) {
                continue;
            }
            double distance = GateFeature.distance(live, sample.feature, limits.centroidWeight);
            if (distance <= limits.maxMatch) {
                neighbors.add(new Neighbor(sample, distance));
            }
        }
        if (neighbors.isEmpty()) {
            return GatePose.of(GatePose.Kind.NO_MATCH, "no labeled view is close");
        }
        Collections.sort(neighbors, new Comparator<Neighbor>() {
            @Override
            public int compare(Neighbor left, Neighbor right) {
                return Double.compare(left.distance, right.distance);
            }
        });
        Neighbor best = neighbors.get(0);
        Neighbor second = neighbors.size() > 1 ? neighbors.get(1) : null;
        if (second != null) {
            double angleGap = Math.abs(GatePose.signedDelta(best.sample.angleDeg, second.sample.angleDeg));
            boolean agree = angleGap <= limits.agreeDeg;
            boolean close = second.distance - best.distance <= limits.margin;
            if (close && !agree) {
                Neighbor picked = continueFrom(previous, best, second, limits);
                if (picked == null) {
                    return GatePose.of(GatePose.Kind.AMBIGUOUS, "two angles fit");
                }
                return knownSample(picked.sample);
            }
            if (agree) {
                return interpolate(best, second);
            }
        }
        return knownSample(best.sample);
    }

    private static Neighbor continueFrom(GatePose previous, Neighbor best, Neighbor second,
            GateEstimateLimits limits) {
        if (previous == null || !previous.known()) {
            return null;
        }
        double bestStep = Math.abs(GatePose.signedDelta(previous.angleDeg, best.sample.angleDeg));
        double secondStep = Math.abs(GatePose.signedDelta(previous.angleDeg, second.sample.angleDeg));
        if (bestStep + 15.0 < secondStep && bestStep <= limits.historyStepDeg) {
            return best;
        }
        if (secondStep + 15.0 < bestStep && secondStep <= limits.historyStepDeg) {
            return second;
        }
        return null;
    }

    private static GatePose interpolate(Neighbor best, Neighbor second) {
        double bestWeight = 1.0 / Math.max(0.001, best.distance);
        double secondWeight = 1.0 / Math.max(0.001, second.distance);
        double bestRad = Math.toRadians(best.sample.angleDeg);
        double secondRad = Math.toRadians(second.sample.angleDeg);
        double x = bestWeight * Math.cos(bestRad) + secondWeight * Math.cos(secondRad);
        double y = bestWeight * Math.sin(bestRad) + secondWeight * Math.sin(secondRad);
        if (best.sample.feature.dominant != second.sample.feature.dominant) {
            return GatePose.of(GatePose.Kind.BLEND, "nearby labels disagree on color");
        }
        double angle = GatePose.wrap(Math.toDegrees(Math.atan2(y, x)));
        return GatePose.known(angle, best.sample.feature.dominant);
    }

    private static GatePose knownSample(GateAngleSample sample) {
        return GatePose.known(sample.angleDeg, sample.feature.dominant);
    }

    private static final class Neighbor {
        final GateAngleSample sample;
        final double distance;

        Neighbor(GateAngleSample sample, double distance) {
            this.sample = sample;
            this.distance = distance;
        }
    }
}
