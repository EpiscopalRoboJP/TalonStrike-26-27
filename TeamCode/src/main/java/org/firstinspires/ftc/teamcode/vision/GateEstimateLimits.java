package org.firstinspires.ftc.teamcode.vision;

/**
 * Neighbor gates for labeled views. They are not a measured angle error.
 * Area is never turned into an angle with a line or a sine.
 */
public final class GateEstimateLimits {
    public static final double DEFAULT_MAX_MATCH = 0.18;
    public static final double DEFAULT_MARGIN = 0.06;
    public static final double DEFAULT_PAIR_AMBIGUITY = 0.08;
    public static final double DEFAULT_AGREE_DEG = 35.0;
    public static final double DEFAULT_HISTORY_STEP_DEG = 50.0;
    public static final double DEFAULT_CENTROID_WEIGHT = 0.50;
    public static final double DEFAULT_MIN_COVERAGE = 0.03;
    public static final double DEFAULT_MIN_CONFIDENCE = 0.04;
    public static final long DEFAULT_STALE_NANOS = 200L * 1000L * 1000L;
    public static final int DEFAULT_MIN_PER_SECTOR = 2;

    public final double maxMatch;
    public final double margin;
    public final double pairAmbiguity;
    public final double agreeDeg;
    public final double historyStepDeg;
    public final double centroidWeight;
    public final double minCoverage;
    public final double minConfidence;
    public final long staleNanos;
    public final int minPerSector;

    public GateEstimateLimits(double maxMatch, double margin, double pairAmbiguity, double agreeDeg,
            double historyStepDeg, double centroidWeight, double minCoverage, double minConfidence,
            long staleNanos, int minPerSector) {
        this.maxMatch = maxMatch;
        this.margin = margin;
        this.pairAmbiguity = pairAmbiguity;
        this.agreeDeg = agreeDeg;
        this.historyStepDeg = historyStepDeg;
        this.centroidWeight = centroidWeight;
        this.minCoverage = minCoverage;
        this.minConfidence = minConfidence;
        this.staleNanos = staleNanos;
        this.minPerSector = minPerSector < 1 ? 1 : minPerSector;
    }

    public static GateEstimateLimits defaults() {
        return new GateEstimateLimits(
                DEFAULT_MAX_MATCH,
                DEFAULT_MARGIN,
                DEFAULT_PAIR_AMBIGUITY,
                DEFAULT_AGREE_DEG,
                DEFAULT_HISTORY_STEP_DEG,
                DEFAULT_CENTROID_WEIGHT,
                DEFAULT_MIN_COVERAGE,
                DEFAULT_MIN_CONFIDENCE,
                DEFAULT_STALE_NANOS,
                DEFAULT_MIN_PER_SECTOR);
    }
}
