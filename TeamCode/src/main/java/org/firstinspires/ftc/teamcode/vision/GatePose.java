package org.firstinspires.ftc.teamcode.vision;

/**
 * Angle is present only for {@link Kind#KNOWN}. Every other kind refuses an angle.
 */
public final class GatePose {
    public enum Kind {
        KNOWN,
        AMBIGUOUS,
        NO_MATCH,
        STALE,
        CLIPPED,
        OCCLUDED,
        BLEND,
        LOW_CONFIDENCE,
        UNCALIBRATED,
        INCOMPATIBLE,
        MISSING
    }

    public final Kind kind;
    public final double angleDeg;
    public final GatePaint paint;
    public final String detail;

    private GatePose(Kind kind, double angleDeg, GatePaint paint, String detail) {
        this.kind = kind;
        this.angleDeg = angleDeg;
        this.paint = paint;
        this.detail = detail;
    }

    public static GatePose known(double angleDeg, GatePaint paint) {
        return new GatePose(Kind.KNOWN, wrap(angleDeg), paint, paint == null ? "known" : paint.name());
    }

    public static GatePose of(Kind kind, String detail) {
        return new GatePose(kind, Double.NaN, null, detail);
    }

    public boolean known() {
        return kind == Kind.KNOWN && paint != null && !Double.isNaN(angleDeg);
    }

    public static double wrap(double degrees) {
        double turn = degrees % 360.0;
        if (turn < 0.0) {
            turn += 360.0;
        }
        return turn;
    }

    /** Shortest signed step from {@code fromDeg} to {@code toDeg}, in degrees. */
    public static double signedDelta(double fromDeg, double toDeg) {
        double delta = wrap(toDeg) - wrap(fromDeg);
        if (delta > 180.0) {
            delta -= 360.0;
        }
        if (delta < -180.0) {
            delta += 360.0;
        }
        return delta;
    }
}
