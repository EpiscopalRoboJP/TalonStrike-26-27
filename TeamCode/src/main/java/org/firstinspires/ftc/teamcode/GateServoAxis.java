package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.List;

/**
 * Pure mapping between commanded gate angle and positional servo position.
 *
 * 0 degrees is the red face parallel to the camera. Positive rotation follows
 * red -> black -> blue. The servo is open loop, so this class only knows what
 * position was commanded; the camera is what verifies the real angle.
 *
 * Defaults assume the servo programmer maps position 0.0..1.0 to one full
 * 360 degree turn with 0 degrees at position 0.5. Change degreesPerUnit or the
 * zero position in gate_servo_axis.json if the servo is programmed differently.
 */
public final class GateServoAxis {
    public static final double DEFAULT_ZERO_POSITION = 0.5;
    public static final double DEFAULT_DEGREES_PER_UNIT = 360.0;
    public static final int DEFAULT_DIRECTION = 1;
    public static final double DEFAULT_MIN_POSITION = 0.0;
    public static final double DEFAULT_MAX_POSITION = 1.0;

    public static final class Config {
        public double zeroPosition;
        public double degreesPerUnit;
        public int direction;
        public double minPosition;
        public double maxPosition;

        public Config() {
            this(
                    DEFAULT_ZERO_POSITION,
                    DEFAULT_DEGREES_PER_UNIT,
                    DEFAULT_DIRECTION,
                    DEFAULT_MIN_POSITION,
                    DEFAULT_MAX_POSITION);
        }

        public Config(
                double zeroPosition,
                double degreesPerUnit,
                int direction,
                double minPosition,
                double maxPosition) {
            this.zeroPosition = zeroPosition;
            this.degreesPerUnit = degreesPerUnit;
            this.direction = direction;
            this.minPosition = minPosition;
            this.maxPosition = maxPosition;
        }

        public Config copy() {
            return new Config(zeroPosition, degreesPerUnit, direction, minPosition, maxPosition);
        }
    }

    public static final class SweepPose {
        public final int index;
        public final double angleDeg;
        public final String leg;
        public final boolean reverse;

        public SweepPose(int index, double angleDeg, String leg, boolean reverse) {
            this.index = index;
            this.angleDeg = angleDeg;
            this.leg = leg;
            this.reverse = reverse;
        }
    }

    private final Config config;

    public GateServoAxis() {
        this(new Config());
    }

    public GateServoAxis(Config config) {
        this.config = sanitize(config);
    }

    public static Config sanitize(Config raw) {
        Config safe = raw == null ? new Config() : raw.copy();
        if (Double.isNaN(safe.degreesPerUnit)
                || Double.isInfinite(safe.degreesPerUnit)
                || safe.degreesPerUnit <= 0.0) {
            safe.degreesPerUnit = DEFAULT_DEGREES_PER_UNIT;
        }
        safe.degreesPerUnit = Math.max(1.0, safe.degreesPerUnit);
        safe.direction = safe.direction >= 0 ? 1 : -1;
        safe.zeroPosition = clamp(safe.zeroPosition, 0.0, 1.0);
        safe.minPosition = clamp(safe.minPosition, 0.0, 1.0);
        safe.maxPosition = clamp(safe.maxPosition, 0.0, 1.0);
        if (safe.minPosition > safe.maxPosition) {
            double swap = safe.minPosition;
            safe.minPosition = safe.maxPosition;
            safe.maxPosition = swap;
        }
        if (safe.maxPosition - safe.minPosition < 1e-6) {
            safe.minPosition = DEFAULT_MIN_POSITION;
            safe.maxPosition = DEFAULT_MAX_POSITION;
        }
        return safe;
    }

    public Config config() {
        return config.copy();
    }

    public double minAngleDeg() {
        double a = angleForPosition(config.minPosition);
        double b = angleForPosition(config.maxPosition);
        return Math.min(a, b);
    }

    public double maxAngleDeg() {
        double a = angleForPosition(config.minPosition);
        double b = angleForPosition(config.maxPosition);
        return Math.max(a, b);
    }

    public double angleForPosition(double position) {
        double p = clamp(position, config.minPosition, config.maxPosition);
        return (p - config.zeroPosition) * config.degreesPerUnit * config.direction;
    }

    public double positionForAngle(double angleDeg) {
        double angle = clampAngle(angleDeg);
        double raw = config.zeroPosition + config.direction * angle / config.degreesPerUnit;
        return clamp(raw, config.minPosition, config.maxPosition);
    }

    public double clampAngle(double angleDeg) {
        return clamp(angleDeg, minAngleDeg(), maxAngleDeg());
    }

    /**
     * Sweep poses at most stepDeg apart from minAngle to maxAngle. With
     * bothDirections the return leg skips the top endpoint because the servo
     * is already there; the bottom endpoint is measured again on the way back.
     */
    public List<SweepPose> sweep(double stepDeg, boolean bothDirections) {
        double step = Math.abs(stepDeg);
        if (Double.isNaN(step) || Double.isInfinite(step) || step <= 0.0) {
            step = 10.0;
        }
        step = Math.max(0.1, step);
        double min = minAngleDeg();
        double max = maxAngleDeg();
        List<Double> forward = new ArrayList<Double>();
        int count = (int) Math.floor((max - min) / step + 1e-9);
        for (int i = 0; i <= count; i++) {
            double angle = min + i * step;
            if (angle > max + 1e-6) {
                break;
            }
            forward.add(angle);
        }
        if (forward.isEmpty() || max - forward.get(forward.size() - 1) > 1e-6) {
            forward.add(max);
        }
        List<SweepPose> plan = new ArrayList<SweepPose>();
        int index = 0;
        for (int i = 0; i < forward.size(); i++) {
            plan.add(new SweepPose(index++, forward.get(i), "fwd", false));
        }
        if (bothDirections && forward.size() > 1) {
            for (int i = forward.size() - 2; i >= 0; i--) {
                plan.add(new SweepPose(index++, forward.get(i), "rev", true));
            }
        }
        return plan;
    }

    public static double clamp(double value, double low, double high) {
        if (value < low) {
            return low;
        }
        if (value > high) {
            return high;
        }
        return value;
    }

    public static double wrap360(double deg) {
        double wrapped = deg % 360.0;
        if (wrapped < 0.0) {
            wrapped += 360.0;
        }
        return wrapped;
    }

    public static double wrapSigned(double deg) {
        double wrapped = wrap360(deg);
        if (wrapped > 180.0) {
            wrapped -= 360.0;
        }
        return wrapped;
    }
}
