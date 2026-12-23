package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;

/** Conservative body/intake envelope about the Road Runner reference point, in inches. */
final class CycleFootprint {
    static final double HALF_BODY = AutoProfile.ROBOT_IN / 2.0;
    static final double FIELD = AutoProfile.HALF_FIELD_IN;
    static final double DRIVE_GAP = 3.0;
    static final double LIVE_DRIVE_GAP = 1.0;
    static final double TURN_GAP = 3.0;
    // Conservative bounds of the nominal field drawing, not measured hardware.
    static final double HIVE_X = 25.0;
    static final double HIVE_Y = 20.0;
    private static final double CONTACT_TOLERANCE = 0.05;

    final double rear;
    final double turnRadius;

    CycleFootprint(double rearExtension) {
        rear = HALF_BODY + rearExtension;
        turnRadius = Math.hypot(rear, HALF_BODY);
    }

    double turnInset() {
        return turnRadius + TURN_GAP + 1.0; // headroom before the live guard
    }

    /** Support along an outward unit normal (nx, ny). */
    double extent(double heading, double nx, double ny) {
        double forward = nx * Math.cos(heading) + ny * Math.sin(heading);
        double left = -nx * Math.sin(heading) + ny * Math.cos(heading);
        return (forward >= 0 ? HALF_BODY : rear) * Math.abs(forward) + HALF_BODY * Math.abs(left);
    }

    boolean canTurn(Pose2d pose) {
        double x = Math.abs(pose.position.x);
        double y = Math.abs(pose.position.y);
        return x + turnRadius + TURN_GAP <= FIELD
                && y + turnRadius + TURN_GAP <= FIELD
                && Math.hypot(Math.max(0, x - HIVE_X), Math.max(0, y - HIVE_Y))
                        >= turnRadius + TURN_GAP;
    }

    boolean canTranslate(Pose2d from, double x, double y, boolean gardenContact) {
        if (!finite(from) || !Double.isFinite(x) || !Double.isFinite(y)) {
            return false;
        }
        // The reference point stays in the field. Flush contact is still inside.
        if (Math.abs(x) > FIELD || Math.abs(y) > FIELD) {
            return false;
        }
        double fx = from.position.x;
        double fy = from.position.y;
        double heading = from.heading.toDouble();
        return wallSafe(fx, x, extent(heading, 1, 0), gardenContact)
                && wallSafe(-fx, -x, extent(heading, -1, 0), gardenContact)
                && wallSafe(fy, y, extent(heading, 0, 1), gardenContact)
                && wallSafe(-fy, -y, extent(heading, 0, -1), gardenContact)
                // Every route leg stays on one clear side of the inflated hive box.
                && (Math.max(fx, x) + extent(heading, 1, 0) <= -HIVE_X - LIVE_DRIVE_GAP
                    || Math.min(fx, x) - extent(heading, -1, 0) >= HIVE_X + LIVE_DRIVE_GAP
                    || Math.max(fy, y) + extent(heading, 0, 1) <= -HIVE_Y - LIVE_DRIVE_GAP
                    || Math.min(fy, y) - extent(heading, 0, -1) >= HIVE_Y + LIVE_DRIVE_GAP);
    }

    private static boolean wallSafe(double from, double to, double extent, boolean gardenContact) {
        double initialGap = FIELD - from - extent;
        double targetGap = FIELD - to - extent;
        if (initialGap < -CONTACT_TOLERANCE) {
            return false;
        }
        // A garden ram may meet the wall. Every other leg keeps the live gap and
        // may only close distance when it is already pulling off a flush start.
        if (gardenContact) {
            return targetGap >= -CONTACT_TOLERANCE;
        }
        return targetGap >= LIVE_DRIVE_GAP
                && (initialGap >= LIVE_DRIVE_GAP || to < from);
    }

    static boolean finite(Pose2d pose) {
        return Double.isFinite(pose.position.x) && Double.isFinite(pose.position.y)
                && Double.isFinite(pose.heading.toDouble());
    }
}
