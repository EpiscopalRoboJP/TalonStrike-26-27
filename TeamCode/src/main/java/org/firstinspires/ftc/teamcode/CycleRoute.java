package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Separate, footprint-checked translations and turns shared by Cycle (test) and MeepMeep. */
public final class CycleRoute {
    static final double PUSH_VEL = 10.0;
    static final double PUSH_ACCEL = 15.0;
    public static final double INTAKE_LEAD_SECONDS = 0.10;

    public static final class Unsafe extends IllegalArgumentException {
        private Unsafe(String message) {
            super(message);
        }
    }

    public static final class Step {
        public final Pose2d from;
        public final Pose2d to;
        public final boolean turn;
        private final boolean holdPickupLine;

        private Step(Pose2d from, Pose2d to, boolean turn, boolean holdPickupLine) {
            this.from = from;
            this.to = to;
            this.turn = turn;
            this.holdPickupLine = holdPickupLine;
        }

        public TrajectoryActionBuilder append(TrajectoryActionBuilder builder) {
            if (turn) {
                return builder.turn(angleBetween(from, to));
            }
            if (isPush()) {
                return builder.strafeToConstantHeading(to.position, new TranslationalVelConstraint(PUSH_VEL),
                        new ProfileAccelConstraint(-PUSH_ACCEL, PUSH_ACCEL)).endTrajectory();
            }
            return builder.strafeToConstantHeading(to.position).endTrajectory();
        }

        boolean isPush() {
            return holdPickupLine && Math.abs(to.position.y) > Math.abs(from.position.y);
        }
    }

    public static final class Pickup {
        private final Pose2d setup;
        private final double pushY;
        private final double maxStroke;

        private Pickup(Pose2d setup, double pushY, double maxStroke) {
            this.setup = setup;
            this.pushY = pushY;
            this.maxStroke = maxStroke;
        }
    }

    private static final double PICKUP_ALIGNMENT_IN = 1.0;
    private static final double HEADING_TOLERANCE = Math.toRadians(3.0);
    private static final double MAX_PICKUP_HEADING_OFFSET = Math.toRadians(15.0);
    private final CycleFootprint footprint;
    private final Pose2d firstShot;
    private final Pose2d secondShot;
    private final Pose2d park;
    private final double laneX;
    private final List<Pickup> pickups;

    public static Pose2d start(boolean blue) {
        return forAlliance(blue, new Pose2d(
                AutoProfile.START.position.x + AutoProfile.CYCLE_START_X_OFFSET_IN,
                AutoProfile.START.position.y, AutoProfile.START.heading.toDouble()));
    }

    public CycleRoute(boolean blue, Pose2d start) {
        require(Double.isFinite(AutoProfile.CYCLE_REAR_EXTENSION_IN)
                && AutoProfile.CYCLE_REAR_EXTENSION_IN >= 0, "invalid rear extension");
        footprint = new CycleFootprint(AutoProfile.CYCLE_REAR_EXTENSION_IN);
        Pose2d redStart = forAlliance(blue, start);
        require(CycleFootprint.finite(redStart)
                        && Math.abs(redStart.position.x) <= CycleFootprint.FIELD
                                - CycleFootprint.HALF_BODY - CycleFootprint.DRIVE_GAP,
                "start too close to side wall");
        Pose2d requestedFirst = AutoProfile.shootPose(redStart);
        firstShot = insetShot(blue, requestedFirst);
        // Keep configured second-shot offsets relative to the configured first shot.
        double h = requestedFirst.heading.toDouble();
        double f = AutoProfile.SECOND_SHOT_FORWARD_TILES * AutoProfile.TILE_IN;
        double l = AutoProfile.SECOND_SHOT_LEFT_TILES * AutoProfile.TILE_IN;
        secondShot = insetShot(blue, new Pose2d(
                requestedFirst.position.x + f * Math.cos(h) - l * Math.sin(h),
                requestedFirst.position.y + f * Math.sin(h) + l * Math.cos(h),
                h + Math.toRadians(AutoProfile.SECOND_SHOT_HEADING_OFFSET_DEG)));
        laneX = blue ? -AutoProfile.PARK_SAFE_X : AutoProfile.PARK_SAFE_X;
        double gap = plannedGap(AutoProfile.WALL_CLEARANCE_IN);
        require(gap < AutoProfile.LOADING_ZONE_DEPTH_IN, "park does not overlap loading zone");
        park = forAlliance(blue, new Pose2d(
                -CycleFootprint.FIELD + CycleFootprint.HALF_BODY + gap,
                AutoProfile.LOADING_ZONE_CENTER_Y, AutoProfile.START.heading.toDouble()));
        pickups = createPickups(blue);
    }

    private Pose2d insetShot(boolean blue, Pose2d red) {
        require(CycleFootprint.finite(red), "invalid shot pose");
        double limit = CycleFootprint.FIELD - footprint.turnInset();
        require(limit > 0, "footprint too large for turn");
        Pose2d inset = new Pose2d(clamp(red.position.x, limit), clamp(red.position.y, limit),
                red.heading.toDouble());
        require(footprint.canTurn(inset), "shot does not clear hive");
        return forAlliance(blue, inset);
    }

    private List<Pickup> createPickups(boolean blue) {
        double h = AutoProfile.SWEEP_HEADING + Math.toRadians(AutoProfile.GARDEN_HEADING_OFFSET_DEG);
        double spacing = AutoProfile.GARDEN_STATION_SPACING_IN;
        require(Double.isFinite(h) && Double.isFinite(spacing) && spacing > 0
                        && Double.isFinite(AutoProfile.GARDEN_CENTER_X)
                        && Double.isFinite(AutoProfile.GARDEN_PUSH_IN),
                "invalid garden tuning");
        if (Math.sin(h) < Math.cos(MAX_PICKUP_HEADING_OFFSET)) {
            return Collections.emptyList(); // The installed rear intake must face the row.
        }
        double setupY = -CycleFootprint.FIELD + footprint.turnInset();
        double closestY = -CycleFootprint.FIELD + footprint.extent(h, 0, -1)
                + plannedGap(AutoProfile.GARDEN_PASS_CLEARANCE_IN);
        // The push stops at the smaller of the configured stroke and the wall-safe cap.
        double pushY = Math.max(closestY, setupY - Math.max(0, AutoProfile.GARDEN_PUSH_IN));
        List<Pickup> result = new ArrayList<>();
        for (int i = 0; i < 4; i++) {
            double pollenX = AutoProfile.GARDEN_CENTER_X + (1.5 - i) * spacing;
            if (Math.abs(pollenX - AutoProfile.GARDEN_CENTER_X) >= AutoProfile.GARDEN_LENGTH_IN / 2.0) {
                continue;
            }
            double x = pollenX + footprint.rear * Math.cos(h);
            // An unreachable ball is skipped, never nudged sideways to bring it within reach.
            if (pushY <= setupY - AutoProfile.MIN_MOVE_IN
                    && x - footprint.extent(h, -1, 0) >= -CycleFootprint.FIELD + CycleFootprint.DRIVE_GAP
                    && x + footprint.extent(h, 1, 0) <= CycleFootprint.FIELD - CycleFootprint.DRIVE_GAP) {
                Pose2d setup = forAlliance(blue, new Pose2d(x, setupY, h));
                result.add(new Pickup(setup, blue ? -pushY : pushY, AutoProfile.GARDEN_PUSH_IN));
            }
        }
        return Collections.unmodifiableList(result);
    }

    public List<Pickup> pickups() {
        return pickups;
    }

    public Pose2d firstShot() {
        return firstShot;
    }

    public Pose2d secondShot() {
        return secondShot;
    }

    public List<Step> shot(Pose2d from, Pose2d target) {
        Plan plan = new Plan(from);
        plan.exitRow();
        plan.move(target.position.x, target.position.y);
        plan.turnTo(target.heading.toDouble());
        return plan.steps;
    }

    public List<Step> lineup(Pose2d from, Pickup pickup) {
        Plan plan = new Plan(from);
        plan.exitRow();
        if (Math.abs(angleBetween(plan.pose, pickup.setup)) >= AutoProfile.MIN_TURN_RAD
                && !footprint.canTurn(plan.pose)) {
            plan.move(laneX, plan.pose.position.y);
        }
        plan.turnTo(pickup.setup.heading.toDouble());
        plan.move(pickup.setup.position.x, pickup.setup.position.y);
        return plan.steps;
    }

    public List<Step> push(Pose2d from, Pickup pickup) {
        require(Math.abs(from.position.x - pickup.setup.position.x) <= PICKUP_ALIGNMENT_IN
                        && Math.abs(from.position.y - pickup.setup.position.y) <= PICKUP_ALIGNMENT_IN
                        && Math.abs(angleBetween(from, pickup.setup)) <= HEADING_TOLERANCE,
                "pickup alignment missed");
        Plan plan = new Plan(from);
        double depth = Math.min(Math.abs(pickup.pushY), Math.abs(from.position.y) + pickup.maxStroke);
        double targetY = Math.copySign(depth, pickup.pushY);
        if (depth > Math.abs(from.position.y)) {
            plan.move(from.position.x, targetY, true);
        }
        return plan.steps;
    }

    public List<Step> retract(Pose2d from) {
        Plan plan = new Plan(from);
        plan.exitRow();
        return plan.steps;
    }

    public List<Step> aim(Pose2d from, double heading) {
        Plan plan = new Plan(from);
        plan.turnTo(heading);
        return plan.steps;
    }

    public List<Step> park(Pose2d from) {
        Plan plan = new Plan(from);
        plan.exitRow();
        plan.move(laneX, plan.pose.position.y);
        plan.turnTo(park.heading.toDouble());
        plan.move(laneX, park.position.y);
        plan.move(park.position.x, park.position.y);
        return plan.steps;
    }

    /** Re-check each independent movement against odometry before executing and while following. */
    public Step checkedFrom(Step planned, Pose2d now) {
        require(CycleFootprint.finite(now), "invalid live pose");
        if (planned.turn) {
            require(footprint.canTurn(now), "turn lacks clearance");
            return new Step(now, new Pose2d(now.position, planned.to.heading), true, false);
        }
        require(Math.abs(angleBetween(now, planned.from)) <= HEADING_TOLERANCE,
                "translation heading missed");
        double x = planned.to.position.x;
        if (planned.holdPickupLine) {
            require(Math.abs(now.position.x - planned.from.position.x) <= PICKUP_ALIGNMENT_IN,
                    "pickup line drift");
            x = now.position.x;
        } else {
            requireLateralClearance(planned, now);
        }
        require(footprint.canTranslate(now, x, planned.to.position.y), "translation lacks clearance");
        return new Step(now, new Pose2d(x, planned.to.position.y, now.heading.toDouble()), false,
                planned.holdPickupLine);
    }

    public void checkFollowing(Step active, Pose2d now) {
        if (active.turn) {
            require(footprint.canTurn(now), "turn lost clearance");
            return;
        }
        require(CycleFootprint.finite(now), "invalid live pose");
        require(Math.abs(angleBetween(active.from, now)) <= HEADING_TOLERANCE,
                "translation heading drift");
        if (active.holdPickupLine) {
            require(Math.abs(now.position.x - active.from.position.x) <= PICKUP_ALIGNMENT_IN,
                    "pickup line drift");
        } else {
            requireLateralClearance(active, now);
        }
        require(footprint.canTranslate(now, active.to.position.x, active.to.position.y),
                "translation lost clearance");
    }

    private void requireLateralClearance(Step step, Pose2d now) {
        if (Math.abs(step.to.position.x - step.from.position.x) >= AutoProfile.MIN_MOVE_IN) {
            require(Math.abs(now.position.y) <= CycleFootprint.FIELD - footprint.turnRadius
                            - CycleFootprint.TURN_GAP,
                    "not clear of pickup/start wall for lateral travel");
        }
    }

    public static boolean atPose(Pose2d actual, Pose2d target) {
        return actual.position.minus(target.position).norm() <= PICKUP_ALIGNMENT_IN
                && Math.abs(angleBetween(actual, target)) <= HEADING_TOLERANCE;
    }

    public static Pose2d end(Pose2d start, List<Step> steps) {
        return steps.isEmpty() ? start : steps.get(steps.size() - 1).to;
    }

    public static boolean noMotion(Step step) {
        return step.turn ? Math.abs(angleBetween(step.from, step.to)) < AutoProfile.MIN_TURN_RAD
                : step.to.position.minus(step.from.position).norm() < AutoProfile.MIN_MOVE_IN;
    }

    private final class Plan {
        private final List<Step> steps = new ArrayList<>();
        private Pose2d pose;

        private Plan(Pose2d from) {
            pose = from;
        }

        private void exitRow() {
            double limit = CycleFootprint.FIELD - footprint.turnInset();
            if (Math.abs(pose.position.y) > limit + 1e-6) {
                move(pose.position.x, clamp(pose.position.y, limit), true);
            }
        }

        private void move(double x, double y) {
            move(x, y, false);
        }

        private void move(double x, double y, boolean holdLine) {
            Step step = new Step(pose, new Pose2d(x, y, pose.heading.toDouble()), false, holdLine);
            add(step);
        }

        private void turnTo(double heading) {
            require(Double.isFinite(heading), "invalid heading");
            add(new Step(pose, new Pose2d(pose.position.x, pose.position.y, heading), true, false));
        }

        private void add(Step step) {
            if (!noMotion(step)) {
                steps.add(checkedFrom(step, pose));
                pose = step.to;
            }
        }
    }

    static double angleBetween(Pose2d from, Pose2d target) {
        return target.heading.minus(from.heading);
    }

    private static double plannedGap(double requested) {
        require(Double.isFinite(requested), "invalid wall gap");
        return Math.max(CycleFootprint.DRIVE_GAP, requested);
    }

    private static Pose2d forAlliance(boolean blue, Pose2d red) {
        // The field's blue Garden and loading zone are opposite the red ones in both axes.
        return blue ? new Pose2d(-red.position.x, -red.position.y, red.heading.toDouble() + Math.PI) : red;
    }

    private static double clamp(double value, double limit) {
        return Math.max(-limit, Math.min(value, limit));
    }

    private static void require(boolean valid, String reason) {
        if (!valid) {
            throw new Unsafe(reason);
        }
    }
}
