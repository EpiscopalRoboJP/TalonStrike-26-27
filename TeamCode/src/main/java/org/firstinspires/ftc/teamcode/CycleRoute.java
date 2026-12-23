package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Footprint-checked routes shared by the autonomous OpModes and MeepMeep. */
public final class CycleRoute {
    public enum Mode { SIMPLE, FULL, DELAY, CYCLE, PARK }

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
        /** Garden lineup, ram, and retract may meet a wall. Park and hive legs may not. */
        private final boolean gardenContact;

        private Step(Pose2d from, Pose2d to, boolean turn, boolean holdPickupLine, boolean gardenContact) {
            this.from = from;
            this.to = to;
            this.turn = turn;
            this.holdPickupLine = holdPickupLine;
            this.gardenContact = gardenContact;
        }

        public TrajectoryActionBuilder append(TrajectoryActionBuilder builder) {
            if (turn) {
                return builder.turn(angleBetween(from, to));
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

    /**
     * Same wall point as Simple. Heading points the launcher at the hive, so the
     * rear intake already faces the audience garden and the first pickup does not spin.
     */
    public static Pose2d start(boolean blue) {
        return start(Mode.CYCLE, blue);
    }

    public static Pose2d start(Mode mode, boolean blue) {
        switch (mode) {
            case DELAY:
                return forAlliance(blue, AutoProfile.startOtherWall());
            case PARK:
                return blue ? AutoProfile.parkStartD1() : AutoProfile.parkStartC6();
            case CYCLE:
                return forAlliance(blue, new Pose2d(
                        AutoProfile.START.position.x + AutoProfile.CYCLE_START_X_OFFSET_IN,
                        AutoProfile.START.position.y, AutoProfile.SWEEP_HEADING));
            default:
                return forAlliance(blue, AutoProfile.START);
        }
    }

    public CycleRoute(boolean blue, Pose2d start) {
        this(Mode.CYCLE, blue, start);
    }

    public CycleRoute(Mode mode, boolean blue, Pose2d start) {
        require(Double.isFinite(AutoProfile.CYCLE_REAR_EXTENSION_IN)
                && AutoProfile.CYCLE_REAR_EXTENSION_IN >= 0, "invalid rear extension");
        footprint = new CycleFootprint(AutoProfile.CYCLE_REAR_EXTENSION_IN);
        Pose2d redStart = forAlliance(blue, start);
        require(CycleFootprint.finite(redStart)
                        && Math.abs(redStart.position.x) <= CycleFootprint.FIELD
                                - CycleFootprint.HALF_BODY - CycleFootprint.DRIVE_GAP,
                "start too close to side wall");
        Pose2d requestedFirst = AutoProfile.shootPose(redStart);
        // Simple's unshifted shot is calibrated with the robot stationary at setup.
        // Only use the inset shooting approach when there's an actual shot offset.
        boolean shootAtSetup = mode == Mode.SIMPLE && sameRoutePose(redStart, requestedFirst);
        firstShot = mode == Mode.PARK || shootAtSetup ? start : insetShot(blue, requestedFirst);
        // Keep configured second-shot offsets relative to the configured first shot.
        double h = requestedFirst.heading.toDouble();
        double f = AutoProfile.SECOND_SHOT_FORWARD_TILES * AutoProfile.TILE_IN;
        double l = AutoProfile.SECOND_SHOT_LEFT_TILES * AutoProfile.TILE_IN;
        secondShot = mode != Mode.CYCLE ? firstShot : insetShot(blue, new Pose2d(
                requestedFirst.position.x + f * Math.cos(h) - l * Math.sin(h),
                requestedFirst.position.y + f * Math.sin(h) + l * Math.cos(h),
                h + Math.toRadians(AutoProfile.SECOND_SHOT_HEADING_OFFSET_DEG)));
        laneX = blue ? -AutoProfile.PARK_SAFE_X : AutoProfile.PARK_SAFE_X;
        double gap = plannedGap(AutoProfile.WALL_CLEARANCE_IN);
        require(gap < AutoProfile.LOADING_ZONE_DEPTH_IN, "park does not overlap loading zone");
        double parkX = CycleFootprint.FIELD - CycleFootprint.HALF_BODY - gap;
        if (mode == Mode.PARK) {
            Pose2d parkOnly = AutoProfile.parkInZonePose(start);
            park = new Pose2d(blue ? parkX : -parkX, parkOnly.position.y, parkOnly.heading.toDouble());
        } else {
            park = forAlliance(blue, new Pose2d(-parkX, AutoProfile.LOADING_ZONE_CENTER_Y,
                    requestedFirst.heading.toDouble()));
        }
        pickups = mode == Mode.CYCLE || mode == Mode.FULL ? createPickups(blue)
                : Collections.emptyList();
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
                        && Double.isFinite(AutoProfile.GARDEN_PUSH_IN)
                        && Double.isFinite(AutoProfile.GARDEN_PASS_CLEARANCE_IN)
                        && AutoProfile.GARDEN_PASS_CLEARANCE_IN >= 0,
                "invalid garden tuning");
        if (Math.sin(h) < Math.cos(MAX_PICKUP_HEADING_OFFSET)) {
            return Collections.emptyList(); // The installed rear intake must face the row.
        }
        double setupY = -CycleFootprint.FIELD + footprint.turnInset();
        // Contact the audience wall. This gap is not floored at the 3 inch drive gap.
        double closestY = -CycleFootprint.FIELD + footprint.extent(h, 0, -1)
                + AutoProfile.GARDEN_PASS_CLEARANCE_IN;
        // The push stops at the smaller of the configured stroke and the contact cap.
        double pushY = Math.max(closestY, setupY - Math.max(0, AutoProfile.GARDEN_PUSH_IN));
        double leftExtent = footprint.extent(h, -1, 0);
        double rightExtent = footprint.extent(h, 1, 0);
        // Flush with a side wall. The center stays in the field; the body may meet the wall.
        double minCenterX = -CycleFootprint.FIELD + leftExtent;
        double maxCenterX = CycleFootprint.FIELD - rightExtent;
        if (minCenterX > maxCenterX || Math.abs(pushY) > CycleFootprint.FIELD) {
            return Collections.emptyList();
        }
        List<Pickup> result = new ArrayList<>();
        for (int i = 0; i < 4; i++) {
            double pollenX = AutoProfile.GARDEN_CENTER_X + (1.5 - i) * spacing;
            if (Math.abs(pollenX - AutoProfile.GARDEN_CENTER_X) >= AutoProfile.GARDEN_LENGTH_IN / 2.0) {
                continue;
            }
            double aimed = pollenX + footprint.rear * Math.cos(h);
            // Corner balls sit closer than a centered body can. Ram from the nearest
            // center that still overlaps them instead of skipping the station.
            double x = Math.max(minCenterX, Math.min(maxCenterX, aimed));
            boolean covered = pollenX >= x - leftExtent && pollenX <= x + rightExtent;
            if (pushY <= setupY - AutoProfile.MIN_MOVE_IN && covered
                    && Math.abs(x) <= CycleFootprint.FIELD) {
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
        if (sameRoutePose(from, target)) {
            return Collections.emptyList();
        }
        Plan plan = new Plan(from);
        plan.exitRow();
        plan.move(target.position.x, target.position.y);
        plan.turnTo(target.heading.toDouble());
        return plan.steps;
    }

    public List<Step> lineup(Pose2d from, Pickup pickup) {
        Plan plan = new Plan(from);
        plan.exitRow(true);
        if (Math.abs(angleBetween(plan.pose, pickup.setup)) >= AutoProfile.MIN_TURN_RAD
                && !footprint.canTurn(plan.pose)) {
            plan.move(laneX, plan.pose.position.y);
        }
        plan.turnTo(pickup.setup.heading.toDouble());
        plan.move(pickup.setup.position.x, pickup.setup.position.y, false, true);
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
            plan.move(from.position.x, targetY, true, true);
        }
        return plan.steps;
    }

    public List<Step> retract(Pose2d from) {
        Plan plan = new Plan(from);
        plan.exitRow(true);
        return plan.steps;
    }

    public List<Step> aim(Pose2d from, double heading) {
        Plan plan = new Plan(from);
        plan.turnTo(heading);
        return plan.steps;
    }

    public List<Step> park(Pose2d from) {
        List<Step> direct = directPark(from);
        try {
            List<Step> corridor = corridorPark(from);
            if (direct == null) {
                return corridor;
            }
            return nominalSeconds(direct) <= nominalSeconds(corridor) ? direct : corridor;
        } catch (Unsafe error) {
            if (direct != null) {
                return direct;
            }
            throw error;
        }
    }

    private List<Step> directPark(Pose2d from) {
        try {
            Plan plan = new Plan(from);
            plan.exitRow(true);
            plan.turnTo(park.heading.toDouble());
            plan.move(park.position.x, park.position.y);
            return plan.steps;
        } catch (Unsafe error) {
            return null;
        }
    }

    private List<Step> corridorPark(Pose2d from) {
        Plan plan = new Plan(from);
        // Pull off a corner ram while still side-flush. The park pose itself stays inset.
        plan.exitRow(true);
        plan.move(laneX, plan.pose.position.y);
        plan.turnTo(park.heading.toDouble());
        plan.move(laneX, park.position.y);
        plan.move(park.position.x, park.position.y);
        return plan.steps;
    }

    public List<Step> recoveryShake(Pose2d from) {
        for (double direction : new double[]{Math.copySign(1, -from.position.x),
                Math.copySign(1, from.position.x)}) {
            try {
                Plan plan = new Plan(from);
                double heading = from.heading.toDouble();
                plan.move(from.position.x - direction * 2 * Math.sin(heading),
                        from.position.y + direction * 2 * Math.cos(heading));
                plan.move(from.position.x, from.position.y);
                return plan.steps;
            } catch (Unsafe error) {
                // Try the opposite direction before giving up on this pose.
            }
        }
        return Collections.emptyList();
    }

    public static double nominalSeconds(List<Step> steps) {
        return sketchSeconds(steps, AutoProfile.MAX_WHEEL_VEL,
                Math.min(AutoProfile.MAX_PROFILE_ACCEL, -AutoProfile.MIN_PROFILE_ACCEL),
                AutoProfile.MAX_ANG_VEL, AutoProfile.MAX_ANG_ACCEL, 0.35);
    }

    static double sketchSeconds(List<Step> steps, double wheelSpeed, double acceleration,
            double turnSpeed, double turnAcceleration, double settle) {
        double seconds = 0;
        for (Step step : steps) {
            if (step.turn) {
                seconds += restToRest(Math.abs(angleBetween(step.from, step.to)),
                        turnSpeed, turnAcceleration);
            } else {
                seconds += restToRest(step.to.position.minus(step.from.position).norm(),
                        wheelSpeed * 0.5, acceleration);
                if (!step.isPush()) {
                    seconds += settle;
                }
            }
        }
        return seconds;
    }

    private static double restToRest(double distance, double speed, double acceleration) {
        if (!(speed > 0) || !(acceleration > 0)) {
            return Double.POSITIVE_INFINITY;
        }
        double rampDistance = speed * speed / acceleration;
        return distance <= rampDistance ? 2 * Math.sqrt(distance / acceleration)
                : 2 * speed / acceleration + (distance - rampDistance) / speed;
    }

    /** Re-check each independent movement against odometry before executing and while following. */
    public Step checkedFrom(Step planned, Pose2d now) {
        require(CycleFootprint.finite(now), "invalid live pose");
        if (planned.turn) {
            require(footprint.canTurn(now), "turn lacks clearance");
            return new Step(now, new Pose2d(now.position, planned.to.heading), true, false, false);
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
        require(footprint.canTranslate(now, x, planned.to.position.y, planned.gardenContact),
                "translation lacks clearance");
        return new Step(now, new Pose2d(x, planned.to.position.y, now.heading.toDouble()), false,
                planned.holdPickupLine, planned.gardenContact);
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
        require(footprint.canTranslate(now, active.to.position.x, active.to.position.y,
                active.gardenContact), "translation lost clearance");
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

    private static boolean sameRoutePose(Pose2d from, Pose2d to) {
        return from.position.minus(to.position).norm() < AutoProfile.MIN_MOVE_IN
                && Math.abs(angleBetween(from, to)) < AutoProfile.MIN_TURN_RAD;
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
            exitRow(false);
        }

        private void exitRow(boolean gardenContact) {
            double limit = CycleFootprint.FIELD - footprint.turnInset();
            if (Math.abs(pose.position.y) > limit + 1e-6) {
                move(pose.position.x, clamp(pose.position.y, limit), true, gardenContact);
            }
        }

        private void move(double x, double y) {
            move(x, y, false, false);
        }

        private void move(double x, double y, boolean holdLine) {
            move(x, y, holdLine, false);
        }

        private void move(double x, double y, boolean holdLine, boolean gardenContact) {
            Step step = new Step(pose, new Pose2d(x, y, pose.heading.toDouble()), false, holdLine,
                    gardenContact);
            add(step);
        }

        private void turnTo(double heading) {
            require(Double.isFinite(heading), "invalid heading");
            add(new Step(pose, new Pose2d(pose.position.x, pose.position.y, heading), true, false,
                    false));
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
