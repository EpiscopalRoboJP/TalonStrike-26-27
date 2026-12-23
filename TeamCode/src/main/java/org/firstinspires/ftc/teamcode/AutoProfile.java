package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;

/**
 * Motion limits and the autonomous routes. MecanumDrive and MeepMeepTesting both
 * read this class, so a change here is what the robot and the simulator run.
 *
 * Field frame: origin at center, +X toward blue, +Y away from the audience,
 * heading 0 faces +X and positive heading is counter-clockwise. On the robot,
 * forward is along the heading and left is 90 degrees counter-clockwise.
 *
 * Routes:
 *   BiobuzzAutoSimple  shoot, then back one tile off the audience wall and park
 *                      with the red-wall slam. Match fallback. Unchanged.
 *   BiobuzzAutoFull    shoot, sweep A1's audience wall with the back intake,
 *                      then the same slam park. Comparison route.
 *   BiobuzzAutoDelay   far wall, rainbow, one volley, slam park.
 *   BiobuzzAutoCycle   separate test route. Hive-safe corridor, then a direct
 *                      pose in the official loading zone. No wall slam.
 *   BiobuzzAutoPark    half a tile forward, then right into the loading zone.
 *                      D1 faces up-field and reaches the blue zone. C6 is that
 *                      start turned 180 degrees and reaches the red zone.
 *
 * The tile-sized LOAD_ZONE_* box is the old model kept for the slam routes.
 * The scoring volume is the manual loading zone: about 23 by 11 inches,
 * tape included, partial overlap. See clearanceParkPose.
 *
 * The file is laid out as: limits, field geometry, start pose, tunables,
 * shot timing, named poses, route builders, and small helpers.
 */
public final class AutoProfile {
    private AutoProfile() {
    }

    // ---------------------------------------------------------------------
    // Drive limits, shared with MecanumDrive and MeepMeep
    // ---------------------------------------------------------------------

    public static final double MAX_WHEEL_VEL = 50.0;
    public static final double MIN_PROFILE_ACCEL = -30.0;
    public static final double MAX_PROFILE_ACCEL = 50.0;
    public static final double MAX_ANG_VEL = Math.PI;
    public static final double MAX_ANG_ACCEL = Math.PI;
    public static final double TRACK_WIDTH_IN = 10.0;
    public static final double DEFAULT_FORWARD_IN_PER_TICK = 48.0 / 24323.0;
    public static final double DEFAULT_LATERAL_IN_PER_TICK = 0.002;

    // ---------------------------------------------------------------------
    // Field geometry
    // ---------------------------------------------------------------------

    public static final double TILE_IN = 24.0;
    public static final double ROBOT_IN = 18.0;
    public static final double HALF_FIELD_IN = 72.0;

    /** Robot center when its 18 in body is flush against a wall. */
    public static final double WALL_FLUSH_IN = HALF_FIELD_IN - ROBOT_IN / 2.0;

    /** Back-facing intake is half the robot wide. */
    public static final double INTAKE_WIDTH_IN = ROBOT_IN / 2.0;

    /**
     * Points the back-mounted intake at the audience wall. The launcher is
     * opposite the intake, so this same heading faces the hive. Cycle shoots
     * and collects here. Full still turns to it only for the audience sweep.
     */
    public static final double SWEEP_HEADING = Math.PI / 2.0;

    // ---------------------------------------------------------------------
    // Start pose: center of C1's audience wall at x = -10, facing the audience
    // ---------------------------------------------------------------------

    public static final Pose2d START = new Pose2d(
            -10.0,
            -WALL_FLUSH_IN,
            -Math.PI / 2.0);

    /**
     * The other wall: the far wall opposite the audience, same x as START, facing
     * the audience. The delay route starts here, so it is a mirror of Simple
     * across the field until it drives down to the red loading zone to park.
     */
    public static Pose2d startOtherWall() {
        return new Pose2d(START.position.x, WALL_FLUSH_IN, START.heading.toDouble());
    }

    /**
     * Center of tile D1, facing up-field. Forward is away from the audience and
     * the robot's right points at the blue wall.
     */
    public static Pose2d parkStartD1() {
        return new Pose2d(TILE_IN / 2.0, -2.5 * TILE_IN, Math.PI / 2.0);
    }

    /**
     * Center of tile C6. This is {@link #parkStartD1()} rotated 180 degrees, so
     * the robot faces the audience and its right points at the red wall.
     */
    public static Pose2d parkStartC6() {
        return new Pose2d(-TILE_IN / 2.0, 2.5 * TILE_IN, -Math.PI / 2.0);
    }

    /** How long the delay route sits in rainbow lights before the volley. */
    public static double DELAY_SECONDS = 15.0;

    /**
     * Hard stop for the delay volley. The wait plus the tick loop plus the park
     * has to fit in a 30 s auto, so this leaves the park its travel time.
     */
    public static double DELAY_SHOOT_CUTOFF_SECONDS = 26.0;

    // ---------------------------------------------------------------------
    // Tunables, exposed in FTC Dashboard and persisted by AutoTuningStore
    // Robot frame: +forward is along heading (toward the audience at start),
    // +left is 90 deg CCW (toward blue; negative is toward the red wall).
    // ---------------------------------------------------------------------

    public static double SHOOT_FORWARD_TILES = 0.0;
    public static double SHOOT_LEFT_TILES = 0.0;
    public static double SHOOT_HEADING_OFFSET_DEG = 0.0;

    /** Straight off the audience wall after the volley, before heading to park. */
    public static double OFF_WALL_TILES = 1.0;

    // Retired tile model of the red loading zone (column A, row 5). The slam
    // park still aims at this box. It is not the scoring volume.
    public static final double LOAD_ZONE_MIN_X = -HALF_FIELD_IN;
    public static final double LOAD_ZONE_MAX_X = -HALF_FIELD_IN + TILE_IN;
    public static final double LOAD_ZONE_MIN_Y = HALF_FIELD_IN - 2.0 * TILE_IN;
    public static final double LOAD_ZONE_MAX_Y = HALF_FIELD_IN - TILE_IN;

    /**
     * Manual section 9.3 nominal loading zone, tape included. Width runs along
     * the perimeter wall. Depth runs into the field. These are published sizes,
     * not robot measurements.
     */
    public static final double LOADING_ZONE_WIDTH_IN = 23.0;
    public static final double LOADING_ZONE_DEPTH_IN = 11.0;

    /**
     * Nominal center of the red zone along the wall, placed at the center of
     * tile A5 (y = 24 to 48). Confirm with a tape on the real lines and replace
     * this. It is not a measured park result.
     */
    public static double LOADING_ZONE_CENTER_Y = 36.0;

    /**
     * Inches of air between the perimeter wall and the robot at the clearance
     * park pose. Starting geometry so the body is off the wall and still overlaps
     * the 11 inch depth. Not a measured constant. Raise it if the robot touches
     * the wall. Past about 11 inches the 18 inch robot no longer reaches the zone.
     */
    public static double WALL_CLEARANCE_IN = 3.0;

    /** Manual garden length and depth. Published sizes, not a measured pickup. */
    public static final double GARDEN_LENGTH_IN = 23.0;
    public static final double GARDEN_DEPTH_IN = 2.0;

    /**
     * Nominal center, along the audience wall, of the red garden in the A1 corner.
     * 23 inches centered here runs from x = -72 to x = -49. Confirm with tape.
     */
    public static double GARDEN_CENTER_X = -60.5;

    /**
     * Gap between the rear envelope and the audience wall at the end of a garden
     * ram. 0 puts the bumper on the wall. The robot center stays in the field.
     */
    public static double GARDEN_PASS_CLEARANCE_IN = 0.0;

    /** Nominal centers about GARDEN_CENTER_X, not measured ball spacing. */
    public static double GARDEN_STATION_SPACING_IN = GARDEN_LENGTH_IN / 4.0;

    /**
     * Maximum straight pickup stroke from the staging line. Eight inches reaches
     * a flush audience ram from the staging line; the wall still ends it early.
     */
    public static double GARDEN_PUSH_IN = 8.0;

    /** Measured projection behind the nominal rear bumper; zero models only the body. */
    public static double CYCLE_REAR_EXTENSION_IN = 0.0;

    /**
     * Added to the rear-intake heading. 0 matches the cycle shot: the intake is
     * opposite the launcher, so it already faces the garden and no half-turn is
     * required. A large offset that points the rear away from the row is skipped.
     */
    public static double GARDEN_HEADING_OFFSET_DEG = 0.0;

    /**
     * Shift of the cycle start along field x from Simple's start. 0 uses Simple's
     * start. A partner-clear value has to be measured with both robots on the wall.
     */
    public static double CYCLE_START_X_OFFSET_IN = 0.0;

    /**
     * Second-shot offset from the first shot pose, in tiles and degrees.
     * All zeros means the same geometry as the first shot, not a separate measurement.
     */
    public static double SECOND_SHOT_FORWARD_TILES = 0.0;
    public static double SECOND_SHOT_LEFT_TILES = 0.0;
    public static double SECOND_SHOT_HEADING_OFFSET_DEG = 0.0;

    /** MeepMeep pause where the robot would feed. Not a measured feed time. */
    public static double CYCLE_PREVIEW_FEED_SECONDS = 4.0;

    /**
     * Slam-route y: top of the retired tile box, less half the robot.
     * The clearance park uses LOADING_ZONE_CENTER_Y instead.
     */
    public static double PARK_LANE_Y = LOAD_ZONE_MAX_Y - ROBOT_IN / 2.0;

    /**
     * Field x the robot travels up at, away from the red wall. The hive spans
     * x = -24..24, so an 18 in robot needs its center at x <= -33 to clear it.
     * -40 keeps 7 in of margin and 23 in off the red wall.
     */
    public static double PARK_SAFE_X = -40.0;

    /**
     * The route keeps every leg axis-aligned so nothing cuts a corner:
     *   shoot spot -> one tile off the audience wall (straight back in y)
     *   -> sideways to PARK_SAFE_X (still below the hive)
     *   -> straight up in y to the park lane (top of the red loading zone)
     *   -> sideways into the red wall (the only wall contact)
     *   -> straight back off the wall
     */

    /** Red wall at x = -72, so a flush robot center sits at x = -63. */
    public static double PARK_WALL_X = -WALL_FLUSH_IN;

    /** After the slam, back off this many tiles so it is not touching. */
    public static double PARK_BACKOFF_TILES = 0.2;

    // A1 sweep: audience wall of the bottom-left tile is y = -72.
    public static final double WALL_CONTACT_Y = -WALL_FLUSH_IN;
    public static final double SWEEP_CLEARANCE_IN = 9.0;
    public static final double SWEEP_STANDOFF_Y = WALL_CONTACT_Y + SWEEP_CLEARANCE_IN;
    public static final double A1_MIN_CENTER_X = -WALL_FLUSH_IN;
    public static final double A1_MAX_CENTER_X = -HALF_FIELD_IN + TILE_IN - INTAKE_WIDTH_IN / 2.0;
    public static double BUMP_HOLD_SECONDS = 0.35;

    // ---------------------------------------------------------------------
    // Shot timing: launcher and intake run together while the gate ticks
    // ---------------------------------------------------------------------

    public static double SPINUP_SECONDS = 1.5;
    /** One-second forward bursts before the pulse loop. Five bursts are five seconds of feed. */
    public static int GATE_FORWARD_BURSTS = 5;
    public static double GATE_FORWARD_BURST_SECONDS = 1.0;
    /** Gate stays shut between those bursts so the launcher can come back up to speed. */
    public static double GATE_FORWARD_RECOVER_SECONDS = 0.5;
    public static double GATE_TICK_ON_SECONDS = 0.45;
    public static double GATE_TICK_OFF_SECONDS = 0.45;
    public static int GATE_TICK_COUNT = 15;
    /** Forward gate run after the pulse loop. */
    public static double GATE_TAIL_SECONDS = 2.0;

    /** Both autos idle in party colors until this many seconds have elapsed. */
    public static double PARTY_UNTIL_SECONDS = 30.0;

    // Road Runner refuses a profile whose length is 0.
    public static final double MIN_TURN_RAD = Math.toRadians(0.5);
    public static final double MIN_MOVE_IN = 0.25;

    /**
     * Wall time one volley takes on the robot. MeepMeep uses it for the drawn
     * wait, so it must match the tick loop in BiobuzzAutoBase.shoot.
     */
    public static double shootSeconds() {
        return SPINUP_SECONDS
                + Math.max(0, GATE_FORWARD_BURSTS)
                    * (Math.max(0, GATE_FORWARD_BURST_SECONDS) + Math.max(0, GATE_FORWARD_RECOVER_SECONDS))
                + Math.max(0, GATE_TICK_COUNT) * (GATE_TICK_ON_SECONDS + GATE_TICK_OFF_SECONDS)
                + Math.max(0, GATE_TAIL_SECONDS);
    }

    // ---------------------------------------------------------------------
    // Named poses, each resolved against START
    // ---------------------------------------------------------------------

    public static Pose2d shootPose() {
        return shootPose(START);
    }

    public static Pose2d afterLeftPose() {
        return afterLeftPose(START);
    }

    public static Pose2d fullParkPose() {
        return fullParkPose(START);
    }

    public static Pose2d parkLanePose() {
        return parkLanePose(START);
    }

    public static Pose2d parkSafeApproachPose() {
        return parkSafeApproachPose(START);
    }

    public static Pose2d parkBackoffPose() {
        return parkBackoffPose(START);
    }

    /** Where the volley is fired. The offsets let the shot spot be nudged live. */
    public static Pose2d shootPose(Pose2d start) {
        Pose2d shifted = offset(start, SHOOT_FORWARD_TILES * TILE_IN, SHOOT_LEFT_TILES * TILE_IN);
        return new Pose2d(
                shifted.position.x,
                shifted.position.y,
                wrap(shifted.heading.toDouble() + Math.toRadians(SHOOT_HEADING_OFFSET_DEG)));
    }

    /**
     * One tile straight off the audience wall, heading unchanged. This is the
     * move right after the volley, before the robot heads for park.
     */
    public static Pose2d afterLeftPose(Pose2d start) {
        return offset(shootPose(start), -OFF_WALL_TILES * TILE_IN, 0.0);
    }

    /**
     * Clear-of-the-wall lane point at the park y. The robot comes up here,
     * then makes the single move to the wall that is the slam.
     */
    public static Pose2d parkLanePose(Pose2d start) {
        return new Pose2d(PARK_SAFE_X, PARK_LANE_Y, shootPose(start).heading.toDouble());
    }

    /**
     * Sliding point at PARK_SAFE_X but still at the off-wall y, below the hive.
     * Strafing here before going up keeps the whole approach axis-aligned.
     */
    public static Pose2d parkSafeApproachPose(Pose2d start) {
        return new Pose2d(
                PARK_SAFE_X,
                afterLeftPose(start).position.y,
                shootPose(start).heading.toDouble());
    }

    /** Flush against the red wall at the park lane y. This is the slam. */
    public static Pose2d fullParkPose(Pose2d start) {
        return new Pose2d(PARK_WALL_X, PARK_LANE_Y, shootPose(start).heading.toDouble());
    }

    /** Backed PARK_BACKOFF_TILES off the red wall. Simple, Full, and Delay still stop here. */
    public static Pose2d parkBackoffPose(Pose2d start) {
        Pose2d flush = fullParkPose(start);
        return new Pose2d(
                flush.position.x + PARK_BACKOFF_TILES * TILE_IN,
                flush.position.y,
                flush.heading.toDouble());
    }

    /** Inner edge of the official red zone, 11 inches in from the red wall. */
    public static double loadingZoneMaxX() {
        return -HALF_FIELD_IN + LOADING_ZONE_DEPTH_IN;
    }

    public static double loadingZoneMinY() {
        return LOADING_ZONE_CENTER_Y - LOADING_ZONE_WIDTH_IN / 2.0;
    }

    public static double loadingZoneMaxY() {
        return LOADING_ZONE_CENTER_Y + LOADING_ZONE_WIDTH_IN / 2.0;
    }

    /**
     * Direct park pose. The robot center sits {@link #WALL_CLEARANCE_IN} plus
     * half the robot in from the red wall, at {@link #LOADING_ZONE_CENTER_Y}.
     * With the 3 inch starting clearance the 18 inch body overlaps the 11 inch
     * zone by 8 inches and stays 3 inches off the wall. Heading matches the shot.
     */
    public static Pose2d clearanceParkPose(Pose2d start) {
        double centerX = -HALF_FIELD_IN + WALL_CLEARANCE_IN + ROBOT_IN / 2.0;
        return new Pose2d(centerX, LOADING_ZONE_CENTER_Y, shootPose(start).heading.toDouble());
    }

    public static Pose2d clearanceParkPose() {
        return clearanceParkPose(START);
    }

    /**
     * Half a tile straight ahead of a Park start. Heading stays put.
     * From D1 this is +12 in y. From C6 this is -12 in y, off the far wall.
     */
    public static Pose2d parkHalfTilePose(Pose2d start) {
        return offset(start, TILE_IN / 2.0, 0.0);
    }

    /**
     * The half-tile pose, then slid to the robot's right until the body overlaps
     * that wall's loading zone and keeps {@link #WALL_CLEARANCE_IN} off the wall.
     * D1 stops in the blue zone. C6 stops in the red zone. No wall slam.
     */
    public static Pose2d parkInZonePose(Pose2d start) {
        Pose2d lifted = parkHalfTilePose(start);
        double wallSign = Math.sin(lifted.heading.toDouble()) >= 0.0 ? 1.0 : -1.0;
        double centerX = wallSign * (HALF_FIELD_IN - WALL_CLEARANCE_IN - ROBOT_IN / 2.0);
        return new Pose2d(centerX, lifted.position.y, lifted.heading.toDouble());
    }

    /**
     * True when {@link #parkInZonePose} overlaps the loading zone on the robot's
     * right and the body is off that wall. Geometry check only.
     */
    public static boolean parkInZoneOverlaps(Pose2d start) {
        Pose2d park = parkInZonePose(start);
        double half = ROBOT_IN / 2.0;
        double wallSign = Math.sin(park.heading.toDouble()) >= 0.0 ? 1.0 : -1.0;
        double zoneInner = wallSign * (HALF_FIELD_IN - LOADING_ZONE_DEPTH_IN);
        double zoneOuter = wallSign * HALF_FIELD_IN;
        double zoneMinX = Math.min(zoneInner, zoneOuter);
        double zoneMaxX = Math.max(zoneInner, zoneOuter);
        double zoneCenterY = -wallSign * LOADING_ZONE_CENTER_Y;
        double zoneMinY = zoneCenterY - LOADING_ZONE_WIDTH_IN / 2.0;
        double zoneMaxY = zoneCenterY + LOADING_ZONE_WIDTH_IN / 2.0;
        double robotMinX = park.position.x - half;
        double robotMaxX = park.position.x + half;
        double robotMinY = park.position.y - half;
        double robotMaxY = park.position.y + half;
        boolean overlapsX = robotMinX < zoneMaxX && robotMaxX > zoneMinX;
        boolean overlapsY = robotMinY < zoneMaxY && robotMaxY > zoneMinY;
        boolean offWall = wallSign > 0.0
                ? robotMaxX < HALF_FIELD_IN - 0.25
                : robotMinX > -HALF_FIELD_IN + 0.25;
        return overlapsX && overlapsY && offWall;
    }

    /**
     * True when the clearance pose overlaps the official zone and the robot
     * body is off the red wall. Geometry check only.
     */
    public static boolean clearanceParkOverlapsZone(Pose2d start) {
        Pose2d park = clearanceParkPose(start);
        double half = ROBOT_IN / 2.0;
        double robotMinX = park.position.x - half;
        double robotMaxX = park.position.x + half;
        double robotMinY = park.position.y - half;
        double robotMaxY = park.position.y + half;
        boolean overlapsX = robotMinX < loadingZoneMaxX() && robotMaxX > -HALF_FIELD_IN;
        boolean overlapsY = robotMinY < loadingZoneMaxY() && robotMaxY > loadingZoneMinY();
        boolean offWall = robotMinX > -HALF_FIELD_IN + 0.25;
        return overlapsX && overlapsY && offWall;
    }

    /**
     * Hive-safe corridor from {@code from} to the clearance park: slide to
     * {@link #PARK_SAFE_X} before changing y, go up that line, then slide into
     * the zone. The vertical leg stays at x = -40, outside the hive (x = -24..24).
     */
    public static TrajectoryActionBuilder appendClearancePark(
            TrajectoryActionBuilder builder,
            Pose2d from,
            Pose2d start) {
        Pose2d park = clearanceParkPose(start);
        double heading = park.heading.toDouble();
        Pose2d safe = new Pose2d(PARK_SAFE_X, from.position.y, heading);
        Pose2d lane = new Pose2d(PARK_SAFE_X, park.position.y, heading);
        builder = append(builder, from, safe.position, heading);
        builder = append(builder, safe, lane.position, heading);
        builder = append(builder, lane, park.position, heading);
        return builder;
    }

    /** Length of {@link #appendClearancePark}, in inches. Translation only. */
    public static double clearanceParkDistanceIn(Pose2d from, Pose2d start) {
        Pose2d park = clearanceParkPose(start);
        double heading = park.heading.toDouble();
        Pose2d safe = new Pose2d(PARK_SAFE_X, from.position.y, heading);
        Pose2d lane = new Pose2d(PARK_SAFE_X, park.position.y, heading);
        return segment(from, safe) + segment(safe, lane) + segment(lane, park);
    }

    /**
     * Planning sketch for a clearance park: corridor length divided by half of
     * {@link #MAX_WHEEL_VEL}. Not a stopwatch measurement. The cycle uses a
     * MEASURED_PARK_* value from FTC Dashboard when one has been entered.
     */
    public static double clearanceParkSketchSeconds(Pose2d from, Pose2d start) {
        double speed = Math.max(1.0, MAX_WHEEL_VEL * 0.5);
        return clearanceParkDistanceIn(from, start) / speed;
    }

    /** Line-up point one clearance off the audience wall at a given station. */    public static Pose2d sweepStandoffPose(double stationX) {
        return new Pose2d(stationX, SWEEP_STANDOFF_Y, SWEEP_HEADING);
    }

    /** Back of the robot touching the audience wall at a given station. */
    public static Pose2d sweepWallPose(double stationX) {
        return new Pose2d(stationX, WALL_CONTACT_Y, SWEEP_HEADING);
    }

    // ---------------------------------------------------------------------
    // Routes, drawn by MeepMeep
    // ---------------------------------------------------------------------

    /**
     * Shoot the preload, pull one tile off the audience wall, strafe clear of
     * the hive, run up the safe lane, slam the red wall once, then back off.
     * Every leg is axis-aligned. Mirrors BiobuzzAutoSimple. The builder must
     * already be started at {@code start}.
     */
    public static Action buildSimpleAuto(TrajectoryActionBuilder builder, Pose2d start) {
        Pose2d shoot = shootPose(start);
        Pose2d offWall = afterLeftPose(start);
        Pose2d safe = parkSafeApproachPose(start);
        Pose2d lane = parkLanePose(start);
        Pose2d fullPark = fullParkPose(start);
        Pose2d backoff = parkBackoffPose(start);
        builder = append(builder, start, shoot.position, shoot.heading.toDouble());
        builder = builder.waitSeconds(shootSeconds());
        builder = append(builder, shoot, offWall.position, offWall.heading.toDouble());
        builder = append(builder, offWall, safe.position, safe.heading.toDouble());
        builder = append(builder, safe, lane.position, lane.heading.toDouble());
        builder = append(builder, lane, fullPark.position, fullPark.heading.toDouble());
        builder = append(builder, fullPark, backoff.position, backoff.heading.toDouble());
        return builder.build();
    }

    /**
     * Shoot the preload, bump along A1's audience wall, then ram the red wall
     * and back off. Mirrors BiobuzzAutoFull. The open-loop press at the wall is
     * the wait here; the robot applies the backup power itself.
     */
    public static Action buildPollenCycleAuto(TrajectoryActionBuilder builder, Pose2d start) {
        Pose2d shoot = shootPose(start);
        builder = append(builder, start, shoot.position, shoot.heading.toDouble());
        builder = builder.waitSeconds(shootSeconds());

        Pose2d cursor = shoot;
        double[] stations = sweepStationXs();
        for (int i = 0; i < stations.length; i++) {
            Pose2d standoff = sweepStandoffPose(stations[i]);
            Pose2d wall = sweepWallPose(stations[i]);
            builder = append(builder, cursor, standoff.position, standoff.heading.toDouble());
            builder = append(builder, standoff, wall.position, wall.heading.toDouble());
            builder = builder.waitSeconds(Math.max(0.0, BUMP_HOLD_SECONDS));
            builder = append(builder, wall, standoff.position, standoff.heading.toDouble());
            cursor = standoff;
        }

        Pose2d offWall = afterLeftPose(start);
        Pose2d safe = parkSafeApproachPose(start);
        Pose2d lane = parkLanePose(start);
        Pose2d fullPark = fullParkPose(start);
        Pose2d backoff = parkBackoffPose(start);
        builder = append(builder, cursor, offWall.position, offWall.heading.toDouble());
        builder = append(builder, offWall, safe.position, safe.heading.toDouble());
        builder = append(builder, safe, lane.position, lane.heading.toDouble());
        builder = append(builder, lane, fullPark.position, fullPark.heading.toDouble());
        builder = append(builder, fullPark, backoff.position, backoff.heading.toDouble());
        return builder.build();
    }

    /**
     * Delay route: hold still in rainbow light for DELAY_SECONDS, volley from the
     * start pose, then park in the red loading zone in one straight leg. Drawn by
     * MeepMeep. Mirrors BiobuzzAutoDelay.
     */
    public static Action buildDelayAuto(TrajectoryActionBuilder builder, Pose2d start) {
        Pose2d shoot = shootPose(start);
        Pose2d park = parkBackoffPose(start);
        builder = builder.waitSeconds(DELAY_SECONDS);
        builder = append(builder, start, shoot.position, shoot.heading.toDouble());
        builder = builder.waitSeconds(shootSeconds());
        builder = append(builder, shoot, park.position, park.heading.toDouble());
        return builder.build();
    }

    /**
     * Simple's opening, then the clearance park instead of the slam. MeepMeep
     * comparison only. {@link org.firstinspires.ftc.teamcode.BiobuzzAutoSimple}
     * still slams.
     */
    public static Action buildClearanceParkPreview(TrajectoryActionBuilder builder, Pose2d start) {
        Pose2d shoot = shootPose(start);
        Pose2d offWall = afterLeftPose(start);
        builder = append(builder, start, shoot.position, shoot.heading.toDouble());
        builder = builder.waitSeconds(shootSeconds());
        builder = append(builder, shoot, offWall.position, offWall.heading.toDouble());
        builder = appendClearancePark(builder, offWall, start);
        return builder.build();
    }

    // ---------------------------------------------------------------------
    // Helpers
    // ---------------------------------------------------------------------

    /**
     * Centers along A1's audience wall, from the blue side of the tile toward
     * the red wall. Step is at most {@link #INTAKE_WIDTH_IN}, so a half-width
     * intake covers the reachable line with overlap.
     */
    public static double[] sweepStationXs() {
        double span = A1_MAX_CENTER_X - A1_MIN_CENTER_X;
        if (span <= MIN_MOVE_IN) {
            return new double[] { A1_MAX_CENTER_X };
        }
        int gaps = (int) Math.ceil(span / INTAKE_WIDTH_IN - 1e-9);
        if (gaps < 1) {
            gaps = 1;
        }
        double step = span / gaps;
        double[] xs = new double[gaps + 1];
        for (int i = 0; i <= gaps; i++) {
            xs[i] = A1_MAX_CENTER_X - step * i;
        }
        return xs;
    }

    private static double segment(Pose2d a, Pose2d b) {
        return Math.hypot(a.position.x - b.position.x, a.position.y - b.position.y);
    }

    private static Pose2d offset(Pose2d pose, double forwardIn, double leftIn) {
        double heading = pose.heading.toDouble();
        double forwardX = Math.cos(heading);
        double forwardY = Math.sin(heading);
        double leftX = -Math.sin(heading);
        double leftY = Math.cos(heading);
        return new Pose2d(
                pose.position.x + forwardX * forwardIn + leftX * leftIn,
                pose.position.y + forwardY * forwardIn + leftY * leftIn,
                heading);
    }

    /**
     * Strafes to {@code target} when it is far enough to matter, then turns to
     * {@code targetHeadingRadians}. Either piece is left out when its length is ~0.
     * Pass a null target to turn only.
     */
    public static TrajectoryActionBuilder append(
            TrajectoryActionBuilder builder,
            Pose2d pose,
            Vector2d target,
            double targetHeadingRadians) {
        if (target != null) {
            double dx = target.x - pose.position.x;
            double dy = target.y - pose.position.y;
            if (Math.hypot(dx, dy) >= MIN_MOVE_IN) {
                builder = builder.strafeTo(target);
            }
        }
        double headingDelta = wrap(targetHeadingRadians - pose.heading.toDouble());
        if (Math.abs(headingDelta) >= MIN_TURN_RAD) {
            builder = builder.turn(headingDelta);
        }
        return builder;
    }

    private static double wrap(double delta) {
        while (delta > Math.PI) {
            delta -= 2.0 * Math.PI;
        }
        while (delta < -Math.PI) {
            delta += 2.0 * Math.PI;
        }
        return delta;
    }
}
