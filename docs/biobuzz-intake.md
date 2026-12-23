# Straight-in Garden pickups

For current detection, recovery, and pathing, see [Autonomous modes](biobuzz-auto.md).
Garden pickup counting below uses the pollen camera's two-frame stable storage
count; the original throat-sensor details have been retired.

Cycle shoots with the launcher facing the hive. The rear intake is mounted opposite the launcher, so it already faces the audience garden and the robot does not spin after the shot. It drives to each station, then rams the running intake straight into the pollen, including the corner against the left wall. It backs out along the same line before moving sideways to the next station. It does not sweep pollen sideways. Full is unchanged and remains the deliberate loading-zone wall slam.

## What the garden is

Manual section 9.3: a garden is about 23 inches by 2 inches, defined by the outside edge of the tape, in opposite corners of the field. This code places the red garden on the audience edge of tile A1, against the red wall. The nominal center `GARDEN_CENTER_X` is -60.5, so the 23 inch length runs from x = -72 to x = -49. Confirm that with a tape. If the tape sits somewhere else, change `GARDEN_CENTER_X`. That number is a layout assumption, not a measured pickup.

`BLUE_SIDE` rotates the path to the opposite blue Garden in the field drawing. Neither set of station positions has been field-verified.

## The pickup the code drives

Cycle uses Simple's x on the audience wall, plus `CYCLE_START_X_OFFSET_IN`. Its heading is `SWEEP_HEADING` (`PI/2`), not Simple's audience-facing heading (`-PI/2`). Heading `PI/2` points the launcher away from the audience, toward the hive. The rear intake points the other way, at the garden. Red pickup heading is that same heading plus `GARDEN_HEADING_OFFSET_DEG`. The default 0 keeps the shot heading and the pickup heading equal, so the lineup after the first shot is a drive, not a half-turn. The field-normal push keeps this heading and the target x. Cycle skips pickups if this offset points the rear intake more than 15 degrees away from the row. Blue adds half a turn and mirrors both axes.

The red staging center is y = -55.27 with the nominal 18-inch body. The intake runs at full power through lineup and the push. The push uses the same limits as the rest of the route (50 in/s, 50 in/s² accel, 30 in/s² brake). There is no 10 in/s push cap. With `GARDEN_PASS_CLEARANCE_IN` at 0, the ram ends with the rear bumper on the audience wall and the center at y = -63, nine inches inside the wall. That stroke is 7.73 inches, inside the `GARDEN_PUSH_IN` maximum of 8 inches. Raising the clearance shortens the ram back into a standoff. The drive stops at that cap even with no sensor reading. While pushing, a rise in the two-frame stable storage count stops the advance; front-zone pollen that stays visible for 0.75 s stops the advance as a stuck-intake case (confirmed only if the storage count changed; otherwise it retracts and parks). The intake can remain on briefly at the cap without moving farther.

`CYCLE_REAR_EXTENSION_IN` defaults to 0 because the actual projection past the bumper is not measured. Enter the largest real rear projection of the intake used in auto. The model expands the full-width rear envelope and its turn radius, and it places the center so that projection meets the wall. A larger extension moves the center farther in; it does not drive the center past the wall. Measure the actual reference point, front/rear/side projections, and intake deflection before trusting the corner pose.

The four nominal station centers are equally spaced at `GARDEN_STATION_SPACING_IN` (23/4 = 5.75 inches) around `GARDEN_CENTER_X`. This is a sketch of the staged pollen, not measured spacing. The default red positions at x ≈ -51.88 and -57.63 are centered, and the ram still drives those to y = -63. The two nearest the left wall (x ≈ -63.38 and -69.13) are no longer skipped. Both are rammed from the leftmost center that stays in the field, x = -63, flush with the left wall. The 18-inch body then runs from x = -72 to x = -54, so it overlaps both of those balls. Centering on x ≈ -69 would put the body through the side wall, so the planner will not do that. At the corner the center is (-63, -63): the body meets both walls and the reference point stays 9 inches inside each one. Blue uses the rotated positions, flush on the opposite side wall.

Garden lineup, push, and retract may close the side gap and the audience gap to contact, with a 0.05 inch tolerance. A translation whose center would pass x = ±72 or y = ±72 is refused, and so is one that puts the body through a wall by more than that tolerance. Hive clearance is unchanged. The loading-zone park is unchanged: the body still stops 3 inches off that wall. Leaving the corner to park is allowed; ending the park on the wall is not.

Collection stops at four held, including retained preloads. A pickup counts only when the fresh two-frame stable storage count rises. The robot stops advancing when storage rises or when front-zone pollen remains visible for 0.75 s; a blocked or unavailable camera/count makes the count uncertain and causes a live-pose retract and park. After retracting, the code confirms the storage count and uses the single bounded 2-inch shake if pollen is stuck at the intake while front-zone pollen remains. A timed-out push does not advance farther to find a ball.

Front-zone stuck polling uses `FastFeeder.CAMERA_LOSS_NANOS` (0.75 s). The legacy `GARDEN_STUCK_SECONDS` field is not used by the current Garden path. Camera freshness must be verified against the actual pickup timing on the robot.

## What to time

These runs have not been done:

1. Stage the pollen in the corner, against the left wall. Check that the ram meets those balls, that the center stays inside the field, and that a rising stable storage count stops the push before the retract.
2. Repeat with preloads still onboard. Verify the count never exceeds four.
3. Repeat with the pollen camera absent, then cover it mid-pickup. Confirm no pickup is attempted when counts are unavailable, and a live-pose retract and park after loss or an uncertain count.
4. Time an empty push to the wall, a successful pickup, and an abort between the staging line and the wall. Repeat on blue and include the parked partner cases.

Leave `MEASURED_GARDEN_SECONDS` at -1 until the revised sequence is timed. The route otherwise estimates the line-up, push and retract, and sensor wait, and keeps park time in reserve.
