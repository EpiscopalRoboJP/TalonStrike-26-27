# Straight-in Garden pickups

Cycle aligns clear of the row and drives the running intake directly into each reachable pollen position. It backs out along the same line before moving sideways to the next position; it never sweeps pollen sideways or bumps the wall. Full is unchanged and remains the deliberate wall-bump comparison.

## What the garden is

Manual section 9.3: a garden is about 23 inches by 2 inches, defined by the outside edge of the tape, in opposite corners of the field. This code places the red garden on the audience edge of tile A1, against the red wall. The nominal center `GARDEN_CENTER_X` is -60.5, so the 23 inch length runs from x = -72 to x = -49. Confirm that with a tape. If the tape sits somewhere else, change `GARDEN_CENTER_X`. That number is a layout assumption, not a measured pickup.

`BLUE_SIDE` rotates the path to the opposite blue Garden in the field drawing. Neither set of station positions has been field-verified.

## The pickup the code drives

Red pickup heading is the rear-intake heading (`PI/2`) plus `GARDEN_HEADING_OFFSET_DEG`. The default 0 points the rear intake straight at the row. The field-normal push keeps this heading and the target x. Cycle skips pickups if this offset points the rear intake more than 15 degrees away from the row.

The red staging center is y = -55.27 with the nominal 18-inch body. Intake starts before each short push. The push uses nominal limits of 10 in/s and 15 in/s²; it never goes beyond the configured `GARDEN_PUSH_IN` maximum (6 inches) or the wall cap, whichever is reached first. With the default 3-inch minimum planned gap (`GARDEN_PASS_CLEARANCE_IN`), the nominal push ends at y = -60, only 4.73 inches from the staging line. The drive stops at that cap even with no sensor reading. The intake can remain on briefly without moving the drive.

`CYCLE_REAR_EXTENSION_IN` defaults to 0 because the actual projection from the bumper is not measured. Enter the largest real rear projection of the intake used in auto. The model expands the full-width rear envelope and its turn radius. Measure the actual reference point, front/rear/side projections, intake deflection and the reachable part of the staged balls. A larger modeled extension moves the robot center farther from the wall; it does not decrease the safety gap. If the intake cannot engage a ball from that standoff, the route has not demonstrated pickup.

The four nominal station centers are equally spaced at `GARDEN_STATION_SPACING_IN` (23/4 = 5.75 inches) around `GARDEN_CENTER_X`. This is a sketch of the staged pollen, not measured spacing or four guaranteed pickups. The default red positions at x ≈ -51.88 and -57.63 are reachable. The two nearest the side wall (x ≈ -63.38 and -69.13) are skipped because centered alignment would violate the side-wall gap. Blue uses the rotated positions. Verify the legal tape/staging locations and actual intake alignment; spacing alone cannot model an irregular row.

Collection stops at four held, including retained preloads. A sensed ball must enter and clear the throat to count. The robot stops advancing on first detection; a blocked throat or unavailable sensor makes the count uncertain and causes a live-pose retract and park. A timed-out push does not advance farther to find a ball.

`GARDEN_STUCK_SECONDS` starts at 0.40. The actual throat passage time needs measurement. Mount the sensor where the window clears after each ball.

## What to time

These runs have not been done:

1. Stage the pollen as required. Check the station coordinates, intake reach, minimum wall gaps and whether the push actually seats the ball without moving the other pollen off the row.
2. Repeat with preloads still onboard. Verify the count never exceeds four.
3. Repeat with the throat sensor absent, then block it during a pickup. Confirm no pickup is attempted when it is absent, and a live-pose retract and park after a blocked throat.
4. Time an empty push to the cap, a successful pickup, and an abort between the staging line and cap. Repeat on blue and include the parked partner cases.

Leave `MEASURED_GARDEN_SECONDS` at -1 until the revised sequence is timed. The route otherwise estimates the line-up and turn, push and retract, and sensor wait, and keeps park time in reserve.
