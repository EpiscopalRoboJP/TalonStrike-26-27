# Promotion protocol

This is the original qualification sheet. For the current controls, routes,
and revised fault cases, see [Autonomous modes](biobuzz-auto.md). No on-field
qualification is implied by the software changes.

`Cycle (test)` is not cleared for matches. Simple remains the autonomous you select. Nothing in the software switches that. This protocol has not been run. Do not fill the sheet from MeepMeep, from the kinematic sketch, or from a single driver-station pose.

A run counts only on the taped official field. The loading zone is the manual size, about 23 by 11 inches including the tape, and Park is any overlap with that zone. Leave means the robot is no longer touching the perimeter wall. A hive tip is 20 points. A ball that entered the cell is not, by itself, an auto score.

## Gate

At least 19 of 20 representative runs must earn both Leave and Park. The target is to be finished by 28 seconds. After stationary setup contact, no run may hit a wall, the hive, or the partner.

Representative means the runs are not all the same setup. Across the 20, mix all of these. You do not need every combination.

- Battery: a full charge, a mid charge, and a low charge that is still legal to play.
- Placement: the normal start, then starts that are an inch or two off the mark and a few degrees off the heading you think you set.
- Garden pollen: the four balls on the tape, then the same four shifted along the tape and slightly off the line.
- Partner: no partner, a partner who leaves immediately, and a partner who is slow and who is parked in the loading zone when you arrive. Both robots have to fit. If they cannot, measure a new `CYCLE_START_X_OFFSET_IN` with both robots on the wall and repeat the runs that failed for contact. Leave the offset at 0 until that measurement exists.

For each run record: battery voltage, the placement you used, pollen layout, partner behavior, whether Leave was true, whether Park was true, the match clock when the robot stopped, any hive or partner contact, and whether a hive tip completed. A run that is short of Leave or Park, or that makes contact, is a miss. Twenty runs with one miss is the minimum. Two misses fails the gate. Start the count over if you change geometry, the flywheel target, or the park-time fields after the series starts.

## Fault tests

These are required in addition to the 20. They are not extra credit, and they are not part of the 19-of-20 count. Each one must end in the clearance park with no hive or partner contact. A tip is not required.

- No pickup. Run with an empty garden, sensor installed. The pushes must stop at the wall-safe cap, retract, and skip the second volley. The note should say the intake was empty.
- Pickup abort. Interrupt a push partway in (blocked throat or park reserve). Verify that it retracts from the actual pose before any side movement or turn.
- Jam. Block the throat after the wheel is at speed. The gate may reverse once. It must not keep alternating, and the robot must park.
- Slow spin. Use a battery or a dashboard power low enough that the encoder never enters the ready band. The gate must stay shut and the robot must park.
- Late cycle. Start the route late, or set `AUTO_PLAN_DEADLINE_SECONDS` down for this test only, so the garden or the second feed does not fit. The robot must park instead of starting that action. Put the deadline back to 28 afterward. 28 is the target, not a measured cycle time.

Also pull `sensor_color` from the active configuration for one run. The OpMode must start, the feed must not reverse, and it must skip the garden. Put the sensor back after.

## Comparison with Simple

On the same field, the same battery band, and the same placement rules, run Simple enough times to compare it with the cycle series. Record completed hive tips, Leave, and Park for both. Promote the cycle only if Leave and Park on the cycle meet the 19-of-20 gate and the tip comparison is written down next to Simple. A faster feed that misses Park is not a promotion.

Until that sheet exists, the match selection stays Simple. Full remains the wall-bump comparison. Delay stays the far-wall route. The slam park stays in those three OpModes so you can still run it. The cycle's park is the clearance pose, and that is the only park a promotion would be about.

## After the red gate

Do these only after the red 20 and the fault tests. They have not been run either.

- Partner-clear start. Put both red robots in their real auto starts, touching the audience wall, outside the loading zone. If the cycle robot and the partner cannot both leave without contact, measure the field-x shift that fixes it and enter that in `CYCLE_START_X_OFFSET_IN`. Run the contact cases again. Do not type a guess.
- Blue side. Set `BLUE_SIDE` on the dashboard, verify the legal start at the opposite wall and tape the blue Garden and loading zone, then repeat a short form of the same gate: Leave, Park, no wall/hive/partner contact, plus one no-pickup and one jam. The blue path rotates the red geometry 180 degrees to match the field drawing. It is not a measured blue route until this is done.

## Still not robot data

Leave these at their starting values until the procedure for each one has been done on this robot. The procedures are in `docs/biobuzz-baseline.md`, `docs/biobuzz-feeder.md`, and `docs/biobuzz-intake.md`.

- `LAUNCHER_TARGET_TICKS_PER_SEC` stays 0 until Launcher Velocity Check shows a hitting speed.
- `THROAT_BALL_MAX_INCHES` stays 1.5 until Color Sensor Test gives an empty reading and a ball reading.
- Every `MEASURED_PARK_FROM_*` field, `MEASURED_GARDEN_SECONDS`, `MEASURED_RETURN_SECONDS`, and `MEASURED_FEED_SECONDS` stays -1 until a stopwatch run. Telemetry says `SKETCH` while they are -1.
- Pod offsets stay whatever the hub file already has. Odometry Check does not write them. Do not type a guessed offset over that file.
- `AIM_BEARING_SIGN`, `TIP_ROLL_DEGREES`, `MAX_AIM_CORRECTION_DEG`, and `MIN_CLUSTER_PERCENT` are starting vision heuristics. Flip the sign if the nudge turns the wrong way. Do not call them calibrated.
- `WALL_CLEARANCE_IN`, `LOADING_ZONE_CENTER_Y`, and `GARDEN_CENTER_X` are nominal geometry. Replace them from a tape on the real lines if the lines are not where the field drawing in this repo puts them.

MeepMeep can show the paths. It cannot pass this protocol.
