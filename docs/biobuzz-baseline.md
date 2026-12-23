# BIOBUZZ baseline

Simple remains the match autonomous. This note is the procedure for checking that 8-point finish, the official loading zone, odometry, and a no-contact park. None of these robot runs have been done as part of writing this software. Do not copy a number from a sketch into a field and describe it as tuned.

## What Simple still does

Select the OpMode named Simple. It shoots the preload with the continuous full-power paddle feed (see [Autonomous modes](biobuzz-auto.md)), backs off the audience wall, follows the hive-safe corridor at x = -40, drives flush into the red wall, then backs off. That slam is still the match route. Full and Delay use the same slam ending. The new clearance pose is not on those routes.

Film Simple on the real taped field before changing match selection:

1. Tape the loading zone to the manual size, about 23 inches along the wall by 11 inches into the field, tape included.
2. Place the robot as Simple requires: red side, touching the audience wall, facing the audience, not in the loading zone, with 4 preloaded pollen.
3. Run Simple. Record preload hits, whether a hive tip completed, the match clock when the last ball left, the pose error on the driver station at the end, and whether Leave and Park were both true at the end of auto.
4. Note any hive contact, wall contact, or partner contact.
5. Leave those numbers in the team log. The code does not contain them.

Leave is no longer touching the perimeter wall. Park is any overlap with the loading zone, and the tape counts as part of the zone. A full tile of robot inside the old 24 inch box is not the requirement.

## Official zone and the clearance pose

The old constants `LOAD_ZONE_MIN_X` through `LOAD_ZONE_MAX_Y` describe tile A5. The slam park still uses that box. The scoring volume does not.

Manual section 9.3: the loading zone is about 23 inches wide along the perimeter and 11 inches deep into the field, tape included. In this field frame the red wall is x = -72 and tile A5 runs y = 24 to 48. The code places the zone against the red wall, 11 inches deep, and centers the 23 inch width on y = 36. That center is a layout assumption so the zone sits in A5. Confirm it with a tape. If the tape is not centered on A5, set `LOADING_ZONE_CENTER_Y` in FTC Dashboard under AutoProfile to the measured center, then save tuning only after you have checked the other dashboard values.

`WALL_CLEARANCE_IN` starts at 3. The clearance park center is:

- x = -72 + WALL_CLEARANCE_IN + 9
- y = LOADING_ZONE_CENTER_Y
- heading = the shot heading

At the starting 3 inches, x = -60. An 18 inch robot then spans x = -69 to -51 and y = 27 to 45. The nominal zone spans x = -72 to -61 and y = 24.5 to 47.5, so the body overlaps the zone by 8 inches and stays 3 inches off the wall. Driver station telemetry says whether that overlap still exists. If you raise the clearance past about 11 inches, the robot no longer reaches the zone.

The path to that pose keeps the hive-safe corridor. The robot slides to x = -40 before it changes y, drives up that line, then slides into the zone. The hive spans about x = -24 to 24, so x = -40 stays clear of it. MeepMeep route `CLEARANCE` draws Simple's opening and then this park. Simple itself still slams. Set `ROUTE` in `MeepMeepTesting` to `CLEARANCE` to see the comparison. The wait MeepMeep draws for the volley is the old tick budget, not a measured shot time.

## Endpoint settling

`FollowTrajectoryAction` can hold the end of a follow after the profile finishes. It stops when the translation and heading are inside `settleTranslationIn` and `settleHeadingDeg`, or when `settleTimeoutSeconds` elapses, whichever comes first. The timeout is clamped to 2 seconds, so the hold cannot run for the rest of the match. The result is `SETTLED` or `TIMED_OUT`, shown on the driver station as Settle.

Those three windows live on `MecanumDrive.Params`. The starting values are 1 inch, 3 degrees, and 0.5 seconds. They are controller windows, not measured accuracy.

Simple, Full, and Delay do not request the hold. Their follows still stop when the profile ends. Cycle requests the hold on ordinary translations but not the pickup push; it stops that profile at the pickup cap and checks the live pose before other motions.

A timeout is a result to log. It does not mean the constant was tuned. If timeouts are common, fix the path gains or widen the window after you see the real error. Do not invent a smaller window and call it measured.

## Odometry

`ThreeDeadWheelLocalizer` pod offsets (`par0YTicks`, `par1YTicks`, `perpXTicks`) are placeholders for a 12 inch lateral span and a back pod 6 inches behind center. `inPerTick` and `lateralInPerTick` on `MecanumDrive` have their own comments from earlier push tests. A hub file named `auto_tuning.json` replaces all of those after a Robot Controller restart. The code defaults are not evidence of what the hub is running. Telemetry "Tuning" says `SAVED FILE` or `CODE DEFAULTS`.

Run the TeleOp named Odometry Check. It does not save.

1. Restart the Robot Controller and read the Tuning line before changing anything.
2. If it says `SAVED FILE`, do not edit the pod offsets on the dashboard. Saving from the dashboard writes the values currently on screen, and a guessed offset would replace the hub file.
3. Place the robot on a mark, facing +X (toward blue).
4. Press A for a 48 inch straight drive. Reposition to the mark. Dpad right for a 48 inch strafe toward +Y. Reposition. B for a 180 degree turn.
5. The pose is zeroed at the start of each motion. The error line is actual minus the commanded end.

How to use the error:

- Straight distance is wrong: run ForwardPushTest and update `inPerTick` from that result.
- Strafe distance is wrong: run LateralRampLogger and update `lateralInPerTick` from that result.
- The 180 ends with a translation and the lengths were fine: run AngularRampLogger and save that result. That is the only supported way to replace the pod offsets.

This check has not been run on the robot.

## Park time from each exit

The cycle can leave for the clearance park from the shot pose, the Garden, the return pose, and the aim pose. Time each with a stopwatch on the robot, including interruptions at different points along the Garden pickup. Start when the park decision happens and stop when the robot is still and overlapping the taped zone, without touching a wall, the hive, or a partner.

Enter the seconds in FTC Dashboard on `BiobuzzMechanisms`:

- `MEASURED_PARK_FROM_SHOT_SECONDS`
- `MEASURED_PARK_FROM_GARDEN_SECONDS`
- `MEASURED_PARK_FROM_RETURN_SECONDS`
- `MEASURED_PARK_FROM_AIM_SECONDS`

Leave a field at -1 until that exit has a stopwatch value for the revised route. Cycle always sketches park from the current or planned exit pose, including pullback, stop-to-stop acceleration, turns and settling. The larger of sketch and stopwatch is budgeted; telemetry reports which governs. The sketch does not measure wheel slip, real tracking error, or traffic.

`AUTO_PLAN_DEADLINE_SECONDS` starts at 28. That is the promotion target, not a measured finish. `TIME_BUFFER_SECONDS` starts at 1.5. That is a planning margin, not a measured delay.

Save tuning from the dashboard only after the Tuning line shows the hub file you mean to update, and only after the odometry fields on that screen are still the logger results rather than the placeholders.
