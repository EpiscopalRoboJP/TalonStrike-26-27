# Feeder prototype and fast four-ball feed

Simple, Full, and Delay still use the alternating gate-tick volley in `BiobuzzAutoBase.shoot`. That path still reverses on odd ticks even when nothing is jammed. The cycle route uses `FastFeeder` instead. The hardware below has not been built or tested in this change. Hit rate and four-ball time have not been measured.

## Magazine

Build a single-file magazine that holds four pollen and no more. G407 limits the robot to four scoring elements at once, and match setup puts exactly four preloads in contact with the robot.

- Side guides tall enough that a ball cannot hop the queue when the robot strafe-stops.
- A floor that feeds one ball at a time to the existing Gate continuous-rotation servo.
- Keep the Gate as the indexer until a robot test shows it cannot separate balls. Do not add a second indexer motor on a drawing alone.
- The gate's forward direction is the same sign `shoot` already uses (`GATE_POWER` positive). Reverse is negative.

If balls leave the robot cleanly and still miss the cell, stop changing the feeder. Fix hood angle, flywheel compression, and the shot pose first.

## Throat sensor

Mount a REV Color Sensor V3 where one ball in the launcher throat passes its distance window, and an empty throat does not. The Robot Configuration name is `sensor_color`. That name is optional. If it is absent, auto still runs. The fast feed then uses a timed pulse, does not reverse, and does not trust the ball count.

Keep the sensor inside the robot. It must not stick outside the starting volume or touch field elements or pollen in a way that would fail inspection. Confirm the mount against the current robot rules before the first event.

The starting threshold `THROAT_BALL_MAX_INCHES` is 1.5. That is not a measured throat distance.

1. Run Color Sensor Test with the sensor named `sensor_color`.
2. Record the distance with the throat empty.
3. Hold one pollen in the sensing spot and record that distance.
4. Set `THROAT_BALL_MAX_INCHES` between those two readings.
5. `THROAT_DEBOUNCE_READS` starts at 2. Raise it only if the empty throat flickers present.

## Velocity

The launcher hardware name remains `Laucher`. Power is still the voltage curve in `BiobuzzMechanisms`. The encoder is read with `getVelocity` and is not used to close the power loop.

`LAUNCHER_TARGET_TICKS_PER_SEC` starts at 0. Zero is not a shot speed. While it is 0, "at speed" means the existing peak-hold tracker, and telemetry says `UNCALIBRATED peak-hold`.

1. Run Launcher Velocity Check.
2. Hold A and shoot pollen into the upward cell from the pose you actually use.
3. When the same ticks/s number keeps hitting, type that number into `LAUNCHER_TARGET_TICKS_PER_SEC`.
4. `LAUNCHER_TARGET_BAND` starts at 0.08. The wheel is ready only inside that fraction of the target. Widen it if a hitting wheel sits just outside the band. Do not enter a target you have not read off this robot.

The check OpMode does not save. Dashboard save still writes the hub file, so save only after the odometry fields on screen are the ones you mean to keep.

## What the fast feed does

Once the cycle calls `FastFeeder`:

1. Spin at the voltage power for up to `SPINUP_SECONDS` (the existing 1.5 second default). If the encoder is not ready, the result is `SLOW_SPIN` and the cycle parks. The gate does not move.
2. Feed at most four balls, and at most the staged preload count.
3. Open the gate only while the encoder is ready. If speed drops, the gate stops.
4. With the throat sensor, a ball counts when the reading goes present and then absent. The gate then stays shut for `FEED_RECOVERY_SECONDS` (starts at 0.20, not a measured recovery).
5. If the throat stays blocked for `FEED_JAM_WINDOW_SECONDS` (starts at 0.45), the gate reverses once for `GATE_REVERSE_SECONDS` and tries that ball one more time. A second jam ends the feed. There is no alternating reverse on clean balls.
6. If the throat never sees a ball, the result is `EMPTY` when nothing has exited, or `COMPLETE` when earlier balls did exit.
7. Without the sensor, each ball is a forward pulse of `FEED_PULSE_SECONDS` (starts at 0.25) and the result is `COMPLETE_UNSENSED`. The cycle must not collect more pollen after that, because the remaining count is unknown.
8. The four-ball budget starts when the wheel is ready. `FOUR_BALL_FEED_BUDGET_SECONDS` is 4. That is the plan's initial target, not a measured feed time. Exceeding it returns `BUDGET`.
9. If a hive-cell detector is open and reports a tip, the gate pauses up to `TIP_PAUSE_SECONDS`. If the tip is still going, the result is `TIP`.

## Tests that have not been run

Run these on the robot before trusting the feeder. Record the clock and the hits. Do not write a result into the code until you have it.

- Four preloads, sensor installed, target filled in from a hitting speed. Time from "wheel ready" to the fourth exit. The 4 second field is only a budget.
- Count how many of those four enter the upward cell. That hit rate is not in the repository.
- Block the throat on purpose. The gate may reverse once. It must then stop, not keep alternating.
- Run with no pollen. The sensor path should return empty and not reverse.
- Drop the battery or the power curve until the encoder never enters the band. The gate must stay shut.
- Remove `sensor_color` from the configuration. The OpMode must still start. The feed result must be unsensed, with no reverse.
- If the exits are clean and the cell misses, change hood, compression, or aim, and leave the gate sequence alone.

## Gate camera

The three painted paddles can be read by the ball camera. That path is off. `GATE_CAMERA_INDEX_ENABLED` stays false, and Cycle keeps the throat feed above, until Gate Paddle Bench has been run. See `docs/gate-paddle.md`. Turning the flag on does not replace the throat. If the camera then loses the paddle, the gate stops instead of using the timed pulse.
