# Cycle test route

Current implementation: [Autonomous modes and match setup](biobuzz-auto.md).
The original throat-sensor and AprilTag test design has been retired; match
paths use pollen-camera counting only. Historical notes are kept at the end.

OpMode name: `Cycle (test)`. It is not the match autonomous. Simple still is.
Full and Delay are unchanged, including their red-wall slam. Selecting this
OpMode does not promote it. Promotion is the separate protocol in
`docs/biobuzz-promotion.md`, and that protocol has not been run.

## What it does

1. Start stationary and touching the setup wall. Drive straight inward at the
   setup heading to the first shot pose. `Cycle` uses `SWEEP_HEADING` (`PI/2`),
   so the launcher faces the hive and the rear intake already faces the
   audience garden without a half-turn. Simple still faces the audience
   (`-PI/2`). Change `CYCLE_START_X_OFFSET_IN` only from a measured
   partner-clear placement.
2. Shoot the staged preloads with `FastFeeder` handled by the shared
   `FlywheelController`: full-power spin-up to the single calibrated target
   speed, closed-loop speed hold, count-based boost only, and a continuous
   full-power forward paddle after the flywheel reports ready. Visible exits
   are counted from the two-frame stable front+storage total and stop at the
   preload limit or zero visible balls. See `biobuzz-auto.md`.
3. On a slow spin, encoder fault, stalled feed, failed shake, timed/unconfirmed
   feed, camera loss fallback or insufficient park reserve, the shot parks from
   where it is and does not start the Garden. A stalled feed gets at most one
   2-inch recovery shake per autonomous run before parking; there are no
   reverse paddle pulses.
4. Garden pickups run only with fresh pollen-camera storage counts, room for
   another ball, and time for the pickup plus park. The rear intake already
   faces the row after the shot, so lineup drives there without a half-turn.
   Each attempt rams straight into one station, including the left-wall corner,
   then retracts along that line before moving sideways. A `GardenPass` stops
   when storage count rises, when front-zone pollen stays visible for 0.75 s
   (stuck intake) or when the capped push stroke ends. A lost or uncertain
   count retracts and parks. No pickup or an uncertain count skips the second
   shot. See `biobuzz-intake.md`.
5. The return to the second shot pose is the same check, using the park time
   from that pose. The launcher spins on the way back.
6. The second shot uses the same fast feeder and the same failure parking.
   `SECOND_SHOT_FORWARD_TILES`, `SECOND_SHOT_LEFT_TILES`, and
   `SECOND_SHOT_HEADING_OFFSET_DEG` all start at 0, which means "same geometry
   as the first shot," not a second measurement. Replace them only after
   measuring a better upward-cell pose. The robot then takes the clearance park
   even after a clean feed.

Any bail from a pickup starts from the localized pose, not a nominal station
endpoint. It retracts from the row first, reaches the hive-safe x = -40 lane,
turns at clearance if needed, travels up that line, then slides into the
loading zone at fixed heading. The blue route rotates 180 degrees to match the
field drawing: it uses the far wall / blue Garden, x = +40 lane, and blue
loading zone at y = -36. Neither route slams the loading-zone wall. A garden
ram may meet the audience wall and the left wall; the center stays inside the
field. The deliberate wall slam in Simple, Full and Delay is unchanged.

The nominal 18-inch square has a full turn radius of 12.73 inches. The planner
leaves 4 additional inches to perimeter walls at the default turn/staging line
(center y = -55.27 red, +55.27 blue); the live turn clearance requires the
radius plus 3 inches. Any measured rear intake projection increases that
radius and the planned setback. A live guard checks translation clearance as
well. If it cannot make a clearance-checked move from the estimated pose, the
robot stops rather than driving through the wall. The margins are geometry,
not measured tracking accuracy.

## Possession and counts

`PRELOAD_COUNT` defaults to 4 because match setup is four preloads. That
default is the setup rule, not a sensor reading. Set it to the number actually
staged. During auto, the pollen camera's two-frame stable front+storage count
is the only source of visible-ball counts; there is no throat sensor or gate
indexing. The cap is 4.

## Time budget

At the pickup, the return, and each feed, the route continues only when:

remaining time to `AUTO_PLAN_DEADLINE_SECONDS` >= next action + park from that exit + `TIME_BUFFER_SECONDS`

The deadline starts at 28 seconds. That is the promotion target, not a measured
finish. The buffer starts at 1.5 seconds. That is a planning margin, not a
measured delay.

Park uses the larger of the live-route sketch and the relevant
`MEASURED_PARK_FROM_*_SECONDS` value. The sketch includes the pullback, split
translations and acceleration, turns, and the endpoint-settle allowance;
telemetry reports which source governs. Stopwatch fields start at -1. Re-time
them for this geometry and include partial-pickup exits; see
`docs/biobuzz-baseline.md`.

`MEASURED_GARDEN_SECONDS` and `MEASURED_RETURN_SECONDS` are optional stopwatch
floors for entering the Garden and the return. Garden attempts are also
budgeted individually. `AUTO_TIMED_FEED_SECONDS` (starting 1.0, capped at 2.0)
bounds the camera-loss forward feed; `FEED_JAM_WINDOW_SECONDS` (starting 0.45)
sets the stalled-total shake trigger. Neither is a measured feed time.

Park reserve is checked during movement, aiming, and feeding, so an overrun
does not spend the time reserved for a park from the current pose. Park itself
can run past the planning deadline; the match still ends at 30.

## Camera and flywheel notes

`Webcam 1` is optional and is used for pollen counting only; there is no
AprilTag aiming, tip detection, or gate-angle/pocket vision in the match path.
If the camera is absent or frames go stale for 0.75 s before or during a feed, `FastFeeder` switches to one bounded forward timed feed after the wheel is ready and marks the count unconfirmed, so the robot parks without Garden collection.

The launcher hardware name remains `Laucher`; the paddle servo name remains
`Gate` (CRServo, continuous full-power forward for auto and manual hold-to-jog
in TeleOp). While `LAUNCHER_TARGET_TICKS_PER_SEC` is 0, the flywheel uses its
voltage-curve power and peak-hold readiness tracker; when a calibrated target
is entered, `FlywheelController` runs full-power spin-up then closed-loop speed
hold, with count boosts as power headroom only.

## MeepMeep

Set `ROUTE` in `MeepMeepTesting` to one of:

- `CYCLE` — shot, aligned Garden pickups, return, clearance park
- `CYCLE_PARK_SHOT` — park after the approach, for slow spin, jam, empty magazine, or a missed feed deadline
- `CYCLE_PARK_GARDEN` — abort at the final pickup cap, retract and park
- `CYCLE_PARK_RETURN` — park after the return, for a missed second-feed deadline
- `CYCLE_PARK_AIM` — same drawn path as the return park. The aim failure does not move the robot. The heading nudge is not drawn.
- `CYCLE_BLUE` — the full cycle on the blue half

Set `BLUE_EARLY_PARK_PREVIEW` to `true` to draw an individual `CYCLE_PARK_*` on blue. `CYCLE_FAMILY` continues to show four routes together.

`SIMPLE` still draws the slam. `CLEARANCE` draws the no-slam park after Simple's opening. The pauses in the cycle drawing are not robot times. Time the robot.

## Alliance and hardware that can be missing

`BLUE_SIDE` defaults to false. Turning it on rotates Cycle geometry 180 degrees; confirm legal setup and the taped blue zones before running this test OpMode. It does not change Simple. Neither revised route has been run on the robot.

The config names `Laucher` and `Gate` are required. `Webcam 1` is optional. The
OpMode must still start when the camera is missing; without fresh counts, the
preload feed is a bounded forward timed feed with unconfirmed count and the
robot parks without Garden collection.

The constants, capture model, and feed thresholds are starting values except
where measured on the robot. Fresh-capture, held-out pollen-detection
validation for the current surgical-tubing camera view has not been recorded;
do not treat the software defaults or older capture validation as calibrated.
