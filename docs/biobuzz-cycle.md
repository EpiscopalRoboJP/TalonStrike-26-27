# Cycle test route

Current implementation: [Autonomous modes and match setup](biobuzz-auto.md).
The original throat-sensor and AprilTag test design below is kept as a historical reference.

OpMode name: `Cycle (test)`. It is not the match autonomous. Simple still is. Full and Delay are unchanged, including their red-wall slam. Selecting this OpMode does not promote it. Promotion is the separate protocol in `docs/biobuzz-promotion.md`, and that protocol has not been run.

## What it does

1. Start stationary and touching the setup wall. Drive straight inward at the setup heading with the launcher spinning, then let any configured shot translation and turn run separately. A follow may settle or time out; the robot checks the live pose before feeding.
2. Feed the staged preloads with `FastFeeder` only if the remaining time covers that feed, the park from the shot pose, and `TIME_BUFFER_SECONDS`. Otherwise it parks.
3. On a jam, a slow spin, an empty throat, a tip that does not clear, an unsensed feed, or a blown budget, it parks from where it is. It does not start the garden.
4. Garden pickups run only with a working throat sensor, trusted count, room for another ball, and time for a pickup plus park. The rear intake already faces the row after the shot, so the lineup drives there without a half-turn. Each attempt rams straight into one station, including the left-wall corner, then reverses along that line before moving sideways. No pickup or an uncertain count skips the second shot. See `biobuzz-intake.md`.
5. The return to the second shot pose is the same check, using the park time from that pose. The launcher spins on the way back.
6. The second aim starts at the fixed pose. See the camera section. Uncertain aim parks.
7. The second feed uses the same fast feeder and the same failure parks. The robot then takes the clearance park even after a clean feed.

Any bail from a pickup starts from the localized pose, not a nominal station endpoint. It retracts from the row first, reaches the hive-safe x = -40 lane, turns at clearance if needed, travels up that line, then slides into the loading zone at fixed heading. The blue route rotates 180 degrees to match the field drawing: it uses the far wall / blue Garden, x = +40 lane, and blue loading zone at y = -36. Neither route slams the loading-zone wall. A garden ram may meet the audience wall and the left wall; the center stays inside the field. The deliberate wall slam in Simple, Full and Delay is unchanged.

The nominal 18-inch square has a full turn radius of 12.73 inches. The planner leaves 4 additional inches to perimeter walls at the default turn/staging line (center y = -55.27 red, +55.27 blue); the live turn gate requires the radius plus 3 inches. Any measured rear intake projection increases that radius and the planned setback. A live guard checks translation clearance as well. If it cannot make a clearance-checked move from the estimated pose, the robot stops rather than driving through the wall. The margins are geometry, not measured tracking accuracy.

Possession starts at `PRELOAD_COUNT`, which defaults to 4 because match setup is four preloads. That default is the setup rule, not a sensor reading. Set it to the number actually staged. The throat sensor is the only thing allowed to change the count after that. The cap is 4.

## Time budget

At the pickup, the return, and each feed, the route continues only when:

remaining time to `AUTO_PLAN_DEADLINE_SECONDS` >= next action + park from that exit + `TIME_BUFFER_SECONDS`

The deadline starts at 28 seconds. That is the promotion target, not a measured finish. The buffer starts at 1.5 seconds. That is a planning margin, not a measured delay.

Park uses the larger of the live-route sketch and the relevant `MEASURED_PARK_FROM_*_SECONDS` value. The sketch includes the pullback, split translations and acceleration, turns, and the endpoint-settle allowance; telemetry reports which source governs. Stopwatch fields start at -1. Re-time them for this geometry and include partial-pickup exits; see `docs/biobuzz-baseline.md`.

`MEASURED_GARDEN_SECONDS` and `MEASURED_RETURN_SECONDS` are optional stopwatch floors for entering the Garden and the return. Garden attempts are also budgeted individually. If no feed has been timed, `MEASURED_FEED_SECONDS` falls back to `FOUR_BALL_FEED_BUDGET_SECONDS` (4), a planning target, not a measured four-ball time.

Park reserve is checked during movement, aiming, and feeding, so an overrun does not spend the time reserved for a park from the current pose. Park itself can run past the planning deadline; the match still ends at 30.

## Fixed poses and the camera

The red setup uses Simple's x with the default `CYCLE_START_X_OFFSET_IN` of 0, on the audience wall. The heading is `SWEEP_HEADING` (`PI/2`): the launcher faces the hive and the rear intake faces the garden. Simple still faces the audience (`-PI/2`). Change the start offset only for a measured partner-clear placement. Cycle applies the shot offsets without changing Simple, and limits both shot positions to the turn-safe inset. Recheck shot range and angle from the inset, even if the configured offsets are zero.

The second shot is that pose plus `SECOND_SHOT_FORWARD_TILES`, `SECOND_SHOT_LEFT_TILES`, and `SECOND_SHOT_HEADING_OFFSET_DEG`. All three start at 0, which means "same geometry as the first shot," not a second measurement. Replace them only after you measure a better upward-cell pose.

`Webcam 1` is optional. If it is absent, both shots stay on the fixed pose and feeds are not paused for a tip. If it opens, it reads BIOBUZZ AprilTag clusters with `getCurrentGameTagLibrary`. The cluster origin is the cell opening. The code uses that only as a relative heading nudge and as a tip/up check:

- The cluster name must start with R or B for the alliance in use.
- Clusters below `MIN_CLUSTER_PERCENT` (starts at 50) are ignored. That filter is a starting heuristic.
- Absolute roll under `TIP_ROLL_DEGREES` (starts at 45) is the upward cell.
- Absolute roll from that value up to 90 degrees is a tip in progress. Feeding pauses. If it is still tipping after `TIP_PAUSE_SECONDS`, the robot parks.
- Absolute roll of 90 or more is the downward cell and is ignored.
- A stable upward cell adds `AIM_BEARING_SIGN` times bearing, clamped to `MAX_AIM_CORRECTION_DEG` (starts at 8). The sign starts at -1 and has not been checked on this robot. Flip it if the nudge turns the wrong way.
- The drive pose is never set from a tag. These tags move with the hive and are not a field localizer.

If the camera is open and does not see a stable upward cell, the second volley is skipped and the robot parks. That is the uncertain-aim path. The first volley still uses the fixed pose.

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

The config name `Laucher` is unchanged. `Webcam 1` and `sensor_color` are optional. The OpMode must still start when either is missing. Without the sensor, the preload feed is a timed pulse with no reverse, the count is not trusted, and the garden is skipped.

`GATE_CAMERA_INDEX_ENABLED` is false, so this route does not open the gate mask and AprilTags stay on `Webcam 1`. The paddle bench is separate. See `docs/gate-paddle.md`.
