# Autonomous modes

`Simple` shoots preloads from setup by default, then parks. A nonzero shot
offset can add an approach. `Full` also collects from the Garden.
`Delay` starts on the opposite wall, waits, shoots and parks. `Cycle (test)`
can return to shoot Garden pickups if time permits; it remains a test mode.
`Park` uses A in Init for blue D1 or B for red C6; no camera is required.
The other modes use the Dashboard `BLUE_SIDE` setting.

## Match setup

- Configure `Gate` as a `CRServo` for the continuous full-power paddle and
  `Laucher` as the flywheel motor. `Webcam 1` is optional and is used for pollen
  counting only. No gate-angle reference images or `gate_phase.bin` are needed.
- The pollen camera uses the bundled `pollen_vision.json` rectangles and yellow
  detector. If `pollen_centers.bin` (PCM1) is installed with a 1280x720 camera
  config, the learned center model replaces the yellow detector for match
  counting; a center-model failure falls back to the yellow detector, while a
  missing camera or stale frames use the timed-feed fallback described below. Calibrate and validate the detector on fresh captures from
  the current camera view (including the surgical-tubing setup) before trusting
  its counts; the validation on hand-labeled 1280x720 frames in this repository
  is not evidence for a changed camera view.
- The intake runs throughout active auto. At a shot, the shared
  `FlywheelController` demands the single calibrated target speed
  (`LAUNCHER_TARGET_TICKS_PER_SEC`): it applies full power during spin-up, then
  holds the target in closed loop using the launcher encoder. Time spent in the
  ready band (`LAUNCHER_TARGET_BAND`) must settle for `LAUNCHER_SETTLE_MS`
  before the wheel reports ready. Visible pollen count never changes the target
  speed; it only adds a power boost: 0 or 1 ball uses the voltage-curve base,
  while stable totals of 2, 3, and 4 add `LAUNCHER_COUNT_BOOST_2/3/4`
  (starting values 0.04/0.08/0.13). A fresh count updates the tier; if readings
  go missing, the last tier is held for `LAUNCHER_COUNT_HOLD_SECONDS` (1.0 s)
  from the last fresh reading, then falls back to the base tier. While
  `LAUNCHER_TARGET_TICKS_PER_SEC` is 0 (uncalibrated), the flywheel uses the
  voltage-curve power with the peak-hold tracker and never spins at uncommanded
  full power. All of these target, band, PID, boost and holdover values are
  starting values until measured on the robot.
- `FastFeeder` counts visible pollen from the pollen camera only. The count is
  the two-frame stable total of front (launch chamber) plus storage, capped at
  4; both the front and storage readings must repeat on consecutive fresh
  frames. Once the wheel is ready and the stable total is above zero, the
  paddle latches to continuous full-power forward. Each drop in the stable
  total is that many exits, and the feed stops when cumulative exits reach the
  current limit (e.g. preload count) or the visible total reaches zero. Later
  count increases never restore spent exits. There are no reverse pulses.
- If the visible total stays unchanged while still above zero for
  `FEED_JAM_WINDOW_SECONDS` (starting 0.45 s), the robot stops the shot and
  attempts one bounded recovery shake (`recoveryShake`, 2 inches out and back)
  if the route and time allow it. It then verifies fresh frames again: a
  decrease resumes the continuous feed, while an unchanged count or a second
  jam parks without another shake. If the wheel does not become ready within
  `FastFeeder.SPINUP_TIMEOUT_NANOS` (2.5 s) or the encoder is invalid, the
  shot parks with the paddle off.
- If the pollen camera is stale or missing for `FastFeeder.CAMERA_LOSS_NANOS`
  (0.75 s), the feed falls back to one bounded forward timed feed
  (`AutoProfile.AUTO_TIMED_FEED_SECONDS`, starting 1.0 s, capped at 2.0 s)
  only after the wheel is ready. Because the exit count is unconfirmed, that
  shot parks afterward and the robot skips Garden collection.
- Garden pickups rely on the pollen camera bay counts rather than a throat
  sensor. `GardenPass` stops the push once the stable storage count increases,
  when front-zone pollen is seen for 0.75 s (marking a stuck intake unless the
  storage count changed), or when the capped push stroke ends; a lost or
  uncertain count retracts on the pickup line and parks. After retracting, the
  code confirms the new storage count; if pollen is stuck at the intake while
  front pollen remains, it uses the same single bounded shake before deciding
  whether the pickup succeeded. A Garden shake and a feed shake share the
  one-shake-per-autonomous-run budget. See `biobuzz-cycle.md` and
  `biobuzz-intake.md`.
- Parking uses a direct clearance-checked leg when it saves time; otherwise
  it uses the hive-safe corridor. A Garden abort first retracts along the
  pickup line. The planner reserves time to park from the current pose.

MeepMeep uses the same geometry, with illustrated rather than measured feed
pauses. On the field, time nominal and early parks on both alliances, and
check the normal feed, recoverable and persistent jams, vision loss, and
pickup abort before using the revised routes in a match. Do not treat the
start-up tuning values as hardware calibration, and do not claim fresh
pollen-detection accuracy without held-out validation on captures from the
current camera/paddle setup.
