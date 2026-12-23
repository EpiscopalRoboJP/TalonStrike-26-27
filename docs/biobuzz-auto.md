# Autonomous modes

`Simple` shoots preloads from setup by default, then parks. A nonzero shot
offset can add an approach. `Full` also collects from the Garden.
`Delay` starts on the opposite wall, waits, shoots and parks. `Cycle (test)`
can return to shoot Garden pickups if time permits; it remains a test mode.
`Park` uses A in Init for blue D1 or B for red C6; no camera is required.
The other modes use the Dashboard `BLUE_SIDE` setting.

## Match setup

- Configure `Gate` as a `CRServo` and keep the same `Webcam 1`, reference PNGs
  and `gate_phase.bin` that TeleOp uses. See [CR gate calibration](gate-cr-motion.md).
  Auto uses the same `pollen_centers.bin` if installed and the same yellow
  detector fallback. No separate camera or sensor configuration is required.
- The intake runs throughout active auto. The launcher runs only at a shot,
  including spin-up. Once the wheel is ready the gate advances one pocket at
  a time. If the camera or angle is unavailable, auto switches to bounded
  forward bursts at the regular gate power, then parks without trying to
  collect. A motion fault still stops the feed. A fresh change in storage
  count indicates movement in the bay, not a scored shot.
- If a confirmed index leaves the same pollen count for 0.75 seconds, the
  robot may strafe 2 inches and return once. The launcher and gate stay off.
  If there is no allowed route, no fresh evidence of movement afterward, or
  not enough time to park, the robot parks. A Garden shake happens only
  after pulling straight out of the row and checking fresh frames again.
  The robot attempts at most one shake per autonomous run.
- Parking uses a direct clearance-checked leg when it saves time; otherwise
  it uses the hive-safe corridor. A Garden abort first retracts along the
  pickup line. The planner reserves time to park from the current pose.

MeepMeep uses the same geometry, with illustrated rather than measured feed
pauses. On the field, time nominal and early parks on both alliances, and
check the normal feed, recoverable and persistent jams, vision loss, and
pickup abort before using the revised routes in a match.
