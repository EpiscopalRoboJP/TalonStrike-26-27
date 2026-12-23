# Feeder reference and original prototype

For current match behavior, controls, and calibration requirements, see
[Controls](controls.md) and [Autonomous modes](biobuzz-auto.md). The match
feeder now uses a continuous full-power `Gate` CR servo paddle with no
indexing pockets or reverse pulses. The original throat-sensor prototype
below is kept only as historical design context; its `GATE_POWER`,
`FEED_RECOVERY_SECONDS`, `GATE_REVERSE_SECONDS`, `FEED_PULSE_SECONDS`,
`FOUR_BALL_FEED_BUDGET_SECONDS`, `GATE_CAMERA_INDEX_ENABLED`, and throat-sensor
gating are not used by the current match feed.

## Magazine

Build a single-file magazine that holds four pollen and no more. G407 limits the robot to four scoring elements at once, and match setup puts exactly four preloads in contact with the robot.

- Side guides tall enough that a ball cannot hop the queue when the robot strafe-stops.
- A floor that feeds balls continuously to the existing `Gate` continuous-rotation servo paddle.
- The paddle runs forward at `PADDLE_POWER` (1.0) while feeding; reverse is used only for manual D-pad jog, never by auto feed.
- Do not add a second indexer motor on a drawing alone.

If balls leave the robot cleanly and still miss the cell, stop changing the feeder. Fix hood angle, flywheel compression, and the shot pose first.

## Throat sensor (historical)

The original prototype used a REV Color Sensor V3 named `sensor_color` and
`THROAT_BALL_MAX_INCHES` / `THROAT_DEBOUNCE_READS` to time a forward gate pulse
and detect jams. The current match feeder does not read a throat sensor: it
counts visible pollen from `Webcam 1` and uses the two-frame stable total of
the launch chamber and storage bay. Those legacy fields still exist in tuning
storage for old saved files, but changing them no longer changes match feed
behavior.

If the sensor is mounted on the robot for another OpMode, keep it inside the
robot so it does not stick outside the starting volume or touch field elements
or pollen in a way that would fail inspection. Run `Color Sensor Test` only if
you need to characterize that separate sensor.

## Velocity and flywheel

The launcher hardware name remains `Laucher`. The flywheel is now closed-loop
when `LAUNCHER_TARGET_TICKS_PER_SEC` is greater than 0: `FlywheelController`
uses full power during spin-up, then holds the single calibrated target speed
using the launcher encoder with the PID gains in `BiobuzzMechanisms`.
`LAUNCHER_TARGET_BAND` is the ready band around the target, and the wheel must
stay inside it for `LAUNCHER_SETTLE_MS` before reporting ready. Visible pollen
count never changes the target; it only adds `LAUNCHER_COUNT_BOOST_2/3/4`
(0.04/0.08/0.13 starting values) on top of the voltage-curve base for stable
totals of 2, 3, and 4, with a 1.0 s holdover (`LAUNCHER_COUNT_HOLD_SECONDS`)
from the last fresh reading.

`LAUNCHER_TARGET_TICKS_PER_SEC` starts at 0. Zero is not a shot speed. While it
is 0, the controller uses the voltage-curve base power and the existing
peak-hold tracker; telemetry says `UNCALIBRATED peak-hold`. The PID gains,
spin-up band, ready band, boost values and holdover are starting values, not
measured tuning.

1. Run Launcher Velocity Check.
2. Hold A and shoot pollen into the upward cell from the pose you actually use.
3. When the same ticks/s number keeps hitting, type that number into `LAUNCHER_TARGET_TICKS_PER_SEC`.
4. `LAUNCHER_TARGET_BAND` starts at 0.08. The wheel is ready only inside that fraction of the target. Widen it if a hitting wheel sits just outside the band. Do not enter a target you have not read off this robot.
5. Tune the PID gains and count boosts only from robot shots; do not treat the defaults as measured.

The check OpMode does not save. Dashboard save still writes the hub file, so save only after the odometry fields on screen are the ones you mean to keep.

## What the fast feed does

Once the cycle calls `FastFeeder`:

1. Spin the flywheel up at full power to the calibrated target (or voltage-curve peak-hold when uncalibrated). If the encoder is invalid, or the wheel does not become ready within 2.5 s, the result is PARK and the paddle never moves. Telemetry shows whether the camera or counts are stale.
2. With fresh pollen frames and a non-empty two-frame stable total, latch the paddle at continuous full-power forward (`PADDLE_POWER = 1.0`) only after the wheel reports ready.
3. Each decrease in the stable total counts that many exits; the feed completes when cumulative exits reach the staged limit or the visible total reaches zero. Later count increases never restore a spent exit budget. There are no reverse pulses.
4. If the visible total stays unchanged while still above zero for `FEED_JAM_WINDOW_SECONDS` (starts at 0.45 s), stop the shot and attempt one 2-inch out-and-back recovery shake if route clearance and time allow. Verify fresh frames after the shake: a decrease resumes feeding; an unchanged count or a second jam parks.
5. If the camera is unavailable for 0.75 s, switch to one bounded forward timed feed (`AUTO_TIMED_FEED_SECONDS`, starts at 1.0 s, capped at 2.0 s), mark the exit count unconfirmed, and park afterward without Garden collection.
6. `PRELOAD_COUNT` is the match setup limit (defaults to 4). Keep it at the number actually staged. A feed with zero visible pollen completes without moving the paddle.
7. Feed timing is not calibrated: `FEED_JAM_WINDOW_SECONDS`, `AUTO_TIMED_FEED_SECONDS`, and the boost/PID values are starting defaults until measured on the robot.

## Tests that have not been run

Run these on the robot before trusting the feeder. Record the clock and the hits. Do not write a result into the code until you have it.

- Four preloads, calibrated target filled in from a hitting speed. Time from "wheel ready" to the fourth exit; record hits into the upward cell.
- Confirm `LAUNCHER_COUNT_BOOST_2/3/4` and PID gains with shots at 1, 2, 3 and 4 visible balls; retune only from measured shots.
- Block pollen in the bay on purpose. The paddle must remain forward until the jam window, shake once, then either resume on a count drop or park on an unchanged count. It must never pulse in reverse.
- Remove `Webcam 1` or cover it. The OpMode must still start; after the wheel is ready it must run one bounded forward timed feed, report unconfirmed counts, and park without Garden collection.
- Use a low battery or low `FLYWHEEL_POWER_LOW` so the encoder never enters the ready band. The paddle must stay stopped and the robot must park.
- If exits are clean and the cell misses, change hood, compression, or aim, and leave the paddle sequence alone.

## Pollen bay camera calibration

`Pollen Vision Test` uses Webcam 1 at 1280×720 and shows each storage
ball's image center and bay-relative percentages (left to right, top to
bottom in the camera view). These coordinates describe the image; a
measured bay mapping is needed to turn them into physical distances.

Use gamepad 1 `X` in `Pollen Vision Test` to save raw frames as
`/sdcard/VisionPortal-pollen-<timestamp>.png` on the Control Hub. Capture an
empty bay, one ball at several locations, and multiple balls including
touching and partially obscured layouts. Label the pixel centers of every
visible ball inside the two configured rectangles, using separate layouts
for validation. Paths below are relative to `labels.json`:

```json
{
  "train": [
    {"image": "train-one.png", "centers": [[500, 310]]},
    {"image": "train-empty.png", "centers": []}
  ],
  "validation": [
    {"image": "validation-two.png", "centers": [[510, 290], [602, 382]]}
  ]
}
```

```powershell
.\.venv\Scripts\python.exe -m vision.pollen_calibrate labels.json --output tuned-pollen.json
```

Review misses, false positives, and center error on the validation
frames. To test a candidate without changing match code, push the JSON to
`/sdcard/FIRST/settings/pollen_vision_bench.json` and re-init `Pollen Vision Test`.
After live validation, the shared match config is
`TeamCode/src/main/assets/pollen_vision.json`.

The alternative center model scores the surrounding image pattern at each
location. It can produce separate center estimates for touching balls and
uses the same labels, including empty frames at different paddle angles:

```powershell
.\.venv\Scripts\python.exe -m vision.pollen_centers labels.json --output pollen_centers.bin
adb push pollen_centers.bin /sdcard/FIRST/settings/pollen_centers.bin
```

Re-init `Pollen Vision Test` to see the learned centers. `B` toggles to the
yellow-mask view for comparison. Use the same fixed 1280×720 camera view
as the training captures. To check an individual capture on the laptop,
run `python -m vision.pollen_centers --model pollen_centers.bin --image capture.png`.

The repository's existing held-out validation is on captures from a previous
setup; fresh captures with the surgical-tubing paddle/camera view are required
before claiming accuracy for this hardware. Validate on layouts held out from
training and report misses, false positives, and center error.

### Collect data during practice

In **BiobuzzTeleop → Init**, press **gamepad 1 Y** to arm practice photos.
After **Start**, play with the regular controls. TeleOp saves one unannotated
JPEG per second when Webcam 1 is streaming. The saved count and session
folder are on telemetry. Recording ends at **Stop** and is off each time
TeleOp initializes.

```powershell
adb pull /sdcard/FIRST/settings/pollen_practice_<session> .
```

If `pollen_centers.bin` is installed, TeleOp shows learned ball centers as
bay-relative percentages. Otherwise it uses the bundled yellow detector.
These readings are advisory. TeleOp still requires `Gate` configured as
a continuous-rotation servo.
