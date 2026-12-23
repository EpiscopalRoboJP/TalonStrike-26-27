# Continuous paddle and pollen-focused vision design

## Intent

Replace the three-position, camera-indexed gate with a continuously spinning
paddle driven through surgical tubing. Gate angle and pocket indexing are no
longer needed; only pollen detection and reliable feeding remain.

The flywheel must deliver every pollen at the same launch speed. More pollen
in the launch path means more load, so the flywheel controller must raise its
power as the visible pollen count grows while holding one calibrated target
speed. Spin-up must be as fast as the hardware allows. The paddle runs at a
constant full power whenever feeding is active.

## Goals

- TeleOp and Auto use the `Gate` CR servo as a continuous paddle at full
  forward power while shooting/feeding, with hold-to-jog D-pad control.
- The flywheel uses closed-loop speed control against one calibrated target
  speed for every shot. Visible pollen count changes commanded power, not the
  target speed.
- Spin-up uses full available power until the wheel approaches the target,
  then hands off to the closed-loop controller so the wheel reaches and holds
  speed as quickly as possible without integral windup.
- Pollen detection accuracy improves and is validated on fresh captures from
  the surgical-tubing setup.
- Old gate-angle/pocket vision, calibration files, and indexing logic are
  removed from match paths.

## Non-goals and anti-goals

- No gate angle, pocket, or reference-image detection in match OpModes.
- No encoder or camera feedback controlling paddle angle or stopping position.
- No DPAD/indexed pocket motion in Auto.
- No analog paddle speed control; paddle power is constant magnitude at max.
- No guessed flywheel target speed. A value is used only after it is calibrated
  from this robot's actual shots.
- No drive, intake, javelin, route geometry, or AprilTag aiming redesign.
- Do not lower the pollen model threshold blindly if it raises false positives
  on empty frames.

## Constraints

- Hardware names stay unchanged: `Gate` is a `CRServo`, `Laucher` is a
  `DcMotorEx` with a working encoder, `Webcam 1` is the pollen camera.
- The launcher encoder may be read while the motor runs without the SDK's
  built-in velocity mode; the controller writes motor power directly.
- The paddle's forward direction remains the sign that `GATE_POWER` used
  (positive); reverse is negative.
- Existing safety stops, Auto cutoff/park-reserve checks, and camera startup
  suppression remain.
- A missing or uncalibrated launcher target must not cause an uncontrolled
  full-power spin; existing open-loop voltage behavior remains the fallback
  until a target is calibrated.
- Keep Python and Java pollen scoring behavior consistent for the same model
  file.

## Approaches considered

### Flywheel control

1. **Stepped open-loop power with a full-power spin-up (rejected).** Keep the
   existing voltage curve and add count-based power steps, using full power
   until a time or peak-speed threshold. It is simple, but RPM varies with
   battery, motor heat, and ball load, so it cannot guarantee the same shot
   speed. The user selected closed-loop control instead.
2. **Closed-loop target speed with count-based power boost (selected).** Use
   the launcher encoder to hold one calibrated target speed. Apply full power
   while far below target, then close the loop with feedforward, count boost,
   and PID trim. This directly targets the requirement: the target speed is
   unchanged by pollen count, while extra power keeps the wheel there under
   heavier load and speeds recovery after each ball.
3. **Fixed open-loop voltage power (current behavior, rejected).** It has no
   count awareness and no velocity correction. It remains only as the
   uncalibrated fallback.

### Paddle operation

The indexed three-stop gate is removed. The selected behavior is a CR servo
driven forward at maximum power during feeding, with no closed-loop angle
control. Full power was chosen over a reduced constant speed because the user
wants maximum, predictable feed motion and the surgical tubing provides the
compliance.

## Design

### 1. Flywheel closed-loop controller

Create one shared flywheel controller used by `BiobuzzTeleop`,
`BiobuzzAutoBase`/the Auto feeder, and `Launcher Velocity Check`. It replaces
the per-OpMode `LauncherSpeedTracker` decisions for the calibrated path.

**Inputs per update:** time, demand (hold/off), measured encoder speed
(ticks/s), fresh stable pollen count, battery voltage.

**Target:** one calibrated `LAUNCHER_TARGET_TICKS_PER_SEC` for all shots.
`LAUNCHER_TARGET_BAND` defines the ready band around it. Readiness requires
the measured speed to remain in the band for the existing settle interval.
The controller never changes the target because of pollen count.

**Count tiers:** count is the stable total visible pollen in the launch
chamber (`front`) plus the storage bay (`storage`), capped at four. A count of
0 or 1 uses the base tier; each higher count adds a Dashboard-tunable boost
step, so 2 gets more than 1 and 4 gets more than 2. The boost is a
feedforward/power term only. Recommended starting shape is a per-count table
with 0/1 as baseline, then increasing steps for 2, 3, and 4; exact values are
tuned on the robot and marked as starting values, not measurements.

If the fresh stable count becomes unavailable, retain the last tier for a
bounded holdover (a Dashboard-tunable duration, starting at one second from
the last fresh stable reading), then drop to the base tier. Never interpret a
missing count as zero balls or as four balls. The closed-loop speed target
does not change during this holdover.

**Power calculation:**

- On a new hold request, reset integral and derivative history and start
  below target.
- While measured speed is more than a tunable spin-up band below target,
  command full power (`1.0`). Hold the integrator at zero during this phase so
  it cannot wind up.
- Inside the spin-up band, command `voltage_base + count_boost + PID trim`.
  `voltage_base` reuses the existing battery-voltage curve. PID uses measured
  speed error and measured acceleration, with bounded integral and
  anti-windup when the output clamps at 0 or 1.
- Clip final power to the motor's valid range. When demand turns off, set
  power to zero and reset controller state.
- If the encoder reading is invalid, fall back to the voltage-based hold power
  and report the fault; do not integrate bad feedback.

**Uncalibrated fallback:** when `LAUNCHER_TARGET_TICKS_PER_SEC <= 0`, use the
existing voltage-curve power and peak-hold readiness so the robot remains
usable for bench work. Count boost and closed-loop control activate only after
a positive target is calibrated. Telemetry labels this state uncalibrated.

**TeleOp demand:** shooting mode requests the calibrated target. With shooting
mode off, holding the right stick beyond the deadzone requests the same
forward target speed; releasing stops the flywheel. Partial stick deflection
does not select a lower power or reverse, because every shot should use the
same closed-loop target. (This is a behavioral change from the old analog
launcher power.)

**Auto demand:** demand is on during an Auto shot/feed sequence and off when
that sequence stops, times out, or loses the park reserve.

### 2. Continuous paddle

Rename/use a dedicated `PADDLE_POWER = 1.0` for forward feed and
`-PADDLE_POWER` for manual reverse. The CR servo is commanded directly with
that constant magnitude; there is no phase, pocket, INDEX, settling, or
approach-power state.

**TeleOp behavior:**

- Shooting mode arms the paddle. It starts forward at full power only after
  the flywheel reports ready, so the first ball is not pushed into a wheel that
  is still spinning up. Once started, it stays at full forward power until
  shooting mode is turned off or the OpMode stops.
- D-pad Up or Down overrides automatic paddle motion and runs forward or
  reverse at full power while held. Releasing resumes automatic forward
  immediately if the shooting-mode feed was already latched when the override
  began, even if measured flywheel speed is momentarily below the ready band.
  If the feed had not yet latched, releasing returns to waiting for initial
  flywheel readiness. Losing flywheel readiness during normal feeding does not
  stop an already latched paddle.
- Holding both D-pad directions commands zero. The same rule applies if
  shooting mode is active.
- OpMode stop, init/end cleanup, and leaving shooting mode immediately command
  zero.

**Auto behavior:**

- Auto spins the flywheel to target before starting the paddle.
- Once ready, the Auto feeder latches the paddle forward at full power and
  leaves its speed constant while feeding. Flywheel recovery is handled by the
  flywheel controller, not by pausing or pulsing the paddle.
- The paddle stops when feeding completes, the time cutoff or park reserve is
  reached, the OpMode stops, or a camera-unavailable timed fallback ends.
- Paddle reverse is not used in normal Auto. On a persistent jam, stop the
  feed and use the existing single shake-and-verify recovery if time permits;
  otherwise stop and park. Do not add repeated reverse pulsing.

**Readiness gating is a design call:** both TeleOp and Auto wait for flywheel
readiness before latching continuous feed. Manual D-pad jogging remains
available regardless of flywheel state for testing and clearing the paddle.

### 3. Auto feeding without gate indexing

Replace the gate-index steps in `FastFeeder` with a continuous feeder state
machine built from the existing operational safeguards:

1. **Spin up:** flywheel demand on, paddle off. Wait up to the existing
   spin-up timeout for flywheel readiness. Abort and park on timeout.
2. **Feed:** require fresh stable pollen evidence before starting, then latch
   the paddle forward at max. Keep updating the flywheel controller with the
   fresh stable total visible pollen count.
3. **Complete:** `limit` is the Auto ball budget passed to the feeder
   (preloads or collected count), not a separate camera counter. Each observed
   decrease in the fresh stable total visible count is one visible exit; a
   single update that drops by two counts as two exits. Stop when observed
   exits reach `limit` or when the stable total reaches zero. A later count
   increase does not restore spent budget. Keep the cutoff, park-reserve
   check, and OpMode-active check as hard stops.
4. **Camera unavailable/stale:** use a bounded forward timed feed at full
   paddle power for the configured fallback duration, then stop. Never reverse
   automatically. Mark the count unconfirmed and skip later Garden collection
   when confirmation is unavailable, matching the existing policy.
5. **Stuck pollen:** if the flywheel is ready, pollen remains visible, and the
   count does not change for the jam window, stop and attempt the existing
   single shake recovery if it fits; if still stuck, stop and park.

There are no pocket-index targets, no fixed 120-degree moves, and no timed
return phase after an index.

### 4. Remove gate-angle match dependencies

- `PollenCamera` exposes only pollen results, state, and model-mode status; it
  no longer loads or processes gate ROI/pocket data.
- `BiobuzzTeleop` and `BiobuzzAutoBase` drop `GatePocketIndex` and all
  gate-reading/status/phase telemetry. Their telemetry shows paddle command
  and flywheel target/measured/ready/count/power instead.
- Remove obsolete gate-angle production classes, models, reference-pocket
  loading, tests, and gate-vision-only bench OpModes once no match path
  references them. Keep generic motor/servo bench utilities only if they no
  longer depend on deleted gate vision. Remove obsolete gate calibration docs
  or replace them with the new control documentation.
- Update `docs/controls.md` and Auto documentation to describe hold-to-jog
  paddle, shooting-mode feed, closed-loop flywheel, and count boost.

### 5. Pollen accuracy work

The existing learned-center model remains the primary detector. Its current
held-out baseline is 13 of 18 labeled balls matched with zero false positives
and about 11.4 px mean center error; the latest live preview visibly had four
balls while telemetry reported three. Surgical tubing changes the camera view,
so old images are useful for regression only.

**Fresh data:** capture and label new 1280x720 frames with the actual tubing
paddle installed and the camera fixed in its final pose. Include empty frames,
one through four balls, balls in both zones, touching/partially occluded
layouts, and frames during/after feed motion. Record every visible center;
label empty frames explicitly. Keep captures grouped by session/layout so
validation layouts are not present in training.

**Model improvement:** train candidate center models on the expanded labeled
set with hard negatives from empty frames, holder/tubing clutter, and
false-positive peaks. Test additional color/shading/edge feature channels and
multi-scale sampling against the current model on the held-out split. Select
the threshold and model by exact-frame accuracy, per-ball recall/precision,
and center error, prioritizing zero false positives on empty frames over a
lower threshold that creates false balls. Keep the existing PCM1 loader and
format compatibility. If a winner needs extra channels or scales that PCM1
cannot represent, add a versioned format with explicit channel/scale metadata
and matching Java/Python loaders; do not silently redefine PCM1. Keep scoring
parity for every supported model version.

**Runtime and diagnostics:** use a fresh two-frame stable total count for
flywheel boost and feed completion, preserving the two-frame debounce and
startup suppression. Show per-frame ball count, model mode, and threshold
status on telemetry. Remove gate processing from the shared camera to avoid
competing with pollen inference.

**Acceptance evidence:** report held-out metrics on the new setup and compare
against the prior baseline. Then test on the robot with known layouts and live
telemetry; record misses/false positives and repeat with empty and full bays.
No accuracy claim is made from training frames alone.

## Testing and validation

- Pure Java unit tests for the flywheel controller using synthetic speed
  traces: full-power spin-up below target, ready band/settle, count boost
  increases commanded power while target stays fixed, anti-windup, output
  clamping, release reset, invalid encoder fallback, and uncalibrated fallback.
- Unit tests for TeleOp paddle command precedence: shooting-mode ready latch,
  D-pad hold override/release, both-buttons cancel, immediate stop.
- Auto feeder tests with synthetic stable counts: complete at zero/count
  limit, spin-up timeout, cutoff/park reserve, stale/unavailable camera timed
  fallback, jam handling, and no reverse pulses.
- Pollen Python tests plus Java/Python prediction parity for the model.
- Update documentation and remove obsolete gate tests/references.
- Build and run: `gradlew.bat :TeamCode:testDebugUnitTest`,
  `gradlew.bat :TeamCode:assembleDebug`, and Python
  `unittest discover -s vision -t .`.
- Robot bench validation: calibrate target speed from actual upward-cell
  hits, measure spin-up time and speed hold with 1/2/4 balls, verify power
  tiers and ready indication, verify paddle forward full power and D-pad
  jogging, and test Auto with fresh counts before relying on it in a match.
