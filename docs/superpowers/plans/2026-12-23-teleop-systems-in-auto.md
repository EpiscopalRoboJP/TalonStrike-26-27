# TeleOp Systems in Autonomous — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans for inline implementation or superpowers:subagent-driven-development if the user chooses delegation. Steps use checkbox syntax for tracking.

**Goal:** Give the existing autonomous modes one runner that uses the confirmed TeleOp gate and pollen detector, clears a stuck ball once when there is room and time, and drives shorter clearance-checked routes.

**Architecture:** Share the TeleOp camera and pocket controller. Keep ball counts and jam recovery in the auto feeder, and keep field geometry independent of hardware so both the robot and MeepMeep run the same route shapes.

**Tech stack:** Java 8, FTC SDK, VisionPortal/OpenCV, Road Runner, MeepMeep, and JUnit.

**Spec:** User-approved design in the conversation, captured in the constraints below.

## Global constraints

- Use `Gate` as a `CRServo` with TeleOp's measured 0°/120°/240° pocket indexing. Reuse TeleOp's reference files, phase model, timing, and power settings. Autonomous never invokes the manual jog fallback.
- Use the TeleOp `Webcam 1` configuration and detector, including its learned-centers model when available and its existing yellow detector fallback. One portal runs both gate tracking and pollen detection. No throat sensor, AprilTags, or separate paddle or positional-servo model in match auto.
- Keep the intake on from Start through the active OpMode, including driving, delay, recovery, parking, and the parked display. Stop it on exit. Power the launcher only during a stationary shot, including the spin-up immediately before feeding. Keep the gate and launcher off during a shake.
- Keep the Driver Station choices and their route roles: `Simple` shoots then parks; `Full` shoots, collects, then parks; `Delay` waits before shooting and parking; `Cycle (test)` can collect and shoot again; `Park` keeps the D1/C6 Init selection. Preserve the distinction between a test route and a field-qualified match route.
- Use fresh storage-zone counts for onboard pollen. The front zone can indicate pollen at the intake, but contributes nothing to the onboard count. A change in storage count is evidence of visible movement, not proof of a shot or score.
- Reuse the 28-second planning deadline, configured park buffer and applicable measured time floors. Check park reserve from the live pose during motion, feeding, and recovery. All exits stop the drive and gate before closing camera resources.

## Review focus

- A gate fault at zero power must be distinguishable from a confirmed pocket stop and must never trigger a jog or shake.
- An unchanged or repeated camera frame must not be counted as several observations. Pre-index and mid-shake frames must not prove an exit or recovery.
- If pollen clears while shaking, restart the launcher and wait for it to be ready again. If pollen remains stuck or the camera is lost, park.
- A corner pickup abort starts by retracting at the live pose. The robot cannot shake while flush against the wall or when reserve is too low.
- Red and blue paths must preserve loading-zone overlap and hive clearance even when taking different direct-leg shortcuts due to a live-pose abort.

## 1. Share TeleOp's camera and gate controller

**Files:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/{BiobuzzTeleop,GatePocketIndex}.java`, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/vision/{PollenCamera,PollenVisionProcessor}.java`, and `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/GatePocketIndexTest.java`.

- [ ] Extend `GatePocketIndexTest` with `automaticIndexNeverJogsOnMissingPhase` (power stays `0`, state becomes `FAULT`), `automaticIndexReportsFaultOnStaleFrame` (state changes from `MOVING` to `FAULT` and power goes to `0`), and `automaticIndexOnlyConfirmsAfterSettling` (zero power during `SETTLING`, `COMPLETE` only after the fresh settled frame). Keep all existing TeleOp tests intact.
- [ ] Run `.\gradlew.bat :TeamCode:testDebugUnitTest --tests "*GatePocketIndexTest"`; verify the new tests fail because the automatic interface is missing.
- [ ] Add `double updateAutomatic(boolean advance, GatePocketVision.Reading reading, long now)` and `GatePocketIndex.State state()` with `IDLE`, `MOVING`, `SETTLING`, `COMPLETE`, and `FAULT`. `advance` is a single request, not a held button. Keep one implementation of phase validation, pocket targeting, motion, and settling; leave the current `update(up, down, reading, now)` button behavior intact.
- [ ] Give `PollenCamera` one shared match factory that loads the TeleOp gate references and owns the match portal and pocket-model lifecycle. Expose `GatePocketVision.Reading gateReading()` and `PollenVisionProcessor.Reading pollenReading()`; the latter pairs a result and capture timestamp in one immutable snapshot and returns no usable reading on error or at the existing 500 ms freshness limit. Use the original source-frame timestamp for async learned detections. Point TeleOp at the shared factory, preserving its practice recorder and telemetry.
- [ ] Run the focused gate tests and verify the TeleOp manual and automatic cases all pass.

## 2. Share and shorten route geometry

**Files:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/{AutoProfile,CycleRoute,CycleFootprint,CycleMotion}.java`, `MeepMeepTesting/src/main/java/org/firstinspires/ftc/teamcode/meepmeep/MeepMeepTesting.java`, and `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/{CycleRouteTest,ParkRouteTest}.java`.

- [ ] Add `clearDirectParkUsesFewerStops`, `cornerAbortRetractsBeforeSidewaysTravel`, `delayParksOnTheFarSideOfHive`, and `shakeReturnsToShotAndRejectsUnsafePaths`. Assert fewer legs than the old corridor on a clear nominal case; no lateral move before a live-pose corner retract; no hive intersection for the far-wall start; and no shake at a wall-flush pose. Check corresponding red and blue cases and loading-zone overlap.
- [ ] Run `.\gradlew.bat :TeamCode:testDebugUnitTest --tests "*CycleRouteTest" --tests "*ParkRouteTest"` and confirm the new shortcut and shake cases fail.
- [ ] Extend the existing checked planner to support each route's configured start and target poses. For a park leg, try a direct fixed-heading translation after any mandatory wall retract; keep the existing split hive-corridor route as fallback. Pick the valid candidate with the lower motion sketch rather than assuming a shorter distance is always faster. Check turns separately; retain Garden line checks, planned off-wall parking, and live footprint guards.
- [ ] Add `List<CycleRoute.Step> recoveryShake(Pose2d from)` for a brief, fixed-heading lateral excursion and return, starting with a 2-inch excursion toward the safe side. This is a starting value for field tuning. Return no route if the full excursion and return fail the usual clearance checks. No open-loop move and no shake at the wall.
- [ ] Use the same checked routes for the corresponding MeepMeep previews. Run the focused tests and `.\gradlew.bat :MeepMeepTesting:compileJava`; check that all selected and early-park paths use the same planner.

## 3. Run the modes through one feeder and one auto runner

**Files:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/{BiobuzzAutoBase,BiobuzzAutoSimple,BiobuzzAutoFull,BiobuzzAutoDelay,BiobuzzAutoCycle,BiobuzzAutoPark,FastFeeder,GardenPass,BiobuzzMechanisms,AutoTuningStore}.java` and `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/FastFeederTest.java`.

- [ ] Add feeder state tests with a fake clock, captured frame timestamps, and simulated gate status: `sameFrameDoesNotConfirmProgress`, `confirmedGateFaultParksWithoutShake`, `stalledPollenShakesOnceAndSpinsUpBeforeRetry`, `noClearanceOrTimeSkipsShake`, and `cameraLossDuringRecoveryParks`. Assert the launcher and gate are off during motion, intake remains on, and no second shake or unconfirmed gate command occurs. Add a case in which a ball clears during the normal intake wait and the feeder resumes without shaking.
- [ ] Run `.\gradlew.bat :TeamCode:testDebugUnitTest --tests "*FastFeederTest"` and confirm the new state transitions fail before replacing the old feeder.
- [ ] Use `FastFeeder` as the single bounded shooting sequence. Use the TeleOp launcher readiness behavior, request one forward pocket at a time, and compare consecutive, distinct fresh storage readings after the index to a stable pre-index reading. Start with two agreeing frames and 0.75 seconds of sustained no progress after a confirmed index as the recovery trigger. Keep intake running during that wait. Never command another index on stale data or count beyond the configured preload or four-ball cap. Use the park reserve and per-pocket deadline so a late start can feed what fits.
- [ ] On sustained blockage, stop the launcher and gate, run one validated shake if it and a return to a valid shot pose leave time to park, and reacquire fresh observations after movement. Resume only when those show progress, rechecking the shot pose and launcher readiness. If recovery does not clear the ball, leave for park. Treat a gate fault as a direct park.
- [ ] Update `GardenPass` to finish a push on a confirmed storage count increase and keep/cap the planned straight retract. If fresh frames consistently show pollen in front without an increase in storage, allow at most one recovery after the retract; if pollen reaches storage, resume the selected route. Never use front count alone as possession or initiate movement to shake during stale vision.
- [ ] Put the runner and mechanism lifecycle in `BiobuzzAutoBase`. Make the Driver Station OpModes select route behavior; remove the duplicate timed shooting and experimental match-only branches after migrating callers. `Park` must still be selectable and run without a camera. Keep old hub settings files readable while retiring match settings that no longer control anything. Preserve bench entry points and unrelated working-tree changes.
- [ ] Run the focused feeder tests, then `.\gradlew.bat :TeamCode:testDebugUnitTest :MeepMeepTesting:compileJava`. Review the package diff for any route motion that spins the launcher or stops intake during active auto.

## 4. Verify on the robot and update operator-facing notes

**Files:** `docs/biobuzz-cycle.md`, `docs/biobuzz-feeder.md`, `docs/biobuzz-intake.md`, `docs/biobuzz-promotion.md`, and `docs/gate-cr-motion.md`.

- [ ] Update the affected notes with the shared `Webcam 1` and gate files, the intake and launcher behavior, the bounded recovery, and park-on-failure conditions. Keep bench calibration instructions distinct from the match setup.
- [ ] Compare nominal and abort routes in MeepMeep for both alliances. Record leg counts and estimated park times for the paths actually changed; report them as estimates.
- [ ] On the robot, verify a normal volley, pollen that clears during intake wait, pollen that clears after the shake, pollen that stays stuck, vision loss, slow spin, an interrupted Garden push, and late park reserve. Verify all active modes leave intake powered and never power the launcher during drive or shake. Confirm final zone overlap and record actual timings before any promotion claim.
