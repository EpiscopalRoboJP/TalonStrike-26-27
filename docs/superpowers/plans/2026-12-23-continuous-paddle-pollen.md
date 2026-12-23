# Continuous Paddle and Pollen-Focused Flywheel Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the indexed gate with a continuous full-power paddle, hold one calibrated flywheel speed with count-based power boost, and remove gate-angle vision from match paths without regressing pollen accuracy.

**Architecture:** A pure-Java `FlywheelController` owns closed-loop speed control, spin-up, count-gain holdover, and the uncalibrated fallback. A pure-Java `PaddleController` owns TeleOp latch/jog precedence. `FastFeeder` becomes a continuous feed state machine that consumes two-frame stable total pollen counts. `PollenCamera` exposes only pollen inference; obsolete gate-angle classes and indexing are deleted.

**Tech Stack:** Java 8 / FTC SDK, JUnit 4, Gradle, OpenCV/Android vision, Python 3 OpenCV/NumPy model tools.

**Spec:** `docs/superpowers/specs/2026-12-23-continuous-paddle-pollen-design.md`

## Global Constraints

- Hardware names remain `Gate` (`CRServo`), `Laucher` (`DcMotorEx` with encoder), `Webcam 1`.
- Paddle forward is positive full power `PADDLE_POWER = 1.0`; reverse is `-PADDLE_POWER`; no analog or indexed motion.
- Flywheel target speed never changes with pollen count. Count changes only the power boost.
- `LAUNCHER_TARGET_TICKS_PER_SEC <= 0` must use voltage-curve/peak-hold fallback, never closed-loop full-power spin.
- Missing or stale counts use the last boost tier for at most `LAUNCHER_COUNT_HOLD_SECONDS` (starting at 1.0 s), then base tier; never treat missing as 0 or 4.
- Wait for initial flywheel readiness before latching continuous feed; manual D-pad jog always works; both D-pad directions stop; mode exit and OpMode stop command zero.
- Keep cutoff, park-reserve, camera-unavailable timed fallback, single shake-and-verify, and uncalled-for-Garden-collection policies.
- Keep PCM1 compatibility and Java/Python scoring parity; do not guess calibrated robot values.

## Review Focus

- A sticky or invalid launcher encoder reading during closed-loop hold must not integrate windup or spin to full power forever; fall back to voltage power and report the fault.
- Releasing D-pad after a latched feed must resume forward even if flywheel speed has momentarily dipped, while releasing before latch must keep waiting for readiness.
- A single two-count drop must spend two balls of the Auto budget; a later count increase must not restore spent budget.
- Stale or unavailable camera mid-feed must produce one bounded forward interval and mark the result unconfirmed, never reverse or run indefinitely.
- A jam that persists after one shake must stop and park; no repeated shake or reverse pulses.

---

### Task 1: Flywheel calibration tuning and closed-loop controller

**Files:**
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BiobuzzMechanisms.java`
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/AutoTuningStore.java`
- Create: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/FlywheelController.java`
- Create: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/FlywheelControllerTest.java`

**Interfaces:**
- Produces `FlywheelController.Output` fields `power`, `ready`, `target`, `boostTier`, `countFresh`, `encoderValid`, `mode`.
- Produces `FlywheelController.update(long nowNanos, boolean demand, double measuredTicksPerSec, boolean encoderValid, double voltage, long countTimestampNanos, int stableCount)`.
- Produces `FlywheelController.reset()`, `BiobuzzMechanisms.PADDLE_POWER = 1.0`, and tunable starting constants `LAUNCHER_SPINUP_BAND`, `LAUNCHER_TARGET_KP/KI/KD`, `LAUNCHER_INTEGRAL_LIMIT`, `LAUNCHER_COUNT_BOOST_2/3/4`, `LAUNCHER_COUNT_HOLD_SECONDS`.

- [ ] **Step 1: Write failing controller tests** covering full-power spin-up with zero integral, handoff at the spin-up band, band settle readiness, count-tier power increase at fixed target, missing-count 1 s holdover then base, anti-windup/clamping, release reset, invalid encoder voltage fallback, and target <= 0 peak-hold fallback.
- [ ] **Step 2: Run `gradlew.bat :TeamCode:testDebugUnitTest --tests "*FlywheelControllerTest"`** and confirm failure because the class is absent.
- [ ] **Step 3: Implement the controller and constants**, including persistence of the new tunables in `AutoTuningStore` while keeping old JSON keys optional.
- [ ] **Step 4: Rerun the focused test and confirm PASS.**
- [ ] **Step 5: Commit** `add closed-loop flywheel controller`.

### Task 2: TeleOp continuous paddle and calibrated flywheel demand

**Files:**
- Create: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PaddleController.java`
- Create: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/PaddleControllerTest.java`
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BiobuzzTeleop.java`

**Interfaces:**
- Produces `PaddleController.update(boolean shootingMode, boolean flywheelReady, boolean dpadUp, boolean dpadDown)` returning its `Output` (`power`, `latched`, `mode`).
- Consumes `FlywheelController` from Task 1.

- [ ] **Step 1: Write failing paddle tests** for ready latch, not latched before ready, latch surviving readiness loss, D-pad override/release both before and after latch, both buttons zero, mode exit reset, and manual jog while shooting mode is off.
- [ ] **Step 2: Run the focused paddle test** and confirm failure.
- [ ] **Step 3: Implement `PaddleController` and wire TeleOp** so shooting mode or right-stick outside deadzone demands the flywheel (`FlywheelController`), camera is `PollenCamera.openIfConfigured`, gate power comes only from `PaddleController` using `gate`, and telemetry reports flywheel target/measured/ready/count/power and paddle command/status. Remove `GatePocketIndex` and gate-vision telemetry.
- [ ] **Step 4: Run paddle test** and confirm PASS.
- [ ] **Step 5: Commit** `drive continuous TeleOp paddle and flywheel`.

### Task 3: Stable total pollen count and continuous Auto feeder

**Files:**
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PollenCount.java`
- Modify: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/PollenCountTest.java`
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/FastFeeder.java`
- Modify: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/FastFeederTest.java`
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BiobuzzAutoBase.java`
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/AutoProfile.java`
- Modify: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/SimpleAutoSimulationTest.java`

**Interfaces:**
- `PollenCount` keeps `observe(now, sample)` returning stable storage count, keeps `frontPresence()`, and produces `stableTotal()` (capped `front + storage`, `-1` unavailable).
- `FastFeeder.update(long now, PollenCount.Sample sample, boolean launcherReady, boolean timeFits)`; `launcherOn()`, `paddleOn()`, `timed()`, `note()`, `finishShake(long, boolean)`.
- `FastFeeder.Step` = `SPINUP, FEED, SHAKE, VERIFY, TIMED_FEED, COMPLETE, PARK`.

- [ ] **Step 1: Extend PollenCount tests** for stable total count and update FastFeeder tests to the continuous contract: readiness gating with fresh pollen, two-count drop spends two, zero-count completion, budget not restored on increase, cutoff/reserve park, stale-camera bounded timed feed, one-shake recovery, persistent jam park, and no reverse.
- [ ] **Step 2: Run focused tests** and confirm failure against the old implementation.
- [ ] **Step 3: Implement PollenCount stable total, FastFeeder state machine, and AutoBase wiring** to `FlywheelController` + `PaddleController`-equivalent full-power paddle output. Remove gate-index dependencies, update AutoProfile timing helper, and show flee/paddle telemetry.
- [ ] **Step 4: Run focused tests** and confirm PASS.
- [ ] **Step 5: Commit** `feed continuously from stable total pollen count`.

### Task 4: Remove gate-angle vision from match and workspace paths

**Files:**
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/vision/PollenCamera.java`
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PollenVisionTest.java`
- Delete obsolete gate vision/bench/calibration classes and tests under `TeamCode/src/main/java/.../vision`, `TeamCode/src/main/java/.../teamcode`, and `TeamCode/src/test/java/...`.

- [ ] **Step 1: Remove gate constructors/methods from PollenCamera** so `openMatch` and `openIfConfigured` load only pollen detection and no gate processor/ROIs.
- [ ] **Step 2: Update PollenVisionTest** to pollen-only diagnostics; delete compiled references to old gate classes (including gate bench OpModes, `GatePocketIndex`, `GateServoAxis`, tests, and Python gate/paddle scripts no longer used).
- [ ] **Step 3: Run `gradlew.bat :TeamCode:compileDebugJavaWithJavac`** and confirm no missing symbols.
- [ ] **Step 4: Commit** `remove gate-angle vision and indexing`.

### Task 5: Pollen accuracy evidence, docs, full build, and upload

**Files:**
- Modify/add Python tests and model tooling under `vision/` as needed for count/score parity and validation.
- Modify `docs/controls.md`, `docs/biobuzz-auto.md`, `docs/biobuzz-feeder.md`; remove or replace obsolete gate docs.

- [ ] **Step 1: Add/update Python parity and detector tests** and run `python -m unittest discover -s vision -t .`; fix failures. Report fresh-capture accuracy only from actual labeled new-setup validation, otherwise state hardware validation remains required.
- [ ] **Step 2: Update documentation** for continuous paddle, hold-to-jog, closed-loop flywheel, count boost, and Auto feeding.
- [ ] **Step 3: Run full tests** `gradlew.bat :TeamCode:testDebugUnitTest` and build `gradlew.bat :TeamCode:assembleDebug`; confirm both succeed.
- [ ] **Step 4: Commit** docs/tests and record exact commands/results.
- [ ] **Step 5: Check ADB device** and install the debug APK if a Control Hub is connected; otherwise report upload blocked. Do not claim robot calibration or field accuracy without robot data.
