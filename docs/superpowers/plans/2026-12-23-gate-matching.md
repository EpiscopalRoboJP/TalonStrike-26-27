# Gate angle recovery implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Recover distinctive paddle views under illumination changes.

**Architecture:** Keep the GPH1 matcher first. On rejected frames, compare normalized paddle profiles using visible edge positions and excluding yellow regions.

**Tech Stack:** Python, NumPy, Java, OpenCV.

**Spec:** `docs/superpowers/specs/2026-12-23-gate-matching-design.md`

## Global Constraints
Keep fixed targets and manual fallback. Use stationary camera checks only.

## Review Focus
Yellow below a blade must not shift its edge. Flat frames must remain unknown.
Repeated patterns must remain ambiguous. A clean match must retain its angle.
The 0° wrap must use circular distances.

### Task 1: Match visible profiles
- [ ] In `vision/test_gate_phase.py`, use a known blade profile at 150° and assert
  `abs(angle - 150) <= 2` after a lighting shift and yellow background.
  Assert `np.isnan(angle)` for flat and duplicated profiles and circular
  error below 2° for a clean 0° sample.
- [ ] Run `.venv\Scripts\python.exe -m unittest vision.test_gate_phase` and verify the loaded case fails.
- [ ] In `vision/gate_phase.py` add `recover(samples, query) -> float` on rejection.
  Require visible structure and separation from distant competitors.
- [ ] Run `python -m unittest discover -s vision -t .` and replay the preview and 770 frames. Check accepted clean angles are unchanged.
- [ ] Commit the two Python paths only.

### Task 2: Match Java behavior
- [ ] Add the same inputs and expected angles in `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/vision/GatePhaseTest.java`.
- [ ] Run `gradlew.bat :TeamCode:testDebugUnitTest` and verify the recovery test fails.
- [ ] Implement `static double recover(float[][] samples, float[] query)` in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/vision/GatePhase.java`, matching Task 1.
- [ ] Run `gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`; check both pass. Check stationary camera only if connected and idle.
- [ ] Commit only the matcher and tests, preserving other work.
