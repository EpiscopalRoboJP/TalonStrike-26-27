# BIOBUZZ Controls Map

Primary driver controls for **BiobuzzTeleop**. Start this OpMode from the Driver Station before using the gamepads.

![Diagram of all BiobuzzTeleop gamepad controls](controls-map.svg)

Controller photo: [Logitech F310 Gamepad](https://commons.wikimedia.org/wiki/File:Logitech_F310_Gamepad.jpg) by Santeri Viinamäki, [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/). Resized and incorporated into the diagram; the diagram is shared under the same license.

Set the F310's rear switch to **X** (XInput) mode.

## Gamepad 1 — Drive

| Control | Action |
|---|---|
| Left stick (up/down) | Drive forward/back |
| Left stick (left/right) | Strafe left/right |
| Right stick (left/right) | Turn |
| D-pad left / right | Fine aim left / right |
| **X** | Toggle shooting-defense mode |
| Defense mode: D-pad up / down | Fine drive forward / backward |

In shooting-defense mode, stick drive and turn are slowed. When the sticks and D-pad are released, the robot holds its current position; moving the sticks resumes manual adjustment and sets a new hold position.

## Gamepad 2 — Mechanisms

| Control | Action |
|---|---|
| Left stick (up/down) | Intake in / out |
| Right stick (up/down) | Launcher speed/direction |
| D-pad up (hold) | Gate forward |
| D-pad down (hold) | Gate backward |
| D-pad left | Toggle shooting mode: run intake and flywheel continuously |
| Left bumper (hold) | Retract javelin |
| Right bumper (hold) | Deploy javelin |
| Both triggers + D-pad right | Toggle rainbow party lights |

For the gate and javelin, releasing the control stops the mechanism. If opposite directions are pressed together, that mechanism stops.

Shooting mode overrides both mechanism sticks with the autonomous intake feed power and voltage-adjusted flywheel power. Press D-pad left again to return to stick control; if a stick is displaced, its manual command takes effect immediately. The RGB light turns cyan while shooting mode is on, including during party mode. The gate remains manually controlled.

## Quick layout

```text
GAMEPAD 1                         GAMEPAD 2
┌──────────────────────┐         ┌──────────────────────┐
│ D-pad: aim / defense │         │ D-pad ↑↓: gate       │
│ X: defense toggle    │         │ D-pad → + triggers:  │
│                      │         │   party lights       │
│                      │         │ D-pad ←: shooting    │
│ Left stick:          │         │ LB / RB: javelin     │
│   drive + strafe     │         │                      │
│ Right stick: turn    │         │ Left stick: intake   │
└──────────────────────┘         │ Right stick: launcher│
                                 └──────────────────────┘
```

## Notes

- Stick inputs use a small deadzone and an exponential response curve for finer control.
- Gamepad 1 D-pad up/down only nudges the drive while shooting-defense mode is enabled.
- Controls above describe the competition teleop. Bench, tuning, test, and autonomous OpModes may assign different controls.
