# Gate paddle camera

This is the experimental paddle bench. The current match modes use the
[shared TeleOp CR gate calibration](gate-cr-motion.md) instead. References
below to the earlier Cycle configuration describe the original test design.

The gate has three paddles, 120 degrees apart. One inner face is red, one is blue, and one is black. A single area can fit two angles, so the bench does not turn area into an angle with a line or a sine. It stores views you label, then refuses the pose when two of those views still fit.

Color order is not assumed. The bench lists the paints in the order your labeled angles increase. Red, then blue, then black is only an example of the paint you have, not the direction the gate turns.

There is no measured angle error in this code. `GATE_CAMERA_INDEX_ENABLED` stays false until Gate Paddle Bench has been run on this robot and the stop point is where you want it. Leaving it false also keeps Cycle's AprilTag camera on `Webcam 1`.

## Camera

`Webcam 1` is the ball camera. Gate Paddle Bench opens that camera once, with the existing pollen boxes and a gate ROI on the same portal. Ball counts stay on the telemetry. Do not open a second portal on `Webcam 1`.

The hive tags are a different view. While gate indexing is off, Cycle still opens them on `Webcam 1` and does not open the gate mask. If you turn indexing on, Cycle uses `Webcam 1` for balls and the gate, and looks for the hive on `Webcam 2`. One camera cannot feed two portals. Until `Webcam 2` exists, aim stays on the fixed shot pose.

TeleOp is unchanged and does not run the gate mask.

## What you set on the bench

1. Start Gate Paddle Bench. The gate does not move during init.
2. Dpad the cyan ROI onto the paddles. Hold left bumper and dpad to resize. Moving the ROI clears labels.
3. Press start on the pad to lock the ROI to this frame size.
4. Point the ROI at the empty holder, not a paddle, and press B. That stores the measured background. Black counts only inside `BLACK_VAL_MIN` to `BLACK_VAL_MAX`, with saturation at or below `BLACK_SAT`, and at least `BLACK_CONTRAST` value-units darker than that background. A dull bright pixel is not black, and neither is a shadow that is only a little darker than the holder. Those four numbers start untuned.
5. Dashboard fields under `GateMaskDashboard` are untuned hue bands. Change them until the mask sits on the paint, press Back to apply, then capture again. Red uses both ends of the hue range.
6. Turn the gate by hand. Right bumper and left trigger choose the angle you want to call this pose. That number is your reference, not a paddle index. Press A on a clean view. Cover each third of the turn at least twice. Clipped, blended, or empty views are not stored.
7. The order line must show three different paints. If two labels look the same at different angles, indexing stays off.
8. X saves `gate_paddle_calibration.json` as version 2. A grey calibration, or a file from another ROI or frame size, will not produce an angle.
9. Right stick click commands one next paddle at `GATE_BENCH_POWER` (starts at 0.20, not a measured speed). It moves only when the current pose is already known. It stops on a lost, stale, clipped, or ambiguous view, on the timeout, or when you press the left stick. It does not hunt for a paddle it cannot name while stopped.

Match indexing uses the throat sensor for the ball. The camera only chooses the paddle. If the camera loses the paddle after a feed has started, the gate stops and the cycle does not switch to the timed pulse. The throat path is unchanged while the flag is false, including a missing `sensor_color`.

## Still needs the robot

- Lock the ROI where a full paddle is visible and an edge reads clipped or unknown, not as a confident paddle.
- Confirm black against the real holder, including shadows in the ROI, and that red and blue do not leak into each other.
- An older grey calibration file is ignored. Capture the black paddle again.
- Label the real sweep. Do not copy angles out of this file.
- See whether the low-speed stop is the leading edge or the face you want. There is no claim that it is centered.
- Check coast after the stop, and that a symmetric view with the gate already stopped stays unknown.
- Time one pocket before raising `GATE_CAMERA_INDEX_POWER` or turning on `GATE_CAMERA_INDEX_ENABLED`.
- Add `Webcam 2` and aim it at the hive before expecting tag aim and gate indexing in the same auto.

## Positional servo sweep bench

`Gate Servo Sweep` is a separate bench-only OpMode for the gate servo after it is
reprogrammed for positional control (360 degree / multi-turn). It reads the same
`"Gate"` hardware-map name as `Servo`, never as `CRServo`. Do not run the match
OpModes or `Gate Paddle Bench` while the physical Gate servo is in positional
mode; they still send continuous-rotation power.

- Start commands 0 degrees. The mapping defaults to servo position 0.5 at
  0 degrees, 360 degrees over 0.0..1.0, positive direction. Adjust
  `gate_servo_axis.json` in the hub settings for a different programmer span or
  soft limits.
- Press `Y` at the red face-on pose to make the current position the new zero.
  Press `X` to flip the direction. Both are saved to the hub.
- Dpad left/right jogs by the selected step (left/right bumper change it);
  dpad up/down jog 10 degrees. `B` captures one burst at the current pose.
- `A` runs the full range in 10 degree steps, forward then back. To collect
  denser calibration data, set Dashboard `GateServoBench.SWEEP_STEP_DEG` to
  2 before starting a new sweep. Each pose
  waits for the servo to settle, captures five frames from `Webcam 1`, and logs
  the commanded angle next to every JPEG. `Back` pauses the sweep.
- Each run writes `meta.json` and `sweep.csv` plus `pose_*.jpg` and
  `manual_*.jpg` under a timestamped `gate_sweep_*` folder beside the hub
  settings file. The CSV records signed and wrapped commanded angle, servo
  position, frame index, timestamp, and JPEG name.

### Fit and use the sweep model

Keep the camera and lighting fixed. The model uses the spatial layout of
color and edges in the 1280×720 image, including the shape of the black
paddle. It compares views along the signed command range without joining
the endpoints. It withholds estimates when the match is poor or ambiguous.

```powershell
adb pull /sdcard/FIRST/settings/gate_sweep_<timestamp> sweep
.\.venv\Scripts\python.exe -m vision.paddle_sweep sweep --optimize --output gate_sweep_model.bin
.\.venv\Scripts\python.exe vision\paddle_calibrate.py --sweep-model gate_sweep_model.bin --image sweep/pose_000_fwd_0.jpg
adb push gate_sweep_model.bin /sdcard/FIRST/settings/gate_sweep_model.bin
```

Re-init `Gate Servo Sweep` to load the model. **Camera command-equivalent**
reports which calibrated command the current image best matches. It does
not control the servo. `--optimize` searches smoothing and edge weights and
reports a comparison at separate command angles reserved before the search.
The fit command also reports errors on the reverse leg
and at held-out command angles. These measure command agreement, not shaft
angle accuracy: verify the physical span and check intermediate poses with
an independent angular reference before relying on a ±1–2° claim.

For a post-install test, collect a fresh 2° sweep with the model loaded and
score it with `python -m vision.paddle_sweep fresh-sweep --validate-model
gate_sweep_model.bin`. This scores the saved frames without refitting.

### Validating one-pocket moves with the CR servo

The learned command range is not circular if the images at its two
endpoints differ. For CR indexing, establish three physical pocket
references 120° apart (shaft marks or an encoder) and verify the view
as the gate crosses the full revolution. Reprogram and configure Gate
as a `CRServo` before using `Gate Paddle Bench`. Measure repeated stops
with an empty and loaded bay, including final position after coast.

The match gate should advance once per button press and stop at the
next calibrated pocket. Before enabling this in TeleOp or auto, verify
fresh-frame detection, loss-of-view stop, timeout, and the final shaft
angle. Use the throat sensor to verify that a ball actually left the
bay; the gate position alone does not confirm a feed.

In `BiobuzzTeleop`, Gamepad 2 D-pad Up requests the next pocket and
Down requests the previous pocket. Holding a button does not repeat
the move; pressing both cancels. If the starting pocket is unavailable,
Up/Down use the original hold-to-move control until you release the
button. If an index fails mid-move, the motor stops and the next press
offers the same manual recovery. Telemetry distinguishes manual control
from a camera-confirmed pocket stop.

For this camera, install the three 1280×720 reference PNGs as
`/sdcard/FIRST/settings/gate_pockets/pocket_1.png` through `pocket_3.png`,
in positive servo rotation order. Verify the direction and repeated
end positions before relying on the nominal 120° advance.
