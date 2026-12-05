# Gate paddle camera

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
