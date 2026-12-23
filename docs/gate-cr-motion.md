# CR gate calibration

In `BiobuzzTeleop`, GP2 Up advances through 0°, 120°, 240°, 0° and
Down reverses that sequence. Within 10° of a stop, a tap targets the
adjacent stop. Elsewhere it targets the first stop in the requested
direction. No Init toggle is needed. Check that the
angle is available before tapping Up or Down. Both buttons cancel. If the
initial estimate is unavailable, hold to jog and release to stop.
After tracking loss, timeout or a gross miss over 10°, the next press
is also manual. A smaller measured miss outside ±2° is reported, and
the next tap uses the current angle.

The gate cruises at 0.28 power and switches to the measured 0.16
approach power for the last 45°. A short move uses approach power only.

For Webcam 1, keep the original red, black and blue reference PNGs in
`/sdcard/FIRST/settings/gate_pockets/` alongside `gate_phase.bin`.
The numbers are image IDs: positive rotation visits 1, 3, 2.
Phase increases with positive power. Black is assigned 240°, blue is
near 120°, and red wraps through 0°. The original red image is offset
from the evenly spaced phase grid. Targets stay fixed across moves.
The model assumes roughly uniform rotation
during calibration. Verify shaft movement independently.

## Capture

Secure the robot with the bay empty and clear the mechanism. In
`Gate Motion Test`, Start, wait for frames, hold GP2 Up for 10–12 s,
release for 2 s, repeat with Down, release and wait 2 s before Stop.
Release immediately on any jam. The driver must hold each direction;
the test cuts power after 12 s. Pull the `gate_motion_*` folder from
`/sdcard/FIRST/settings`. From `adb logcat -d -s GateMotion:I`, save
the last two fields of each line for this session as `commands.txt`
in that folder: monotonic nanoseconds and signed power.

Run `python -m vision.gate_motion SESSION REFERENCES` for repeat times
and the image change after release. `python -m vision.gate_phase SESSION
--output gate_phase.bin` reproduces the December 21 calibration using
the measured periods and black crossing times in that script.
Recalibrate after changing camera position, servo, gearing or paint.

The [autonomous feeder](biobuzz-auto.md) uses the same phase model and
camera calibration. It advances one pocket at a time when phase is available
and uses bounded forward bursts if it loses the camera. A motion fault still
stops the gate and sends auto to park.
