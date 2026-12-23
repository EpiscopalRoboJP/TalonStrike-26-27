# Gate angle recovery under changing illumination

Keep the calibrated phase estimate when it passes its existing checks.
If it fails, compare the shape of the visible paddle against the same
rotation samples. Exclude yellow ball regions, compensate for changes in
brightness and color strength, and require a distinctive edge and a
unique match. Return unknown on weak evidence. Leave the manual fallback,
fixed targets, speed, pollen pipeline and Auto controls unchanged.

## Approaches

The selected fallback reuses the captured rotations across lighting
changes. A new sweep would cover one lighting condition and require
motion. Raising the original error limit alone risks false angles.

## Checks

Keep Java and Python scoring consistent. Replay the failed preview,
saved rotations and ambiguous, obscured and altered-light examples.
The preview has no independent angle label. Report its estimate as
unverified. Use only stationary camera checks on the robot.
