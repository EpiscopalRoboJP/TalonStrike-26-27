"""Fit a periodic visual phase from a driver-held, constant-power CR rotation."""
from pathlib import Path
import argparse
import struct

import cv2
import numpy as np


def feature(strip):
    b, g, r = cv2.split(cv2.resize(strip, (1, 100), interpolation=cv2.INTER_AREA)
                        .astype(np.float32) / 255)
    light = (r + g + b) / 3
    return np.concatenate([r-g, b-r, light * .6]).flatten()


def predict(samples, query):
    errors = np.mean((samples-query)**2, axis=1)
    i = int(errors.argmin())
    residual = float(np.sqrt(errors[i]))
    if residual > .055 or np.sqrt(np.roll(errors, -i)[9:172].min()) < residual + .008:
        return float("nan"), residual
    left, right = errors[i-1], errors[(i+1) % len(errors)]
    offset = .5 * (left-right) / max(1e-10, left+right-2*errors[i])
    return float(((i+offset)*360/len(errors)) % 360), residual


def fit(folder, output):
    files = sorted(folder.glob("frame_*.jpg"))
    times = np.array([int(f.stem.split("_")[-1]) / 1e9 for f in files])
    data = np.stack([feature(cv2.imread(str(f))) for f in files])
    commands = np.loadtxt(folder / "commands.txt")
    templates = []
    tests = []
    # Black reference crossings measured in gate_motion_1797874448979.
    if folder.name != "gate_motion_1797874448979":
        raise ValueError("Measure the rotation periods and black crossings for this session first")
    for command, period, black in [(0, 4.96, 4.885), (2, -5.192, 5.49)]:
        start = commands[command, 0]/1e9
        elapsed = times-start
        phase = (240 + (elapsed-black)*360/period) % 360
        train = (elapsed >= .35) & (elapsed < .35+abs(period))
        test = (elapsed >= .45+abs(period)) & (times < commands[command+1, 0]/1e9-.05)
        order = np.argsort(phase[train])
        values = data[train][order]
        angles = phase[train][order]
        if len(order) < 80 or np.diff(np.r_[angles, angles[0]+360]).max() > 10:
            raise ValueError("Incomplete or undersampled revolution")
        templates.append(np.stack([np.interp(np.arange(0, 360, 2), angles, v, period=360)
                                   for v in values.T], axis=1))
        tests.extend(zip(data[test], phase[test]))
    samples = np.mean(templates, axis=0).astype(np.float32)
    errors = []
    for vector, actual in tests:
        angle, residual = predict(samples, vector)
        errors.append([abs((angle-actual+180) % 360-180), residual])
    print("later frames", len(errors), "rejected", np.isnan(np.array(errors)[:, 0]).sum(),
          "median/p90/max phase error and residual", np.nanpercentile(errors, [50, 90, 100], axis=0))
    for i in (162, 201, 244, 293, 331, 369, 467, 510, 557, 599, 642, 688):
        print(i, predict(samples, data[i]))
    if output:
        Path(output).write_bytes(struct.pack(">4s", b"GPH1") + samples.astype(">f4").tobytes())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--output")
    args = parser.parse_args()
    fit(args.folder, args.output)
