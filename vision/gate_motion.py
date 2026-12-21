"""Measure CR rotation periods and stop delay from Gate Motion Test recordings."""
import argparse
from pathlib import Path

import cv2
import numpy as np

from .gate_pockets import extract, match


def analyze(folder, directory):
    refs = [extract(cv2.imread(str(directory / f"pocket_{i}.png"))) for i in (1, 2, 3)]
    times, features, matches = [], [], []
    frame = np.zeros((720, 1280, 3), np.uint8)
    for file in sorted(folder.glob("frame_*.jpg")):
        frame[:500, 500:728] = cv2.imread(str(file))
        times.append(int(file.stem.split("_")[-1]) / 1e9)
        features.append(cv2.resize(frame[:500, 500:728], (4, 64), interpolation=cv2.INTER_AREA))
        matches.append(match(frame, refs))
    times = np.array(times)
    data = np.array(features, np.float32).reshape(len(times), -1)
    print(len(times), "frames; median interval (ms)", round(np.median(np.diff(times))*1000, 1))
    commands = np.loadtxt(folder / "commands.txt", ndmin=2)
    for (start, power), (end, _) in zip(commands, commands[1:]):
        if power == 0:
            continue
        start, end = start / 1e9, end / 1e9
        moving = np.flatnonzero((times > start + .35) & (times < end - .1))
        print("power", power, "duration", round(end-start, 2))
        if len(moving) < 10:
            continue
        for i in moving:
            pocket, closest, error, offset = matches[i]
            if pocket or (offset is not None and abs(offset) <= 6 and error < .16):
                print(i, round(times[i]-start, 3), pocket, closest, round(error, 3), offset)
        # Compare each image with later frames in the same constant-power segment.
        repeats = []
        for i in moving:
            later = moving[times[moving] > times[i] + 1.5]
            if not len(later):
                break
            errors = np.mean((data[later] - data[i])**2, axis=1)**.5
            if errors.min() < 10:
                repeats.append(times[later[errors.argmin()]] - times[i])
        if repeats:
            print("repeat times (s)", np.round(np.percentile(repeats, [10, 50, 90]), 3))
        stopped = np.flatnonzero((times > end + .5) & (times < end + 1))
        near = np.flatnonzero(abs(times-end) < .35)
        if len(stopped) and len(near):
            diff = np.mean((data[near] - data[stopped].mean(axis=0))**2, axis=1)**.5
            print("ms from release, RMS to settled frame",
                  list(zip(np.round((times[near]-end)*1000).astype(int).tolist(), diff.round(1).tolist())))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("references", type=Path)
    args = parser.parse_args()
    analyze(args.folder, args.references)
