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


DUPLICATE_RMS = .005


def _repeated(samples, index):
    """Return whether another calibration angle has the same profile."""
    difference = np.mean((samples - samples[index])**2, axis=1)
    difference[index] = np.inf
    return bool(difference.min() < DUPLICATE_RMS**2)


def predict(samples, query):
    errors = np.mean((samples-query)**2, axis=1)
    i = int(errors.argmin())
    residual = float(np.sqrt(errors[i]))
    if residual > .055 or np.sqrt(np.roll(errors, -i)[9:172].min()) < residual + .008:
        return recover(samples, query), residual
    if _repeated(samples, i):
        return float("nan"), residual
    left, right = errors[i-1], errors[(i+1) % len(errors)]
    offset = .5 * (left-right) / max(1e-10, left+right-2*errors[i])
    return float(((i+offset)*360/len(errors)) % 360), residual


def _blue_profiles(blue_red):
    # Yellow/orange has R above B. Its strength must not contribute to the
    # blade profile or move the edge when a ball is below the blade.
    chroma = np.maximum(blue_red, 0)

    # Locate the bottom of a sustained color band, ignoring the first five rows.
    # A three-row mean on each side tolerates a slightly blurred boundary.
    rows = np.arange(chroma.shape[1])
    boundaries = rows[15:-7]
    before = sum(chroma[:, boundaries - step] for step in (1, 2, 3)) / 3
    after = sum(chroma[:, boundaries + step] for step in (0, 1, 2)) / 3
    fall = before - after
    peak = fall.argmax(axis=1)
    edge = boundaries[peak]
    profiles = np.arange(len(chroma))
    left = fall[profiles, np.maximum(peak - 1, 0)]
    right = fall[profiles, np.minimum(peak + 1, len(boundaries) - 1)]
    strength = fall[profiles, peak]
    offset = .5 * (right - left) / np.maximum(1e-6, 2 * strength - left - right)

    interior = edge[:, None] - np.arange(5, 11)
    exterior = edge[:, None] + np.arange(2, 7)
    scale = chroma[profiles[:, None], interior].mean(axis=1)
    body = (rows >= 5) & (rows < edge[:, None] - 4)
    coverage = (body & (chroma >= .45 * scale[:, None])).sum(axis=1) / body.sum(axis=1)
    visible = ((peak > 0) & (peak < len(boundaries) - 1)
               & (scale >= .14) & (strength >= np.maximum(.10, .45 * scale))
               & (chroma[profiles[:, None], exterior].mean(axis=1) <= .25 * scale)
               & (coverage >= .75))
    return chroma / np.maximum(scale[:, None], .14), edge + offset, visible, interior, scale


def recover(samples, query) -> float:
    """Estimate phase from a distinctive blue blade edge, or return NaN."""
    red_green, blue_red, _ = np.split(query, 3)
    profile, edge, visible, interior, scale = _blue_profiles(blue_red[None, :])
    green_red = -red_green[interior[0]].mean()
    # Require B > G > R with room between both pairs. Clipped or weakly
    # tinted surfaces can otherwise produce an apparently sharp blue edge.
    if not visible[0] or scale[0] < .35 or not .25 * scale[0] <= green_red <= .75 * scale[0]:
        return float("nan")
    _, sample_blue_red, _ = np.split(samples, 3, axis=1)
    profiles, edges, valid, _, _ = _blue_profiles(sample_blue_red)
    edge_error = abs(edges - edge[0])
    rows = np.arange(profile.shape[-1])
    body = (rows >= 5) & (rows < np.minimum(edges, edge[0])[:, None] - 4)
    difference = profiles - profile[0]
    shape_error = np.sqrt(np.sum(body * difference**2, axis=1) / body.sum(axis=1))
    # Require both an edge within one profile row and a close normalized shape.
    scores = np.where(valid, np.maximum(edge_error, shape_error / .10), np.inf)
    best = int(scores.argmin())
    degrees = np.arange(len(samples)) * (360 / len(samples))
    distance = abs((degrees - degrees[best] + 180) % 360 - 180)
    if (scores[best] > 1 or np.any(scores[distance >= 6] < scores[best] + .25)
            or _repeated(samples, best)):
        return float("nan")
    return float(degrees[best])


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
