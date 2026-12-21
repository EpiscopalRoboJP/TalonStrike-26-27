"""Replay 1280x720 BGR captures with the same pocket checks as GatePocketVision."""
import argparse
from pathlib import Path

import cv2
import numpy as np


def extract(frame):
    if frame is None or frame.shape != (720, 1280, 3):
        raise ValueError("expected a 1280x720 BGR image")
    rows = frame[340:490, 500:728].mean(axis=1, dtype=np.float32)
    strength = np.linalg.norm(rows[6:] - rows[:-6], axis=1)
    edge = 343 + int(strength.argmax()) if strength.max() > 60 else None
    small = cv2.resize(frame[80:462, 500:728], (24, 40), interpolation=cv2.INTER_AREA)
    b, g, r = cv2.split(cv2.GaussianBlur(small.astype(np.float32) / 255, (0, 0), 1))
    light = (r + g + b) / 3
    profile = frame[124:200, 500:728].mean(axis=(1, 2))
    rise = profile[6:] - profile[:-6]
    seam = 127 + int(rise.argmax()) if rise.max() > 15 else None
    return np.stack([r - g, b - r, light - cv2.GaussianBlur(light, (0, 0), 4)]), edge, seam


def match(frame, references):
    feature, edge, seam = extract(frame)
    errors = [float(np.sqrt(np.mean((feature - ref)**2))) for ref, _, _ in references]
    first, second, _ = sorted(range(3), key=errors.__getitem__)
    offset = None if edge is None else edge - references[first][1]
    ref_seam = references[first][2]
    aligned = ref_seam is None or (seam is not None and abs(seam - ref_seam) <= 4)
    red = (first == 0 and offset is not None and abs(offset) <= 5 and errors[first] <= .14
           and feature[0, :10].mean() > .35 and references[0][0][0, :10].mean() > .35)
    confirmed = (aligned and (errors[first] <= .080 or red) and errors[second] - errors[first] >= .055
                 and offset is not None and abs(offset) <= 8)
    return first + 1 if confirmed else None, first + 1, errors[first], offset


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("images", nargs="+")
    args = parser.parse_args()
    refs = [extract(cv2.imread(str(args.directory / f"pocket_{i}.png"))) for i in (1, 2, 3)]
    for i, (feature, edge, _) in enumerate(refs):
        if edge is None or any(np.sqrt(np.mean((feature - other)**2)) < .16
                               for other, _, _ in refs[:i]):
            parser.error("missing paddle edge or indistinguishable references")
    print("image pocket closest error edge_offset_px")
    for path in args.images:
        print(path, *match(cv2.imread(path), refs))
