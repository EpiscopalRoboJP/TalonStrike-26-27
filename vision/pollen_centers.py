"""Learn a center score from labeled pollen images and export it for the robot bench."""

import argparse
import json
from pathlib import Path
import struct

import cv2
import numpy as np

from .pollen_calibrate import load_frames, match_centers
from .pollen_detect import load_config

WIDTH, HEIGHT = 160, 90
SCALES = ((2, 5), (5, 9))  # blur sigma, sample spacing in thumbnail pixels
CHANNELS = 7
COEFFICIENTS = CHANNELS * len(SCALES) * 25 + 1
YY, XX = np.mgrid[:HEIGHT, :WIDTH]
BAY = (XX >= 25) & (XX < 145) & (YY >= 3)
PEAK_WINDOW = np.ones((13, 13), np.uint8)
MODEL_NAME = "pollen_centers.bin"


def feature_planes(frame):
    if frame.shape != (720, 1280, 3):
        raise ValueError("pollen center model requires 1280x720 BGR frames")
    blue, green, red = cv2.resize(frame, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA
                                 ).transpose(2, 0, 1).astype(np.float32) / 255
    brightness = (red + green) / 2
    yellow = np.clip((np.minimum(red, green) - blue) * 8, 0, 1)
    yellow *= np.clip(1 - abs(red - green) * 6, 0, 1)
    return (yellow, yellow * np.clip((brightness - .35) * 3, 0, 1),
            yellow * np.clip((.85 - brightness) * 3, 0, 1),
            np.clip((brightness - .65) * 3, 0, 1), brightness,
            np.clip((red - green) * 4, 0, 1), np.clip((blue - red) * 4, 0, 1))


def smoothed_planes(frame):
    for plane in feature_planes(frame):
        for sigma, spacing in SCALES:
            yield cv2.GaussianBlur(plane, (0, 0), sigma), spacing


def fit(frames):
    rows = BAY & ((XX + YY) % 2 == 0)
    xs, ys = XX[rows], YY[rows]
    design, targets = [], []
    for frame, centers in frames:
        samples = []
        for plane, spacing in smoothed_planes(frame):
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    samples.append(plane[np.clip(ys + dy * spacing, 0, HEIGHT - 1),
                                         np.clip(xs + dx * spacing, 0, WIDTH - 1)])
        samples.append(np.ones_like(xs, dtype=np.float32))
        target = np.zeros_like(xs, dtype=np.float32)
        for x, y in centers:
            distance_squared = (xs - x / 8) ** 2 + (ys - y / 8) ** 2
            target = np.maximum(target, np.exp(-distance_squared / 18).astype(np.float32))
        # Centers are sparse; increase their contribution relative to the background.
        weight = np.sqrt(1 + 6 * target)
        design.append(np.stack(samples, axis=1) * weight[:, None])
        targets.append(target * weight)
    design = np.concatenate(design)
    targets = np.concatenate(targets)
    gram = design.T @ design
    gram.flat[::COEFFICIENTS + 1] += .02  # regularize the overlapping samples
    return np.linalg.solve(gram, design.T @ targets).astype(np.float32)


class CenterModel:
    def __init__(self, weights, threshold=.38):
        self.weights = np.asarray(weights, dtype=np.float32)
        self.threshold = float(np.float32(threshold))
        if (self.weights.shape != (COEFFICIENTS,) or not np.isfinite(self.weights).all()
                or not 0 < self.threshold < 1):
            raise ValueError("invalid pollen center model")
        self.kernels = []
        for index, block in enumerate(self.weights[:-1].reshape(-1, 5, 5)):
            spacing = SCALES[index % len(SCALES)][1]
            kernel = np.zeros((4 * spacing + 1,) * 2, dtype=np.float32)
            kernel[::spacing, ::spacing] = block
            self.kernels.append(kernel)

    def save(self, path):
        Path(path).write_bytes(struct.pack(">4sf", b"PCM1", self.threshold)
                               + self.weights.astype(">f4").tobytes())

    @classmethod
    def load(cls, path):
        data = Path(path).read_bytes()
        if len(data) != 8 + COEFFICIENTS * 4 or data[:4] != b"PCM1":
            raise ValueError("invalid pollen center model file")
        return cls(np.frombuffer(data, dtype=">f4", offset=8), struct.unpack_from(">f", data, 4)[0])

    def predict(self, frame):
        scores = np.full((HEIGHT, WIDTH), self.weights[-1], dtype=np.float32)
        for (plane, _), kernel in zip(smoothed_planes(frame), self.kernels):
            scores += cv2.filter2D(plane, -1, kernel, borderType=cv2.BORDER_REPLICATE)
        peaks = BAY & (scores >= self.threshold) & (scores == cv2.dilate(scores, PEAK_WINDOW))
        return [(float(x * 8), float(y * 8)) for y, x in zip(*np.nonzero(peaks))]


def evaluate(model, frames, tolerance):
    errors, missed, false_positives = [], 0, 0
    for frame, labels in frames:
        detections = model.predict(frame)
        matched = match_centers(labels, detections, tolerance)
        errors.extend(matched)
        missed += len(labels) - len(matched)
        false_positives += len(detections) - len(matched)
    return {"frames": len(frames), "matched": len(errors), "missed": missed,
            "false_positives": false_positives,
            "mean_center_error_px": float(np.mean(errors)) if errors else None}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("labels", nargs="?", help="Manifest used by vision.pollen_calibrate")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--output", help="Fit on the train split and export a model")
    mode.add_argument("--model", help="Evaluate a saved model without refitting")
    parser.add_argument("--image", help="Print centers for one image using --model")
    parser.add_argument("--config", help="Shared JSON rectangles for checking manifest labels")
    parser.add_argument("--tolerance", type=float, default=58.74, help="Matching radius in pixels")
    args = parser.parse_args()
    if not 0 < args.tolerance < 1280:
        parser.error("--tolerance must be positive and smaller than the frame width")
    cv2.setNumThreads(1)
    if args.image:
        if args.labels or not args.model:
            parser.error("--image requires --model and takes the place of a manifest")
        frame = cv2.imread(args.image)
        if frame is None:
            parser.error(f"cannot read image: {args.image}")
        print(json.dumps(CenterModel.load(args.model).predict(frame)))
        return
    if not args.labels:
        parser.error("a manifest is required for training or evaluation")
    train, validation = load_frames(args.labels, load_config(args.config))
    model = CenterModel(fit(train)) if args.output else CenterModel.load(args.model)
    if args.output:
        model.save(args.output)
    for split, frames in (("train", train), ("validation", validation)):
        print(split, json.dumps(evaluate(model, frames, args.tolerance)))


if __name__ == "__main__":
    main()
