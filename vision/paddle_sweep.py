"""Fit and evaluate the fixed-camera gate model from a Gate Servo Sweep CSV."""

import argparse
from collections import defaultdict
import csv
from pathlib import Path
import struct

import cv2
import numpy as np


MODEL_NAME = "gate_sweep_model.bin"
MAGIC = b"GSM2"
LEGACY_MAGIC = b"GSM1"
FEATURE_COUNT = 48 * 40 * 3
MAX_RMS = 0.07
MIN_SEPARATION = 0.10
DEFAULT_PARAMETERS = (2.0, 3.0)


def thumbnail(frame):
    if frame.shape != (720, 1280, 3):
        raise ValueError("sweep model requires a 1280x720 BGR frame")
    return cv2.resize(frame[:480, 320:896], (48, 40), interpolation=cv2.INTER_AREA)


def features(image, blur, detail_weight):
    image = image.astype(np.float32) / 255
    if blur > 0:
        image = cv2.GaussianBlur(image, (0, 0), blur)
    blue, green, red = image.transpose(2, 0, 1)
    gray = (red + green + blue) / 3
    detail = gray - cv2.GaussianBlur(gray, (0, 0), 4)
    return np.stack((red - green, blue - red, detail_weight * detail)).ravel()


class SweepModel:
    def __init__(self, angles, templates, parameters=DEFAULT_PARAMETERS):
        self.parameters = parameters
        self.angles = np.asarray(angles, dtype=np.float32)
        self.templates = np.asarray(templates, dtype=np.float32)
        blur, weight = parameters
        if (not (0 <= blur <= 4 and 0 < weight <= 4)
                or not 2 <= len(self.angles) <= 1000
                or self.templates.shape != (len(self.angles), FEATURE_COUNT)
                or not np.all(np.diff(self.angles) > 0)
                or not np.isfinite(self.angles).all()
                or not np.isfinite(self.templates).all()):
            raise ValueError("invalid gate sweep model")
        self.deltas = np.diff(self.templates, axis=0)
        self.norms = np.sum(self.deltas * self.deltas, axis=1)
        if np.any(self.norms <= 1e-9):
            raise ValueError("adjacent commands have identical camera templates")

    @classmethod
    def load(cls, path):
        data = Path(path).read_bytes()
        if len(data) < 8 or data[:4] not in (MAGIC, LEGACY_MAGIC):
            raise ValueError("invalid gate sweep model header")
        count, = struct.unpack_from(">I", data, 4)
        header_size = 16 if data[:4] == MAGIC else 8
        if not 2 <= count <= 1000 or len(data) != header_size + count * (FEATURE_COUNT + 1) * 4:
            raise ValueError("invalid gate sweep model size")
        parameters = struct.unpack_from(">ff", data, 8) if header_size == 16 else DEFAULT_PARAMETERS
        poses = np.frombuffer(data, dtype=">f4", offset=header_size).reshape(count, FEATURE_COUNT + 1)
        return cls(poses[:, 0], poses[:, 1:], parameters)

    def save(self, path):
        poses = np.column_stack((self.angles, self.templates))
        Path(path).write_bytes(MAGIC + struct.pack(">Iff", len(poses), *self.parameters)
                               + poses.astype(">f4").tobytes())

    def match(self, feature):
        offsets = feature - self.templates[:-1]
        fraction = np.clip(np.sum(offsets * self.deltas, axis=1) / self.norms, 0, 1)
        residual = offsets - fraction[:, None] * self.deltas
        scores = np.mean(residual * residual, axis=1)
        candidates = self.angles[:-1] + fraction * np.diff(self.angles)
        best = scores.argmin()
        angle = float(candidates[best])
        other = scores[np.abs(candidates - angle) > 20]
        separation = 1 - float(scores[best]) / max(float(other.min()), 1e-12) if other.size else 1.0
        return angle, float(np.sqrt(scores[best])), separation

    def estimate(self, frame):
        angle, rms, separation = self.match(features(thumbnail(frame), *self.parameters))
        return angle if rms <= MAX_RMS and separation >= MIN_SEPARATION else None


def fit(poses, parameters):
    grouped = defaultdict(list)
    for (_, angle), burst in poses.items():
        grouped[angle].append(np.median(burst, axis=0))
    angles = sorted(grouped)
    return SweepModel(angles, [np.mean(grouped[angle], axis=0) for angle in angles], parameters)


def errors_for(model, poses):
    errors = []
    for (_, target), burst in poses.items():
        for feature in burst:
            angle, rms, separation = model.match(feature)
            if rms > MAX_RMS or separation < MIN_SEPARATION:
                errors.append(float("inf"))
            else:
                errors.append(abs(angle - target))
    return np.asarray(errors)


def report(name, errors):
    accepted = errors[np.isfinite(errors)]
    rejected = len(errors) - len(accepted)
    if len(accepted):
        median, p95, worst = np.percentile(accepted, [50, 95, 100])
        within = np.count_nonzero(errors <= 2)
        print(f"{name}: median {median:.2f}°, p95 {p95:.2f}°, max {worst:.2f}°;"
              f" within 2°: {within}/{len(errors)}, rejected {rejected}/{len(errors)}")
    else:
        print(f"{name}: rejected {rejected}/{len(errors)}")


def extract(poses, parameters):
    return {key: [features(image, *parameters) for image in burst] for key, burst in poses.items()}


def select(poses, angles, leg=None):
    return {key: burst for key, burst in poses.items()
            if key[1] in angles and (leg is None or key[0] == leg)}


def optimize(images):
    angles = sorted(angle for leg, angle in images if leg == "fwd")
    if len(angles) < 12:
        raise ValueError("optimization needs at least 12 forward command angles")
    # Reserve complete angles (both legs) before searching. Never optimize on test frames.
    reserved = set(angles[3:-1:5])
    tuning = [angle for angle in angles if angle not in reserved]
    search_images = select(images, set(tuning))
    candidates = [DEFAULT_PARAMETERS] + [
        (blur, weight) for blur in (0, 1, 2, 3) for weight in (0.25, 0.75, 1.5, 3.0)
        if (blur, weight) != DEFAULT_PARAMETERS
    ]
    best = None
    for parameters in candidates:
        poses = extract(search_images, parameters)
        errors = []
        for offset in range(3):
            omitted = set(tuning[1:-1][offset::3])
            train = select(poses, set(tuning) - omitted, "fwd")
            validation = select(poses, omitted, "rev")
            if not validation:
                raise ValueError("optimization needs a reverse sweep with matching command angles")
            errors.extend(errors_for(fit(train, parameters), validation))
        errors = np.asarray(errors)
        # Rejections count as misses; capped error breaks ties without one outlier dominating.
        score = (np.count_nonzero(errors > 2), np.minimum(errors, 10).mean())
        if best is None or score < best[0]:
            best = score, parameters

    parameters = best[1]
    print(f"Selected blur={parameters[0]:g}, edge weight={parameters[1]:g}")
    for name, setting in (("Default", DEFAULT_PARAMETERS), ("Optimized", parameters)):
        train = extract(search_images, setting)
        test = extract(select(images, reserved, "rev"), setting)
        report(f"{name}, independent held-out command angles",
               errors_for(fit(select(train, set(tuning), "fwd"), setting), test))
    return parameters


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sweep", type=Path, help="directory containing sweep.csv and the JPEGs")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--output", type=Path, help="Fit and save a model.")
    mode.add_argument("--validate-model", type=Path, help="Score a new sweep with an existing model.")
    parser.add_argument("--optimize", action="store_true", help="Search feature parameters by held-out pose.")
    args = parser.parse_args()
    if args.optimize and args.validate_model:
        parser.error("--optimize requires --output")
    poses = defaultdict(list)
    with (args.sweep / "sweep.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if row["leg"] not in ("fwd", "rev"):
                continue
            frame = cv2.imread(str(args.sweep / row["frame_file"]))
            if frame is None:
                raise ValueError(f"unreadable sweep frame: {row['frame_file']}")
            poses[row["leg"], float(row["pose_angle_signed_deg"])].append(thumbnail(frame))
    print("Errors are relative to servo commands, in commanded degrees.")
    if args.validate_model:
        model = SweepModel.load(args.validate_model)
        poses = extract(poses, model.parameters)
        for leg in ("fwd", "rev"):
            leg_poses = {key: burst for key, burst in poses.items() if key[0] == leg}
            if leg_poses:
                report(f"Validation sweep, {leg}", errors_for(model, leg_poses))
        return
    parameters = optimize(poses) if args.optimize else DEFAULT_PARAMETERS
    poses = extract(poses, parameters)
    forward = {key: value for key, value in poses.items() if key[0] == "fwd"}
    reverse = {key: value for key, value in poses.items() if key[0] == "rev"}
    if len(forward) >= 5 and reverse:
        report("Reverse frames, fit on forward leg", errors_for(fit(forward, parameters), reverse))
        angles = sorted(key[1] for key in forward)
        for parity in (0, 1):
            training_angles = set(angles[parity::2])
            training = {key: value for key, value in forward.items() if key[1] in training_angles}
            test = {key: value for key, value in reverse.items()
                    if key[1] not in training_angles
                    and min(training_angles) < key[1] < max(training_angles)}
            report(f"Reverse frames at withheld angles (split {parity + 1})",
                   errors_for(fit(training, parameters), test))
    fit(poses, parameters).save(args.output)
    print(f"Saved {args.output}")


if __name__ == "__main__":
    main()
