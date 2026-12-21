"""Offline pollen parameter search.

Manifest JSON: {"train": [{"image": "a.png", "centers": [[x, y]]}],
                "validation": [{"image": "b.png", "centers": []}]}
Coordinates are image pixels; [] explicitly labels an empty frame. Paths are
relative to the manifest. Every visible pollen center in the configured
detector regions must be labeled. Use independent captures for validation.
Run: python vision/pollen_calibrate.py labels.json --output tuned.json
"""

import argparse
import copy
import json
import math
import random
from pathlib import Path

import cv2

try:
    from . import pollen_detect as detector
except ImportError:
    import pollen_detect as detector


def load_frames(manifest_path, config):
    path = Path(manifest_path).resolve()
    data = json.loads(path.read_text(encoding="utf-8"))
    seen = set()
    splits = []
    for split in ("train", "validation"):
        entries = data.get(split)
        if not isinstance(entries, list) or not entries:
            raise ValueError(f"{split} must be a nonempty list")
        frames = []
        for entry in entries:
            if not isinstance(entry, dict) or not isinstance(entry.get("image"), str):
                raise ValueError(f"{split}: each entry needs an image path")
            image_path = (path.parent / entry["image"]).resolve()
            if image_path in seen:
                raise ValueError(f"image repeated across manifest: {image_path}")
            seen.add(image_path)
            image = cv2.imread(str(image_path))
            if image is None:
                raise ValueError(f"cannot read image: {image_path}")
            centers = entry.get("centers")
            if not isinstance(centers, list):
                raise ValueError(f"{image_path}: centers must be a list (empty for no pollen)")
            height, width = image.shape[:2]
            rects = [detector.region_rect(config[zone], width, height)
                     for zone in ("front", "storage")]
            checked = []
            for center in centers:
                if (not isinstance(center, list) or len(center) != 2
                        or any(isinstance(v, bool) or not isinstance(v, (int, float))
                               or not math.isfinite(v) for v in center)):
                    raise ValueError(f"{image_path}: invalid center {center!r}")
                if not any(detector.point_inside(center, rect) for rect in rects):
                    raise ValueError(f"{image_path}: center {center!r} outside detector regions")
                checked.append(tuple(center))
            frames.append((image, checked))
        splits.append(frames)
    if not any(labels for _, labels in splits[0]):
        raise ValueError("train must contain at least one labeled pollen center")
    if not any(labels for _, labels in splits[1]):
        raise ValueError("validation must contain at least one labeled pollen center")
    return splits


def match_centers(labels, predictions, max_distance):
    """Minimum-cost one-to-one matching, including unmatched points.

    Hungarian assignment with dummy rows/columns; a miss and an FP each cost
    half the distance gate, so only pairs closer than the gate can be matched.
    """
    n, m = len(labels), len(predictions)
    size = n + m
    if not size:
        return []
    costs = [[0.0] * size for _ in range(size)]
    for i in range(size):
        for j in range(size):
            if i < n and j < m:
                costs[i][j] = math.dist(labels[i], predictions[j])
            elif i < n or j < m:
                costs[i][j] = max_distance / 2
    # Hungarian algorithm, 1-indexed.
    u, v = [0.0] * (size + 1), [0.0] * (size + 1)
    p, way = [0] * (size + 1), [0] * (size + 1)
    for i in range(1, size + 1):
        p[0] = i
        j0 = 0
        minimum = [float("inf")] * (size + 1)
        used = [False] * (size + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta, j1 = float("inf"), 0
            for j in range(1, size + 1):
                if not used[j]:
                    current = costs[i0 - 1][j - 1] - u[i0] - v[j]
                    if current < minimum[j]:
                        minimum[j], way[j] = current, j0
                    if minimum[j] < delta:
                        delta, j1 = minimum[j], j
            for j in range(size + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minimum[j] -= delta
            j0 = j1
            if not p[j0]:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if not j0:
                break
    return [costs[p[j] - 1][j - 1] for j in range(1, size + 1)
            if p[j] <= n and j <= m and costs[p[j] - 1][j - 1] < max_distance]


def evaluate(frames, config, gate_fraction):
    errors, normalized_errors = [], []
    missed = false_positive = total_labels = 0
    for image, labels in frames:
        result = detector.detect(image, config)
        predictions = [ball["center"] for zone in ("front", "storage")
                       for ball in result[zone]["balls"]]
        height, width = image.shape[:2]
        diagonal = math.hypot(width, height)
        distances = match_centers(labels, predictions, gate_fraction * diagonal)
        errors.extend(distances)
        normalized_errors.extend(distance / diagonal for distance in distances)
        missed += len(labels) - len(distances)
        false_positive += len(predictions) - len(distances)
        total_labels += len(labels)
    # Each miss/FP costs one gate; distance is normalized for mixed resolutions.
    loss = (sum(normalized_errors) + gate_fraction * (missed + false_positive)) / len(frames)
    return {"frames": len(frames), "labels": total_labels, "matched": len(errors),
            "missed": missed, "false_positives": false_positive,
            "mean_center_error_px": sum(errors) / len(errors) if errors else None,
            "mean_center_error_fraction_of_diagonal": (
                sum(normalized_errors) / len(normalized_errors) if errors else None),
            "loss_per_frame": loss}


def optimize(frames, base, iterations, seed, gate):
    rng = random.Random(seed)
    best = copy.deepcopy(base)
    best_score = evaluate(frames, best, gate)["loss_per_frame"]
    # Coordinate mutations, with occasional restarts at the starting config.
    # All candidates use the exact production detector and fixed regions.
    for iteration in range(iterations):
        candidate = copy.deepcopy(base if iteration % 20 == 19 else best)
        for _ in range(rng.choice((1, 1, 2, 3))):
            parameter = rng.randrange(10)
            if parameter < 6:
                key = "hsv_low" if parameter < 3 else "hsv_high"
                channel = parameter % 3
                limit = 179 if channel == 0 else 255
                candidate[key][channel] = max(0, min(limit,
                    int(candidate[key][channel]) + rng.choice((-40, -20, -10, -5, 5, 10, 20, 40))))
                low, high = detector.ordered_hsv(candidate["hsv_low"], candidate["hsv_high"])
                candidate["hsv_low"], candidate["hsv_high"] = low, high
            elif parameter == 6:
                candidate["blur_size"] = rng.choice((0, 3, 5, 7, 9, 13))
            elif parameter == 7:
                candidate["close_size"] = rng.choice((0, 3, 5, 9, 13, 17, 21, 25, 31))
            elif parameter == 8:
                candidate["min_area_fraction"] = max(0.000001, min(1.0,
                    candidate["min_area_fraction"] * rng.choice((0.4, 0.7, 1.4, 2.0))))
            else:
                candidate["min_circularity"] = max(0.0, min(1.0,
                    candidate["min_circularity"] + rng.choice((-0.2, -0.1, -0.05, 0.05, 0.1, 0.2))))
        score = evaluate(frames, candidate, gate)["loss_per_frame"]
        if score < best_score:
            best, best_score = candidate, score
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("manifest")
    parser.add_argument("--output", required=True, help="output shared detector JSON")
    parser.add_argument("--config", help="starting shared config (default: robot asset)")
    parser.add_argument("--iterations", type=int, default=200)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--gate", type=float, default=0.05,
                        help="maximum match distance as fraction of frame diagonal (default: 0.05)")
    args = parser.parse_args()
    if args.iterations < 0 or not math.isfinite(args.gate) or args.gate <= 0:
        parser.error("iterations must be nonnegative and gate must be finite and positive")
    try:
        base = detector.load_config(args.config)
        train, validation = load_frames(args.manifest, base)
        best = optimize(train, base, args.iterations, args.seed, args.gate)
        report = {"gate_fraction_of_diagonal": args.gate,
                   "training": evaluate(train, best, args.gate),
                   "baseline_validation": evaluate(validation, base, args.gate),
                   "validation": evaluate(validation, best, args.gate)}
        detector.save_config(args.output, best)
        print(json.dumps(report, indent=2))
        print(f"Saved shared config: {args.output}")
    except (OSError, ValueError, TypeError) as exc:
        parser.exit(2, f"error: {exc}\n")


if __name__ == "__main__":
    main()
