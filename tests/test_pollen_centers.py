"""Learned pollen center model format and scoring tests. No camera required."""

import math
import struct
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from vision import pollen_centers as centers

YELLOW = (0, 255, 255)
FRAME_WIDTH = 1280
FRAME_HEIGHT = 720
MATCH_TOLERANCE_PX = 58.74


class PollenCentersTest(unittest.TestCase):
    def test_pcm1_layout_and_round_trip(self):
        self.assertEqual(centers.COEFFICIENTS, 7 * 2 * 25 + 1)
        weights = (np.arange(centers.COEFFICIENTS, dtype=np.float32) - 100.0) / 1000.0
        model = centers.CenterModel(weights, threshold=0.42)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "model.bin"
            model.save(path)
            raw = path.read_bytes()
            self.assertEqual(raw[:4], b"PCM1")
            self.assertEqual(len(raw), 8 + centers.COEFFICIENTS * 4)
            self.assertEqual(struct.unpack_from(">f", raw, 4)[0], float(np.float32(0.42)))
            loaded = centers.CenterModel.load(path)
        self.assertTrue(np.array_equal(loaded.weights, weights))
        self.assertEqual(loaded.threshold, float(np.float32(0.42)))

    def test_invalid_pcm1_files_are_rejected(self):
        good = struct.pack(">4sf", b"PCM1", 0.4) + bytes(centers.COEFFICIENTS * 4)
        bad_samples = [
            b"PCMX" + good[4:],
            good[:-4],
            good + b"\x00\x00\x00\x00",
            struct.pack(">4sf", b"PCM1", 0.0) + bytes(centers.COEFFICIENTS * 4),
            struct.pack(">4sf", b"PCM1", 1.0) + bytes(centers.COEFFICIENTS * 4),
            struct.pack(">4sf", b"PCM1", 0.4)
            + struct.pack(">f", float("nan")) + bytes((centers.COEFFICIENTS - 1) * 4),
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.bin"
            for raw in bad_samples:
                path.write_bytes(raw)
                with self.assertRaises(ValueError):
                    centers.CenterModel.load(path)

    def test_model_finds_visible_pollen_and_ignores_empty_frame(self):
        frame = np.zeros((FRAME_HEIGHT, FRAME_WIDTH, 3), dtype=np.uint8)
        target = (640, 420)
        cv2.circle(frame, target, 46, YELLOW, -1, lineType=cv2.LINE_8)
        weights = centers.fit([(frame, [target])])
        model = centers.CenterModel(weights, threshold=0.38)
        found = model.predict(frame)
        self.assertEqual(len(found), 1)
        self.assertLess(math.dist(found[0], target), 32.0)
        self.assertEqual(model.predict(np.zeros_like(frame)), [])
        report = centers.evaluate(model, [(frame, [target])], MATCH_TOLERANCE_PX)
        self.assertEqual(report["matched"], 1)
        self.assertEqual(report["missed"], 0)
        self.assertEqual(report["false_positives"], 0)


if __name__ == "__main__":
    unittest.main()
