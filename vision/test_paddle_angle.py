"""Estimator checks that the Java port is expected to match."""

import os
import unittest

import cv2
import numpy as np

from vision.paddle_angle import (
    PaddleCalibration,
    bgr_to_hsv,
    classify_hsv,
    corrected_angle,
    estimate_view,
    measure,
    perspective_delta,
    record_sample,
    roi_bounds,
    view_from_faces,
    view_from_fractions,
    wrap_signed,
)


class PaddleAngleTest(unittest.TestCase):
    def _unit_cal(self):
        cal = PaddleCalibration()
        cal.scales = {"red": 1.0, "black": 1.0, "blue": 1.0}
        cal.neutral_x = {"red": 0.0, "black": 0.0, "blue": 0.0}
        cal.neutral_y = {"red": 0.0, "black": 0.0, "blue": 0.0}
        cal.samples = []
        return cal

    def test_hsv_matches_opencv(self):
        rng = np.random.default_rng(0)
        pixels = rng.integers(0, 256, size=(400, 3), dtype=np.uint8)
        for blue, green, red in pixels:
            expected = cv2.cvtColor(
                np.array([[[int(blue), int(green), int(red)]]], np.uint8),
                cv2.COLOR_BGR2HSV,
            )[0, 0]
            got = bgr_to_hsv(int(blue), int(green), int(red))
            self.assertEqual(got, (int(expected[0]), int(expected[1]), int(expected[2])))

    def test_classify_primary_colors(self):
        cal = PaddleCalibration()
        self.assertEqual(classify_hsv(0, 200, 200, cal), "red")
        self.assertEqual(classify_hsv(175, 200, 200, cal), "red")
        self.assertEqual(classify_hsv(110, 200, 200, cal), "blue")
        self.assertEqual(classify_hsv(0, 10, 20, cal), "black")
        self.assertIsNone(classify_hsv(60, 200, 200, cal))
        self.assertIsNone(classify_hsv(0, 10, 200, cal))

    def _matching_face(self, cal, color):
        return {
            "color": color,
            "top": cal.ref_top,
            "bottom": cal.ref_bottom,
            "height": cal.ref_height,
            "area": 20000.0,
        }

    def test_matching_outline_is_that_faces_center(self):
        cal = self._unit_cal()
        red = estimate_view(view_from_faces([self._matching_face(cal, "red")]), cal, correct=False)
        black = estimate_view(view_from_faces([self._matching_face(cal, "black")]), cal, correct=False)
        blue = estimate_view(view_from_faces([self._matching_face(cal, "blue")]), cal, correct=False)
        self.assertAlmostEqual(red.angle_deg, 0.0, delta=0.05)
        self.assertAlmostEqual(black.angle_deg, 120.0, delta=0.05)
        self.assertAlmostEqual(blue.angle_deg, 240.0, delta=0.05)

    def test_wider_top_is_a_positive_turn(self):
        cal = self._unit_cal()
        delta, magnitude = perspective_delta(
            cal.ref_top * 1.3,
            cal.ref_bottom * 0.75,
            cal.ref_height * 0.72,
            cal.ref_top,
            cal.ref_bottom,
            cal.ref_height,
            cal.keystone_deadzone,
            1,
        )
        self.assertGreater(delta, 8.0)
        self.assertGreater(magnitude, 8.0)
        view = view_from_faces([{
            "color": "red",
            "top": cal.ref_top * 1.3,
            "bottom": cal.ref_bottom * 0.75,
            "height": cal.ref_height * 0.72,
            "area": 15000.0,
        }])
        result = estimate_view(view, cal, correct=False)
        self.assertAlmostEqual(result.angle_deg, delta, delta=0.05)

    def test_visible_neighbor_picks_the_side(self):
        cal = self._unit_cal()
        # Rectangular black outline is short of the tapered reference, and blue
        # is in frame but cut off, so blue only chooses the side.
        view = view_from_faces([
            {"color": "black", "top": 200.0, "bottom": 200.0, "height": 110.0, "area": 20000.0},
            {"color": "blue", "top": 170.0, "bottom": 180.0, "height": 70.0, "area": 8000.0, "clipped": True},
        ])
        result = estimate_view(view, cal, correct=False)
        self.assertGreater(result.angle_deg, 120.0)
        self.assertLess(result.angle_deg, 200.0)
        red_side = view_from_faces([
            {"color": "black", "top": 200.0, "bottom": 200.0, "height": 110.0, "area": 20000.0},
            {"color": "red", "top": 170.0, "bottom": 180.0, "height": 70.0, "area": 8000.0, "clipped": True},
        ])
        other = estimate_view(red_side, cal, correct=False)
        self.assertGreater(other.angle_deg, 40.0)
        self.assertLess(other.angle_deg, 120.0)

    def test_empty_roi_is_invalid(self):
        cal = self._unit_cal()
        result = estimate_view(view_from_fractions(0.0, 0.0, 0.0), cal)
        self.assertFalse(result.valid)
        self.assertEqual(result.confidence, 0.0)

    def test_correction_interpolates_between_locked_poses(self):
        samples = [
            {"angle": 0.0, "geometric": 0.0},
            {"angle": 130.0, "geometric": 120.0},
            {"angle": 240.0, "geometric": 240.0},
        ]
        angle, corrected = corrected_angle(60.0, samples)
        self.assertTrue(corrected)
        self.assertAlmostEqual(angle, 65.0, places=5)
        unchanged, applied = corrected_angle(60.0, samples[:2])
        self.assertFalse(applied)
        self.assertAlmostEqual(unchanged, 60.0, places=5)

    def test_record_sample_sets_the_face_on_outline(self):
        cal = self._unit_cal()
        view = view_from_faces([{
            "color": "red",
            "top": 200.0,
            "bottom": 120.0,
            "height": 140.0,
            "area": 18000.0,
        }])
        stored = record_sample(cal, view, 0.0)
        self.assertIsNotNone(stored)
        self.assertAlmostEqual(cal.ref_top, 200.0, places=4)
        self.assertEqual(len(cal.samples), 1)
        again = record_sample(cal, view, 0.2)
        self.assertEqual(len(cal.samples), 1)
        self.assertIsNotNone(again)

    def test_roi_bounds_cover_the_wide_window(self):
        cal = PaddleCalibration()
        self.assertEqual(roi_bounds(640, 360, cal.roi), (115, 0, 410, 252))

    def test_baseline_frame_is_face_on_red(self):
        path = os.path.join(os.path.dirname(__file__), "captures", "baseline.png")
        if not os.path.exists(path):
            self.skipTest("baseline capture is not on disk")
        frame = cv2.imread(path)
        cal = PaddleCalibration()
        view = measure(frame, cal)
        result = estimate_view(view, cal, correct=False)
        self.assertTrue(result.valid)
        self.assertIn("red", result.present)
        self.assertNotIn("black", result.present)
        self.assertLess(abs(wrap_signed(result.angle_deg)), 8.0)

    def test_current_pose_sees_blue_and_black_outlines(self):
        path = os.path.join(os.path.dirname(__file__), "captures", "now.png")
        if not os.path.exists(path):
            self.skipTest("current capture is not on disk")
        frame = cv2.imread(path)
        cal = PaddleCalibration()
        view = measure(frame, cal)
        result = estimate_view(view, cal, correct=False)
        colors = [face["color"] for face in view.faces]
        self.assertIn("blue", colors)
        self.assertIn("black", colors)
        self.assertTrue(result.valid)
        self.assertGreater(result.angle_deg, 120.0)
        self.assertLess(result.angle_deg, 200.0)
        self.assertGreater(result.confidence, 0.2)


if __name__ == "__main__":
    unittest.main()
