import unittest

import numpy as np

from vision.gate_phase import feature, predict


def blade(top, bottom, color=(230, 165, 105), loaded=False):
    strip = np.full((100, 12, 3), (65, 65, 65), dtype=np.uint8)
    strip[top:bottom] = color
    if loaded:
        strip[bottom:] = (25, 190, 230)
    return feature(strip)


def geometry(index):
    """Unique deterministic blade views across the 180 two-degree samples."""
    if index < 72:
        return 6, 20 + index
    if index < 144:
        return 7, 20 + index - 72
    return 8, 23 + index - 144


def sample(index):
    return blade(*geometry(index))


def loaded_query(index):
    top, bottom = geometry(index)
    return blade(top, bottom, (184, 117, 59), loaded=True)


class GatePhaseTest(unittest.TestCase):
    def setUp(self):
        self.samples = np.stack([sample(i) for i in range(180)])

    def test_fixture_profiles_are_unique_across_full_rotation(self):
        distances = np.sqrt(np.mean(
            (self.samples[:, None] - self.samples[None, :]) ** 2, axis=2))
        np.fill_diagonal(distances, np.inf)
        self.assertGreater(distances.min(), .005)

    def test_recovers_lighting_shift_with_yellow_below_blade(self):
        angle, _ = predict(self.samples, loaded_query(75))
        self.assertTrue(abs(angle - 150) <= 2, angle)

    def test_recovers_multiple_angles_around_rotation_and_wrap(self):
        for index in (0, 1, 36, 75, 143, 144, 178, 179):
            with self.subTest(index=index):
                angle, _ = predict(self.samples, loaded_query(index))
                expected = index * 2
                error = abs((angle - expected + 180) % 360 - 180)
                self.assertLessEqual(error, 2, (expected, angle))

    def test_flat_profile_stays_unknown(self):
        flat = feature(np.full((100, 12, 3), 128, dtype=np.uint8))
        angle, _ = predict(self.samples, flat)
        self.assertTrue(np.isnan(angle), angle)

    def test_repeated_profile_within_primary_window_stays_unknown(self):
        self.samples[78] = self.samples[75]
        angle, _ = predict(self.samples, self.samples[75])
        self.assertTrue(np.isnan(angle), angle)

    def test_repeated_profile_near_zero_wrap_stays_unknown(self):
        self.samples[179] = self.samples[0]
        angle, _ = predict(self.samples, self.samples[0])
        self.assertTrue(np.isnan(angle), angle)

    def test_repeated_profile_two_degrees_away_stays_unknown_on_recovery(self):
        self.samples[76] = self.samples[75]
        angle, _ = predict(self.samples, loaded_query(75))
        self.assertTrue(np.isnan(angle), angle)

    def test_saturated_color_does_not_supply_a_blue_edge(self):
        angle, _ = predict(self.samples,
                           blade(6, 57, (255, 250, 90), loaded=True))
        self.assertTrue(np.isnan(angle), angle)

    def test_competing_profile_six_degrees_away_is_ambiguous(self):
        self.samples[78] = self.samples[75] + .03
        angle, _ = predict(self.samples, loaded_query(75))
        self.assertTrue(np.isnan(angle), angle)

    def test_recovery_treats_358_as_a_neighbor_of_zero(self):
        angle, _ = predict(np.roll(self.samples, -75, axis=0), loaded_query(75))
        self.assertLess(abs((angle + 180) % 360 - 180), 2)

    def test_clean_zero_degree_sample_keeps_its_angle(self):
        angle, residual = predict(self.samples, self.samples[0])
        self.assertLess(abs((angle + 180) % 360 - 180), 2)
        self.assertEqual(residual, 0)

    def test_clean_nonzero_prediction_keeps_raw_gph1_rms(self):
        angle, residual = predict(self.samples, self.samples[75])
        self.assertEqual(angle, 150)
        self.assertEqual(residual, 0)
        query = self.samples[75] + .01
        expected = float(np.sqrt(
            np.mean((self.samples - query) ** 2, axis=1).min()))
        angle, residual = predict(self.samples, query)
        self.assertAlmostEqual(angle, 150.028, places=3)
        self.assertAlmostEqual(residual, expected, places=6)
