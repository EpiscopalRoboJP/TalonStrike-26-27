import unittest

import numpy as np

from vision.gate_phase import feature, predict


def blade(bottom, color=(230, 165, 105), loaded=False):
    strip = np.full((100, 12, 3), (65, 65, 65), dtype=np.uint8)
    strip[6:bottom] = color
    if loaded:
        strip[bottom:] = (25, 190, 230)
    return feature(strip)


def loaded_blade(bottom):
    return blade(bottom, (184, 117, 59), loaded=True)


class GatePhaseTest(unittest.TestCase):
    def setUp(self):
        self.samples = np.stack([blade(20 + i // 2) for i in range(180)])

    def test_recovers_lighting_shift_with_yellow_below_blade(self):
        angle, _ = predict(self.samples, loaded_blade(57))
        self.assertTrue(abs(angle - 150) <= 2, angle)

    def test_flat_profile_stays_unknown(self):
        flat = feature(np.full((100, 12, 3), 128, dtype=np.uint8))
        angle, _ = predict(self.samples, flat)
        self.assertTrue(np.isnan(angle), angle)

    def test_repeated_profile_stays_unknown(self):
        self.samples[135] = self.samples[75]
        angle, _ = predict(self.samples, loaded_blade(57))
        self.assertTrue(np.isnan(angle), angle)

    def test_saturated_color_does_not_supply_a_blue_edge(self):
        angle, _ = predict(self.samples, blade(57, (255, 250, 90), loaded=True))
        self.assertTrue(np.isnan(angle), angle)

    def test_competing_profile_six_degrees_away_is_ambiguous(self):
        self.samples[78] = self.samples[75]
        angle, _ = predict(self.samples, loaded_blade(57))
        self.assertTrue(np.isnan(angle), angle)

    def test_recovery_treats_358_as_a_neighbor_of_zero(self):
        angle, _ = predict(np.roll(self.samples, -75, axis=0), loaded_blade(57))
        self.assertLess(abs((angle + 180) % 360 - 180), 2)

    def test_clean_zero_degree_sample_keeps_its_angle(self):
        angle, residual = predict(self.samples, self.samples[0])
        self.assertLess(abs((angle + 180) % 360 - 180), 2)
        self.assertEqual(residual, 0)
