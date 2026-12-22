"""Headless checks for simulation speed, scene configuration and viewer startup."""

import unittest

from presets import URBAN, select_example
from session_config import CONFIG, Profile
from viewers import enabled_viewers
from timing import ClockWindow, enough_snapshots, real_time


class SpeedTest(unittest.TestCase):
    def test_inclusive_speed(self):
        for value in (0.90, 0.972, 1.0, 1.03):
            self.assertTrue(real_time(value))
        for value in (0.89999, 0, float("nan"), float("inf")):
            self.assertFalse(real_time(value))
        # A 20 Hz simulator at 0.90x produces 18 updates per wall second.
        self.assertTrue(enough_snapshots(180, 10 * 0.9, 20))
        self.assertFalse(enough_snapshots(176, 10 * 0.9, 20))

    def test_reconnect_and_pause(self):
        clock = ClockWindow()
        self.assertIsNone(clock.append(0, 0))
        for i in range(1, 11):
            self.assertAlmostEqual(clock.append(i, i * 0.9), 0.9)
        self.assertAlmostEqual(clock.append(10, 9), 0.9)
        self.assertIsNone(clock.append(11, 0))
        self.assertIsNone(clock.append(15, 4))


class ProfileTest(unittest.TestCase):
    def test_urban(self):
        p = Profile.load(CONFIG / "BS_Sim_RT.yaml", CONFIG / "UE_Sim_RT.yaml")
        for name in URBAN:
            select_example(p.rt, name)
            p.check()
            self.assertTrue(p.rt["scenario"].endswith(name + ".yaml"))
        for radio in (p.bs, p.ue):
            radio["downlink"]["center_freq"] = 3.5e9
        with self.assertRaisesRegex(ValueError, "matching carrier"):
            p.check()

    def test_examples(self):
        p = Profile.load(CONFIG / "BS_Sim_RT.yaml", CONFIG / "UE_Sim_RT.yaml")
        for n in (1, 4, 8):
            q = p.configure(CONFIG / "raytrace/drone.xml", CONFIG / "raytrace/drone.yaml", n, 0.051, False)
            self.assertEqual(q.sensors, n)
            self.assertAlmostEqual(q.pitch, 0.051)
            self.assertFalse(q.rt["synthetic_array"])
            self.assertEqual(list(enabled_viewers(q.bs, q.ue)), ["mono", "bi"])
            q.ue["sensing"]["bi_enabled"] = False
            self.assertEqual(list(enabled_viewers(q.bs, q.ue)), ["mono"])
            self.assertEqual(p.sensors, 4)


if __name__ == "__main__":
    unittest.main()
