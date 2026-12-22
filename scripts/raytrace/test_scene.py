"""GPU integration tests for the physical scene, motion and lossless snapshot replay."""

from __future__ import annotations

import io
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
import yaml

from bridge import PATH, Recording
from presets import select_example
from scene import C, Tracer, pose

BASE = Path(__file__).resolve().parents[2] / "config"


class SceneTest(unittest.TestCase):
    def setUp(self):
        self.config = yaml.safe_load((BASE / "BS_Sim_RT.yaml").read_text())
        self.opt = self.config["simulation"]["sionna_rt"]

    def test_free(self):
        self.opt.update(
            scene="raytrace/wall.xml",
            scenario="raytrace/static.yaml",
            max_depth=0,
            specular_reflection=False,
            refraction=False,
        )
        data, state = Tracer(self.config, BASE, 4).snapshot(0, 50e6, [])
        self.assertEqual(len(data), PATH.size)
        p = state["paths"][0]
        distance = math.hypot(12, 0.55)
        self.assertLess(abs(distance / C - p["delay"]) * 50e6, 0.05)
        self.assertAlmostEqual(p["gain_db"], 20 * math.log10(C / (4 * math.pi * 2.4e9 * distance)), delta=0.5)

    def test_mobile_and_recording(self):
        tracer = Tracer(self.config, BASE, 4)
        with np.load(io.BytesIO(tracer.geometry()), allow_pickle=False) as data:
            self.assertEqual(set(data["names"]), {"wall", "car"})
            for i, name in enumerate(data["names"]):
                v = data[f"v{i}"]
                faces = data[f"f{i}"]
                self.assertEqual(faces.shape[1], 3)
                self.assertLess(faces.max(), len(v))
                lo, hi = tracer.extents[name]
                np.testing.assert_allclose(np.ptp(v, axis=0), np.subtract(hi, lo), atol=1e-5)
        packet, s = tracer.snapshot(0, 50e6, [])
        mono = next(p for p in s["paths"] if p["rx"] and p["objects"] == ["car"])
        self.assertLess(abs(mono["delay"] - math.hypot(44, 0.2) / C) * 50e6, 0.05)
        self.assertAlmostEqual(mono["doppler"], -3 * 2.4e9 / C, delta=0.01)
        wall = next(p for p in s["paths"] if p["rx"] and p["objects"] == ["wall"])
        self.assertAlmostEqual(wall["delay"] * C, 18.20, delta=0.01)
        bi = next(p for p in s["paths"] if not p["rx"] and p["objects"] == ["car"])
        self.assertAlmostEqual(bi["delay"] * C, math.hypot(32, 0.55), delta=0.01)
        self.assertAlmostEqual(bi["doppler"], -(3 - 0.14) * 2.4e9 / C, delta=0.02)
        values = [complex(re, im) for r, d, f, re, im in PATH.iter_unpack(packet) if r and d == mono["delay"]]
        self.assertEqual(len(values), 4)
        step = 2 * math.pi * 2.4e9 * 0.04283 / C * (-0.2 / math.hypot(44, 0.2))
        for v, w in zip(values, values[1:]):
            self.assertLess(abs(np.angle(w / v) - step), np.deg2rad(1))
        motion = [dict(name="ue", velocity=[0, 0, 0]), dict(name="car", velocity=[0, 0, 0])]
        packet2, s2 = tracer.snapshot(2500000, 50e6, motion)
        self.assertTrue(all(abs(p["doppler"]) < 0.001 for p in s2["paths"]))
        _, moved = tracer.snapshot(5000000, 50e6, [dict(name="wall", position=[70, -10.125, 3])])
        reflection = next(p for p in moved["paths"] if p["rx"] and p["objects"] == ["wall"])
        self.assertAlmostEqual(reflection["delay"] * C, 20.20, delta=0.01)
        with tempfile.TemporaryDirectory() as temp:
            args = (Path(temp) / "test.h5", self.config, 5, 2500000)
            rec = Recording(*args, False)
            rec.append(packet, s)
            rec.append(packet2, s2)
            rec.file.close()
            replay = Recording(*args, True)
            self.assertEqual(replay.read(0), (packet, s))
            self.assertEqual(replay.read(1), (packet2, s2))
            self.assertIsNone(replay.read(2))
            replay.file.close()

    def test_drone(self):
        self.opt.update(scene="raytrace/drone.xml", scenario="raytrace/drone.yaml", synthetic_array=False)
        tracer = Tracer(self.config, BASE, 4)
        for t in (0, 4, 9):
            _, state = tracer.snapshot(t * 50000000, 50e6, [])
            obj = state["objects"]["drone"]
            x, y, z = obj["position"]
            self.assertEqual(z, 12)
            self.assertAlmostEqual(obj["yaw"], math.atan2(-y, -x))
            paths = {p["rx"]: p for p in state["paths"] if p["objects"] == ["drone"]}
            self.assertEqual(set(paths), set(range(5)))
            self.assertAlmostEqual(paths[1]["aoa"][0], math.atan2(y - 0.1, x), delta=0.01)

    def test_vehicle_scattering(self):
        self.opt.update(synthetic_array=False)
        tracer = Tracer(self.config, BASE, 4)
        _, state = tracer.snapshot(0, 50e6, [dict(name="car", position=[24, 3, 1.1])])
        self.assertEqual({p["rx"] for p in state["paths"] if p["objects"] == ["car"]}, set(range(5)))

    def test_urban_flight(self):
        select_example(self.opt, "urban_drone")
        tracer = Tracer(self.config, BASE, 4)
        sample_rate = 50_000_000
        packet, state = tracer.snapshot(0, sample_rate, [])
        self.assertFalse(state.get("truncated"))
        self.assertEqual(len(state["scattering"]), 2)
        self.assertGreater(state["scattering"][0]["bistatic_deg"], 120)
        self.assertLess(state["scattering"][1]["bistatic_deg"], 1)
        self.assertTrue(any(not p["objects"] for p in state["paths"]))
        self.assertTrue(any("ground" in p["objects"] for p in state["paths"]))
        self.assertEqual({r for r, *_ in PATH.iter_unpack(packet)}, set(range(5)))
        for info in state["scattering"]:
            paths = [p for p in state["paths"] if "drone" in p["objects"] and p["rx"] == info["rx"]]
            self.assertTrue(all("centre" in p and p["objects"] == ["drone"] for p in paths))
            self.assertAlmostEqual(sum(p["rcs_m2"] for p in paths), info["total_m2"])
            lines = {p["harmonic"]: p for p in paths if p["centre"] == "rotor_1"}
            self.assertLessEqual(len(lines), 9)
            self.assertGreater(len(lines), 1)
            for h, path in lines.items():
                self.assertIn(-h, lines)
                self.assertAlmostEqual(path["doppler"] - lines[0]["doppler"], 31 * h)
                self.assertEqual(path["delay"], lines[0]["delay"])
        _, blocked = tracer.snapshot(8 * sample_rate, sample_rate, [])
        self.assertTrue(all(p["tx_blocked"] == 14 for p in blocked["scattering"]))
        self.assertFalse(any("drone" in p["objects"] for p in blocked["paths"]))
        again, returned = tracer.snapshot(24 * sample_rate, sample_rate, [])
        self.assertEqual(state["objects"], returned["objects"])
        self.assertTrue(any("drone" in p["objects"] for p in returned["paths"]))
        with tempfile.TemporaryDirectory() as temp:
            args = (Path(temp) / "urban.h5", self.config, 5, 2500000)
            rec = Recording(*args, False)
            rec.append(packet, state)
            rec.append(again, returned)
            rec.file.close()
            replay = Recording(*args, True)
            self.assertEqual(replay.read(0), (packet, state))
            self.assertEqual(replay.read(1), (again, returned))
            replay.file.close()

    def test_urban_traffic(self):
        select_example(self.opt, "urban_traffic")
        self.opt.update(synthetic_array=False)
        tracer = Tracer(self.config, BASE, 2)
        packet, state = tracer.snapshot(0, 50e6, [])
        self.assertEqual({r for r, *_ in PATH.iter_unpack(packet)}, set(range(3)))
        for name in ("inbound", "outbound"):
            p = [v for v in state["paths"] if name in v["objects"]]
            self.assertEqual({v["rx"] for v in p}, set(range(3)))
            self.assertTrue(all("centre" in v for v in p))
            wheels = [v for v in p if v["centre"] == "wheel_fr" and v["rx"] == 1]
            self.assertTrue(any(v["harmonic"] for v in wheels))
            self.assertEqual(len({v["delay"] for v in wheels}), 1)
        tracer.limits = 3
        packet, state = tracer.snapshot(1, 50e6, [])
        self.assertTrue(state["truncated"])
        self.assertEqual(len(packet), 3 * 3 * PATH.size)
        self.assertTrue(any(not p["objects"] for p in state["paths"]))

    def test_crossing(self):
        select_example(self.opt, "urban_crossing")
        tracer = Tracer(self.config, BASE, 1)
        for t in (0, 2, 4):
            _, state = tracer.snapshot(t * 50_000_000, 50e6, [])
            info = state["scattering"][0]
            self.assertEqual(info["target"], "outbound")
            if t == 0:
                self.assertEqual(info["visible"], 0)
            elif t == 2:
                self.assertGreater(info["visible"], 0)
                self.assertLess(info["visible"], info["centres"])
                self.assertGreater(info["rx_blocked"], 0)
            else:
                self.assertEqual(info["visible"], info["centres"])
        # Move only the receiver into a building. The BS still sees the target.
        _, state = tracer.snapshot(4 * 50_000_000, 50e6, [dict(name="ue", position=[65, 16, 3])])
        bi, mono = state["scattering"][:2]
        self.assertEqual(bi["rx_blocked"], bi["centres"])
        self.assertEqual(mono["visible"], mono["centres"])

    def test_leg_and_override(self):
        item = dict(
            position=[10, 2, 3],
            velocity=[2, 0, 0],
            leg_seconds=3,
            heading_offset_deg=180,
            scattering="van_rcs.yaml",
        )
        tx = np.zeros(3)
        self.assertEqual(pose(item, 4, tx, [])["position"], [14, 2, 3])
        stopped = pose(item, 4, tx, [dict(velocity=[0, 0, 0])])
        self.assertEqual(stopped, pose(item, 10, tx, []))
        self.assertAlmostEqual(stopped["roll_m"], -8)
        self.assertNotIn("leg_seconds", item)

    def test_blockage(self):
        self.opt.update(scenario="raytrace/blockage.yaml", refraction=False, synthetic_array=False)
        tracer = Tracer(self.config, BASE, 4)

        def visible(t):
            _, state = tracer.snapshot(t * 50000000, 50e6, [])
            return any(not p["rx"] and not p["objects"] for p in state["paths"])

        self.assertTrue(visible(0))
        self.assertFalse(visible(5))
        self.assertTrue(visible(10))


if __name__ == "__main__":
    unittest.main()
