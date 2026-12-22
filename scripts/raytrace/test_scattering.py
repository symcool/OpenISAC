"""Physics and numerical regression tests. No ray solver or GPU required."""

import hashlib
import math
from pathlib import Path
import unittest

import numpy as np

from build_rcs import directions, integrate, quadrature
from scattering import AspectTable, C, RcsGrid, Spin, Target

BASE = Path(__file__).resolve().parents[2] / "config/raytrace"
FC = 2.4e9


class ScatteringTest(unittest.TestCase):
    def test_plate(self):
        # A 1 m² PEC plate broadside and a first diffraction null.
        plate = np.array([[[0, 0, 0], [0, 1, 0], [0, 1, 1]], [[0, 0, 0], [0, 1, 1], [0, 0, 1]]], dtype=float)
        # Model both faces. At 180° the projected shadow area is also 1 m².
        points, normals, areas = quadrature(np.concatenate([plate, plate[:, ::-1]]), 0.03)
        wave = 0.2
        look, vv = directions([0, math.degrees(math.asin(wave)), 180], [0])
        power = integrate(
            points, normals, areas, look, vv, wave, lambda pos, look: np.ones((len(look), len(pos)), bool)
        )
        self.assertAlmostEqual(power[0, 0], 4 * math.pi / wave**2, delta=1e-3)
        self.assertLess(power[0, 1], 1e-6)
        self.assertAlmostEqual(power[0, 2], 4 * math.pi / wave**2, delta=1e-3)
        self.assertAlmostEqual(power[2, 2], power[0, 0], delta=1e-3)
        np.testing.assert_allclose(power, power.T)

    def test_grids(self):
        for mesh in ("vehicle", "quadrotor"):
            path = BASE / f"{mesh}-vv.npz"
            grid = RcsGrid(path, FC)
            with np.load(path, allow_pickle=False) as meta:
                self.assertEqual(
                    str(meta["mesh_sha256"]), hashlib.sha256((BASE / f"{mesh}.ply").read_bytes()).hexdigest()
                )
            self.assertAlmostEqual(10 * math.log10(grid(0, grid.el[0], 0, grid.el[0])), float(grid.db[0]))
            self.assertAlmostEqual(
                10 * math.log10(grid(grid.az[-2], grid.el[-1], grid.az[-2], grid.el[-1])), float(grid.db[-1])
            )
            self.assertAlmostEqual(grid(-0.4, -2, 43.29, 3.1), grid(43.29, 3.1, 359.6, -2))
            self.assertAlmostEqual(grid(0, 0, 90, 0), grid(360, 0, -270, 0))
            self.assertNotAlmostEqual(grid(0, 0, 50, 0), grid(90, 0, 140, 0))
            self.assertNotAlmostEqual(grid(10, 0, 12, 0), grid(10, 5, 12, 5))
            with self.assertRaises(ValueError):
                RcsGrid(path, 3.5e9)

    def test_azimuth_table(self):
        table = AspectTable(dict(azimuth_deg=[0, 180], rcs_dbsm=[[0, 10], [10, 20]]))
        self.assertAlmostEqual(table(0, 270), 5.5)
        self.assertAlmostEqual(table(-90, 0), 5.5)
        with self.assertRaises(ValueError):
            AspectTable(dict(azimuth_deg=[0, 90], rcs_dbsm=[[0, 1], [2, 0]]))

    def test_range_phase_doppler(self):
        model = Target({"centres": [dict(name="point", offset_m=[0, 0, 0], floor_m2=4, phase_deg=30)]})
        state = dict(position=[0, 0, 0], velocity=[2, 3, 0])
        tx, rx = np.array([10.0, 0, 0]), np.array([0.0, 25, 0])
        wave = C / FC

        def echo(a, b, speed):
            paths, info = model.echoes(
                "point", state, model.centres(state), a, b, speed, wave, 0, np.array([True]), 0
            )
            self.assertAlmostEqual(info["bistatic_deg"], 90)
            return paths[0]

        gain, path = echo(tx, rx, [0, 1, 0])
        self.assertAlmostEqual(path["doppler"], 4 / wave)
        self.assertAlmostEqual(path["delay"] * C, 35)
        self.assertAlmostEqual(abs(gain) ** 2 * (4 * math.pi) ** 3 * 10**2 * 25**2 / wave**2, 4)
        self.assertAlmostEqual(np.angle(gain * np.exp(2j * math.pi * 35 / wave)), math.pi / 6)
        self.assertAlmostEqual(echo(rx, tx, [0, 0, 0])[0], gain)
        self.assertAlmostEqual(abs(echo(tx, 2 * rx, [0, 0, 0])[0]), abs(gain) / 2)
        self.assertAlmostEqual(echo(tx, -rx * 0.4, [0, 0, 0])[1]["doppler"], -1 / wave)

    def test_harmonics(self):
        spin = Spin(dict(plane="xy", radius_m=0.36, blades=2, orders=8, rps=-31))

        def spectral(t):
            return {h: (f, w) for h, f, w in spin.spectrum([1.4, 0.4, 0.2], C / FC, t, 0, 0)}

        first, second = spectral(0), spectral(0.05)
        self.assertAlmostEqual(sum(abs(w) ** 2 for f, w in first.values()), 1)
        self.assertEqual(first[2][0], -62)
        for h, (f, w) in first.items():
            self.assertAlmostEqual(second[h][1], w * np.exp(2j * math.pi * f * 0.05))
        self.assertEqual(spin.spectrum([0, 0, 2], C / FC, 0, 0, 0), [(0, 0, 1)])
        wheel = Spin(dict(plane="xz", radius_m=0.4, blades=4, orders=2))
        self.assertEqual(len(wheel.spectrum([1, 0, 0], C / FC, 0, 0, 0)), 1)
        spectrum = wheel.spectrum([1, 0, 0], C / FC, 0, 0, -8)
        self.assertAlmostEqual(next(f for h, f, w in spectrum if h == 4), 4 * 8 / (2 * math.pi * 0.4))

    def test_line_budget(self):
        params = dict(plane="xy", radius_m=0.36, blades=2, orders=20, rps=30)
        args = ([2, 0, 0], C / FC, 0.2, 0, 0)
        full = Spin(params).spectrum(*args)
        limited = Spin(dict(params, keep_pairs=4)).spectrum(*args)
        self.assertEqual(len(limited), 9)
        self.assertAlmostEqual(sum(abs(w) ** 2 for h, f, w in limited), 1)
        top = sorted([h for h, f, w in sorted(full, key=lambda x: -abs(x[2])) if h > 0][:4])
        self.assertEqual([h for h, f, w in limited if h > 0], top)
        self.assertGreater(max(top), 16)

    def test_surface_projection(self):
        model = Target(
            {
                "centres": [
                    dict(
                        name="door",
                        offset_m=[0, 0, 0],
                        normal=[1, 0, 0],
                        floor_m2=0.2,
                        lobe_m2=8,
                        half_power_deg=10,
                    )
                ]
            }
        )
        x = np.array([[1.0, 0, 0]])

        def power(t, r):
            return model.cross_sections(t, r, 0, 0, 0, 0)[0]

        self.assertAlmostEqual(power(x, -x), 0.2)
        self.assertAlmostEqual(power(-x, -x), 0.2)
        self.assertAlmostEqual(power(x, x), 8.2)
        t, r = np.array([[0.8, 0.6, 0]]), np.array([[0.8, -0.6, 0]])
        self.assertAlmostEqual(power(t, r), 0.2 + 8 * 0.8**2)
        self.assertGreater(power(t, r), power(t, t))


if __name__ == "__main__":
    unittest.main()
