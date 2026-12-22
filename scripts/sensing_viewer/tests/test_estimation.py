"""Grid fit, two AoA modes and a moving target through the display FFT."""

import unittest

import numpy as np

from sensing_physical_axes import C_LIGHT_MPS
from sensing_targets import OsCfarParams, run_os_cfar_2d
from sensing_viewer.config import simulation_defaults
from sensing_viewer.estimation import default_aoa_method, estimate_bearing, fit_rd_peak


class EstimationTest(unittest.TestCase):
    def test_coupled_and_edge(self):
        y, x = np.mgrid[-2:3, -2:3]
        x, y = x - 0.35, y + 0.23
        db = -3 * x * x - 2 * y * y - x * y - 12
        np.testing.assert_allclose(fit_rd_peak(db, 2, 2), (1.77, 2.35), atol=1e-8)
        self.assertEqual(fit_rd_peak(np.ones((5, 5)), 2, 2), (2, 2))
        vertex = fit_rd_peak(-x * x, 0, 2)
        np.testing.assert_allclose(vertex, (0, 2.35))
        db[2, 1] = np.nan
        self.assertEqual(fit_rd_peak(db, 2, 2)[1], 2)
        self.assertEqual(fit_rd_peak(db, 0, 0), (0, 0))

    def test_automatic_and_manual_methods(self):
        self.assertIsNone(default_aoa_method(1))
        self.assertEqual(default_aoa_method(7), "phase")
        self.assertEqual(default_aoa_method(8), "spectrum")
        for count in (1, 2, 4, 8, 13):
            for theta in (-48.5, 0, 27.2):
                fc, spacing = 2.4e9, 0.04283
                slope = 2 * np.pi * spacing * fc / C_LIGHT_MPS * np.sin(np.radians(theta))
                z = np.exp(1j * (slope * np.arange(count) + 1.2))
                for method in ("auto", "phase", "spectrum"):
                    angle, _ = estimate_bearing(z, fc, spacing, method)
                    if count == 1:
                        self.assertIsNone(angle)
                    else:
                        self.assertAlmostEqual(angle, theta, delta=0.002)
        self.assertEqual(estimate_bearing(np.zeros(4), fc, spacing), (None, None))

    def test_fft_and_peak_during_motion(self):
        config = dict(
            radio=dict(radio_backend="sim"),
            ofdm_frame=dict(fft_size=128, sensing_symbol_num=32),
            sensing=dict(symbol_stride=11),
        )
        opts = simulation_defaults(config, False)
        self.assertEqual(opts["strd"], 11)
        self.assertTrue(opts["cfar_enabled"])
        m, k = np.mgrid[:32, :128]
        win = np.blackman(32)[:, None] * np.blackman(128)
        intensity = []
        for delay in np.arange(8.0, 9.01, 0.03125):
            channel = win * np.exp(2j * np.pi * (m * 2.39 / 32 - k * delay / 128))
            cir = np.fft.ifft(channel, opts["delay_fft"], axis=1)
            rd = np.fft.fftshift(np.fft.fft(cir, opts["doppler_fft"], axis=0), axes=0)
            db = 20 * np.log10(abs(rd) + 1e-12)
            coarse = np.unravel_index(db.argmax(), db.shape)
            intensity.append(db[coarse])
            d, r = fit_rd_peak(db, *coarse)
            self.assertAlmostEqual(r / 4, delay, delta=0.002)
            self.assertAlmostEqual((d - 64) / 4, 2.39, delta=0.002)
        self.assertLess(np.ptp(intensity), 0.1)

    def test_sim_cfar(self):
        image = np.full((60, 80), -92.0)
        image[30, 38:41] = [-52, -40, -43]
        points, *_ = run_os_cfar_2d(
            image,
            OsCfarParams(
                train_doppler=7,
                train_range=7,
                guard_range=5,
                guard_doppler=5,
                min_power_db=-76,
                peaks_only=True,
            ),
        )
        np.testing.assert_array_equal(points, [[30, 39]])


if __name__ == "__main__":
    unittest.main()
