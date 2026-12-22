"""Local peak fits and ULA estimates for the OpenISAC fast sensing viewers."""

from __future__ import annotations

from functools import lru_cache

import numpy as np

from sensing_physical_axes import C_LIGHT_MPS, estimate_aoa_from_phase


# Uniform-grid specialization of the mmWave viewer's bounded log-power fit.
# Rows are Doppler, columns are delay. The design matrix is constant.
_y, _x = np.mgrid[-1:2, -1:2].reshape(2, -1)
_DESIGN = np.column_stack((np.ones(9), _x, _y, _x**2, _x * _y, _y**2))
_FIT = np.linalg.pinv(_DESIGN)


def _offset(db, index):
    if not 0 < index < len(db) - 1:
        return None
    lo, mid, hi = map(float, db[index - 1 : index + 2])
    curvature = lo - 2 * mid + hi
    if not np.isfinite(curvature) or curvature >= -2e-6 or mid < max(lo, hi):
        return None
    return float(np.clip(0.5 * (lo - hi) / curvature, -0.5, 0.5))


def fit_rd_peak(db, row, col):
    """Fit a detected peak in dB, falling back to axis fits or the original cell."""
    dx, dy = _offset(db[row], col), _offset(db[:, col], row)
    if dx is not None and dy is not None:
        patch = db[row - 1 : row + 2, col - 1 : col + 2].astype(float).ravel()
        if np.isfinite(patch).all() and patch[4] >= patch.max():
            patch -= patch[4]
            coeff = _FIT @ patch
            _, a, b, xx, xy, yy = coeff
            hessian = np.array([[2 * xx, xy], [xy, 2 * yy]])
            low, high = np.linalg.eigvalsh(hessian)
            if high < -1e-6 and low / high <= 1e6 and np.mean((_DESIGN @ coeff - patch) ** 2) <= 9:
                vertex = np.linalg.solve(hessian, [-a, -b])
                if np.max(np.abs(vertex)) <= 0.5:
                    dx, dy = vertex
    return row + (dy or 0.0), col + (dx or 0.0)


def default_aoa_method(channels):
    if channels < 2:
        return None
    return "phase" if channels < 8 else "spectrum"


@lru_cache(maxsize=8)
def _steering(channels, pitch):
    # Uniform samples of sin(theta), including both endfire directions.
    u = np.linspace(-1, 1, max(512, 32 * channels) + 1)
    return np.exp(-2j * np.pi * pitch * u[:, None] * np.arange(channels))


def estimate_bearing(snapshot, center_freq_hz, spacing_m, method="auto", interpolate=True):
    """Use the same calibrated, same-frame RD cell across the whole receive array."""
    z = np.asarray(snapshot)
    if len(z) < 2 or not np.isfinite(z).all() or np.count_nonzero(z) < 2:
        return None, None
    pitch = center_freq_hz * spacing_m / C_LIGHT_MPS
    if not np.isfinite(pitch) or pitch <= 0:
        return None, None
    if method == "auto":
        method = default_aoa_method(len(z))
    if method == "phase":
        phases = np.unwrap(np.angle(z * np.conj(z[0])))
        return estimate_aoa_from_phase(phases, center_freq_hz, spacing_m)
    if method != "spectrum":
        raise ValueError("Unknown AoA method")
    beam = np.einsum("an,n->a", _steering(len(z), pitch), z)
    power = np.abs(beam) ** 2
    k = int(power.argmax())
    if interpolate and 0 < k < len(power) - 1:
        local = power[k - 1 : k + 2]
        if np.all(local > 0):
            k += _offset(10 * np.log10(local), 1) or 0.0
    u = 2 * k / (len(power) - 1) - 1
    return float(np.degrees(np.arcsin(u))), float(2 * np.pi * pitch * u)
