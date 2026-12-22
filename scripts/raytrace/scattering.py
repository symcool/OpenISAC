"""Reciprocal bistatic scattering centres for the Sionna scene sidecar."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml

C = 299792458.0


def vector(value):
    v = np.asarray(value, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError("Expected three finite coordinates")
    return v


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def directions(delta):
    ranges = np.linalg.norm(delta, axis=-1)
    if np.any(ranges < 1e-5):
        raise ValueError("A scattering centre coincides with an antenna")
    return delta / ranges[..., None], ranges


def angles(v):
    return [math.atan2(v[1], v[0]), math.atan2(math.hypot(*v[:2]), v[2])]


class AspectTable:
    """Interpolate reciprocal azimuth cuts in power, including the wrap at zero."""

    def __init__(self, data):
        az = np.array(data["azimuth_deg"], dtype=float)
        db = np.array(data["rcs_dbsm"], dtype=float)
        if (
            az.ndim != 1
            or len(az) < 2
            or not np.isfinite(az).all()
            or not np.all(np.diff(az) > 0)
            or az[-1] - az[0] >= 360
            or db.shape != (len(az), len(az))
            or not np.isfinite(db).all()
            or not np.allclose(db, db.T, rtol=0, atol=1e-6)
        ):
            raise ValueError("Expected increasing angles over <360 degrees and a symmetric dBsm matrix")
        self.az = np.append(az, az[0] + 360)
        self.power = np.pad(10 ** (db / 10), (0, 1), mode="wrap")
        if not np.isfinite(self.power).all():
            raise ValueError("RCS outside numeric range")

    def __call__(self, tx_deg, rx_deg):
        xy = (np.array([tx_deg, rx_deg]) - self.az[0]) % 360 + self.az[0]
        ij = np.minimum(np.searchsorted(self.az, xy, side="right") - 1, len(self.az) - 2)
        x, y = (xy - self.az[ij]) / (self.az[ij + 1] - self.az[ij])
        i, j = ij
        return float(np.array([1 - x, x]) @ self.power[i : i + 2, j : j + 2] @ [1 - y, y])


class RcsGrid:
    """Reciprocal power interpolation over both 3-D viewing directions."""

    def __init__(self, path, frequency):
        with np.load(path, allow_pickle=False) as data:
            self.az = data["azimuth_deg"].astype(float)
            self.el = data["elevation_deg"].astype(float)
            if str(data["polarization"]) != "VV" or not math.isclose(float(data["frequency_hz"]), frequency):
                raise ValueError(f"{path} requires VV and a matching carrier frequency")
            self.db = data["upper_dbsm"]
        self.size = len(self.az) * len(self.el)
        if (
            any(
                axis.ndim != 1
                or len(axis) < 2
                or not np.isfinite(axis).all()
                or not np.all(np.diff(axis) > 0)
                for axis in (self.az, self.el)
            )
            or self.el[0] < -90
            or self.el[-1] > 90
            or self.az[-1] - self.az[0] >= 360
            or self.db.shape != (self.size * (self.size + 1) // 2,)
            or not np.isfinite(self.db).all()
        ):
            raise ValueError(f"Invalid RCS grid in {path}")
        self.az = np.append(self.az, self.az[0] + 360)

    def __call__(self, az_t, el_t, az_r, el_r):
        # A shared simplex follows the monostatic diagonal and preserves
        # reciprocity even as one azimuth crosses the periodic seam.
        base, shift, frac = [], [], []
        for az, el in ((az_t, el_t), (az_r, el_r)):
            az = (az - self.az[0]) % 360 + self.az[0]
            el = min(max(el, self.el[0]), self.el[-1])
            n = len(self.az) - 1
            i = min(self.az.searchsorted(az, side="right") - 1, n - 1)
            j = min(self.el.searchsorted(el, side="right") - 1, len(self.el) - 2)
            base.append(int(j * n + i))
            shift.extend([1 if i < n - 1 else 1 - n, n])
            frac.extend(
                [
                    (az - self.az[i]) / (self.az[i + 1] - self.az[i]),
                    (el - self.el[j]) / (self.el[j + 1] - self.el[j]),
                ]
            )
        power, prev = 0.0, 1.0
        for k in [*sorted(range(4), key=frac.__getitem__, reverse=True), None]:
            i, j = sorted(base)
            index = i * self.size - i * (i + 1) // 2 + j
            weight = frac[k] if k is not None else 0
            power += (prev - weight) * 10 ** (float(self.db[index]) / 10)
            if k is not None:
                base[k // 2] += shift[k]
            prev = weight
        return float(power)


class Spin:
    """Jacobi-Anger expansion of equally spaced rotating scatterers."""

    def __init__(self, params):
        self.wheel = params["plane"] == "xz"
        if params["plane"] not in ("xy", "xz"):
            raise ValueError("Spin plane must be xy (rotor) or xz (wheel)")
        self.radius = float(params["radius_m"])
        self.rate = None if self.wheel else float(params["rps"])
        self.phase = math.radians(params.get("phase_deg", 0))
        n, blades = params["orders"], params["blades"]
        if (
            not isinstance(n, int)
            or not 0 <= n <= 64
            or not isinstance(blades, int)
            or not 1 <= blades <= 64
            or self.radius <= 0
            or not np.isfinite([self.radius, self.phase, self.rate or 0]).all()
        ):
            raise ValueError("Invalid rotation radius, speed, blade count or harmonic order")
        self.keep_pairs = params.get("keep_pairs", n)
        if not isinstance(self.keep_pairs, int) or not 0 <= self.keep_pairs <= n:
            raise ValueError("keep_pairs must be between zero and orders")
        self.h = np.arange(-n, n + 1) * blades

    def spectrum(self, look, wave, time, distance, speed):
        from scipy.special import jv

        # +X to +Z is positive wheel rotation. At the contact point its
        # tangential velocity must cancel the vehicle's local X velocity.
        if self.wheel:
            angle = self.phase - distance / self.radius
            rate = -speed / (2 * math.pi * self.radius)
        else:
            angle = self.phase + 2 * math.pi * self.rate * time
            rate = self.rate
        x, y = look[0], look[2 if self.wheel else 1]
        if not rate or not self.keep_pairs:
            return [(0, 0.0, 1.0)]
        depth = 2 * math.pi * self.radius * math.hypot(x, y) / wave
        h = self.h
        bessel = jv(h, depth)
        # Preserve the strongest symmetric sidebands, even near the blade-tip
        # frequency. Dropping every high order would narrow the spectrum.
        mid = len(h) // 2
        if self.keep_pairs < mid:
            strongest = np.argsort(-np.abs(bessel[mid + 1 :]))[: self.keep_pairs] + 1
            keep = np.sort(np.r_[mid - strongest, mid, mid + strongest])
            h, bessel = h[keep], bessel[keep]
        weights = bessel * np.exp(1j * h * (angle - math.atan2(y, x) + math.pi / 2))
        # The centre's RCS is its integrated power across retained spectral lines.
        norm = np.linalg.norm(weights)
        if norm < 1e-14:
            return [(0, 0.0, 1.0)]
        return [(int(h), float(h * rate), complex(w)) for h, w in zip(h, weights / norm) if abs(w) > 1e-8]


class Target:
    def __init__(self, model, grid=None):
        self.grid = grid
        parts = model["centres"]
        if not parts:
            raise ValueError("A target needs scattering centres")
        self.names = [p["name"] for p in parts]
        if len(set(self.names)) != len(parts):
            raise ValueError("Duplicate scattering centre name")
        self.offsets = np.array([vector(p["offset_m"]) for p in parts])
        self.normals, _ = directions(np.array([vector(p.get("normal", [1, 0, 0])) for p in parts]))
        self.spins = [Spin(p["spin"]) if "spin" in p else None for p in parts]
        self.table = AspectTable(model["aspect_table"]) if "aspect_table" in model else None
        self.phase = np.radians([p.get("phase_deg", 0) for p in parts])
        self.floor = np.array([p.get("floor_m2", 0) for p in parts], dtype=float)
        self.peak = np.array([p.get("lobe_m2", 0) for p in parts], dtype=float)
        width = np.radians([p.get("half_power_deg", 30) for p in parts])
        if (
            not np.isfinite([self.floor, self.peak, self.phase, width]).all()
            or np.any(self.floor < 0)
            or np.any(self.peak < 0)
            or np.any(width <= 0)
            or np.any(width > np.pi / 2)
            or not np.any(self.floor + self.peak > 0)
            or any(a and "normal" not in p for a, p in zip(self.peak, parts))
        ):
            raise ValueError("Invalid centre power, normal, phase or half-power width")
        self.width = width

    @classmethod
    def load(cls, path: Path, frequency):
        model = yaml.safe_load(path.read_text())
        if "rcs_grid" in model and "aspect_table" in model:
            raise ValueError("Choose either rcs_grid or aspect_table")
        grid = RcsGrid(path.parent / model["rcs_grid"], frequency) if "rcs_grid" in model else None
        return cls(model, grid)

    def centres(self, state):
        return self.offsets @ rotation(state.get("yaw", 0)).T + state["position"]

    def cross_sections(self, incident, outgoing, tx_deg, rx_deg, el_t, el_r):
        # Both vectors point away from the centre. The half-vector is the
        # specular normal, undefined at exact forward scatter (zero lobe).
        bisector = incident + outgoing
        length = np.linalg.norm(bisector, axis=1)
        cosine = np.sum(self.normals * bisector, axis=1) / np.maximum(length, 1e-12)
        error = np.arccos(cosine.clip(-1, 1))
        projected = np.maximum(0, np.sum(self.normals * incident, axis=1)) * np.maximum(
            0, np.sum(self.normals * outgoing, axis=1)
        )
        sigma = self.floor + self.peak * projected * np.exp2(-((error / self.width) ** 2))
        if self.table is not None or self.grid is not None:
            if not sigma.sum():
                raise ValueError("An aspect table needs nonzero centre weights")
            power = self.grid(tx_deg, el_t, rx_deg, el_r) if self.grid else self.table(tx_deg, rx_deg)
            sigma *= power / sigma.sum()
        return sigma

    def echoes(self, name, state, points, tx, rx, rx_velocity, wave, time, visible, link):
        """Return the visible paths and the pre-truncation RCS power budget."""
        rot = rotation(state.get("yaw", 0))
        origin = np.asarray(state["position"])
        look, _ = directions(np.array([tx, rx]) - origin)
        beta = math.degrees(math.acos(np.clip(look[0] @ look[1], -1, 1)))
        az_t, az_r = [math.degrees(math.atan2(v[1], v[0])) for v in look @ rot]
        ut, rt = directions(tx - points)
        ur, rr = directions(rx - points)
        el_t, el_r = [math.degrees(math.atan2(v[2], math.hypot(*v[:2]))) for v in look]
        sigma = self.cross_sections(ut @ rot, ur @ rot, az_t, az_r, el_t, el_r)
        velocity = np.array(state["velocity"]) + np.cross([0, 0, state.get("yaw_rate", 0)], points - origin)
        fd = (np.sum((ut + ur) * velocity, axis=1) - ur @ rx_velocity) / wave
        gain = wave * np.sqrt(sigma) / ((4 * math.pi) ** 1.5 * rt * rr)
        gain = gain * np.exp(1j * (self.phase - 2 * math.pi * (rt + rr) / wave))
        summary = dict(
            target=name,
            rx=link,
            tx_az_deg=az_t,
            rx_az_deg=az_r,
            tx_el_deg=el_t,
            rx_el_deg=el_r,
            bistatic_deg=beta,
            visible=int(visible.sum()),
            centres=len(points),
            total_m2=float(sigma.sum()),
            visible_m2=float(sigma[visible].sum()),
        )
        rays = []
        for i in np.flatnonzero(visible & (sigma > 0)):
            spin = self.spins[i]
            lines = [(0, 0.0, 1.0)]
            if spin:
                lines = spin.spectrum(
                    (ut[i] + ur[i]) @ rot, wave, time, state.get("roll_m", 0), state["velocity"] @ rot[:, 0]
                )
            base = dict(
                rx=link,
                delay=float((rt[i] + rr[i]) / C),
                aoa=angles(-ur[i]),
                aod=angles(-ut[i]),
                objects=[name],
                vertices=[points[i].tolist()],
                centre=self.names[i],
            )
            for harmonic, offset, weight in lines:
                path = dict(
                    base,
                    doppler=float(fd[i] + offset),
                    harmonic=harmonic,
                    rcs_m2=float(sigma[i] * abs(weight) ** 2),
                )
                rays.append((complex(gain[i] * weight), path))
        return rays, summary


def load_targets(params, directory, frequency):
    """Validate scattering resources once per model, sharing grids across targets."""
    models = {}
    targets = {}
    for name, item in params.get("objects", {}).items():
        if "leg_seconds" in item and (not math.isfinite(item["leg_seconds"]) or item["leg_seconds"] <= 0):
            raise ValueError("leg_seconds must be positive")
        for key in ("yaw_deg", "heading_offset_deg"):
            if key in item and not math.isfinite(item[key]):
                raise ValueError(f"{key} must be finite")
        if "scattering" not in item:
            continue
        path = directory / item["scattering"]
        if path not in models:
            models[path] = Target.load(path, frequency)
        targets[name] = models[path]
    if targets and any(params.get(key, "iso") != "iso" for key in ("tx_pattern", "rx_pattern")):
        raise ValueError("Scattering centres require iso TX and RX patterns")
    return targets
