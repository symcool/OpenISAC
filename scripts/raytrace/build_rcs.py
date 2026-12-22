"""Generate a reciprocal VV physical-optics RCS grid from a triangular PLY."""

from __future__ import annotations

import argparse
import hashlib
import math
from pathlib import Path

import numpy as np

from scattering import C


def quadrature(triangles, edge_m):
    """Bisect the longest edge, then integrate on the subtriangle centroids."""
    pending = triangles
    pieces = []
    while len(pending):
        sides = pending - np.roll(pending, -1, axis=1)
        sizes = np.sum(sides * sides, axis=2)
        split = sizes.max(axis=1) > edge_m**2
        pieces.append(pending[~split])
        i = sizes[split].argmax(axis=1)
        a, b, c = pending[split][np.arange(len(i))[:, None], (i[:, None] + np.arange(3)) % 3].transpose(
            1, 0, 2
        )
        m = (a + b) / 2
        pending = np.concatenate([np.stack([a, m, c], axis=1), np.stack([m, b, c], axis=1)])
    pieces = np.concatenate(pieces)
    a, b, c = pieces.transpose(1, 0, 2)
    projected = np.cross(b - a, c - a) / 2
    area = np.linalg.norm(projected, axis=1)
    ok = area > 0
    return pieces[ok].mean(axis=1), projected[ok] / area[ok, None], area[ok]


def directions(azimuth, elevation):
    az, el = np.meshgrid(np.radians(azimuth), np.radians(elevation))
    x, y = np.cos(az.ravel()), np.sin(az.ravel())
    s, c = np.sin(el.ravel()), np.cos(el.ravel())
    return np.stack([c * x, c * y, s], axis=1), np.stack([-s * x, -s * y, c], axis=1)


def integrate(points, normals, areas, look, vertical, wave, visible):
    """Sum complex far fields before taking power. Both directions point outwards."""
    # Symmetrize the two VV projections of n x (k_inc x E_inc).
    vv = vertical @ vertical.T
    uv = look @ vertical.T
    kernel = []
    for u, v in zip(look.T, vertical.T):
        term = u[:, None] * vv - v[:, None] * uv
        kernel.append(term)
    field = np.zeros_like(vv, dtype=complex)
    for start in range(0, len(points), 4096):
        section = slice(start, start + 4096)
        pos, normal = points[section], normals[section]
        mask = visible(pos, look) & ((look @ normal.T) > 0)
        prop = np.exp((2j * math.pi / wave) * (look @ pos.T)).astype(np.complex64)
        # Only the incident field excites surface currents. A second
        # visibility mask on the outgoing wave would erase forward scatter.
        prop *= np.sqrt(areas[section])
        incident = prop * mask
        for weight, n in zip(kernel, normal.T):
            # Transpose (without conjugation) adds the incident and return phases.
            field += weight * ((incident * n.astype(np.float32)) @ prop.T)
    return (4 * math.pi / wave**2) * abs((field + field.T) / 2) ** 2


def simulate(mesh, frequency, az, el, resolution, variant):
    import mitsuba as mi

    mi.set_variant(variant)
    scene = mi.load_dict({"type": "scene", "target": {"type": "ply", "filename": str(mesh.resolve())}})
    params = mi.traverse(scene.shapes()[0])
    vertices = np.asarray(params["vertex_positions"], dtype=float).reshape(-1, 3)
    triangles = vertices[np.asarray(params["faces"]).reshape(-1, 3)]
    wave = C / frequency
    points, normals, areas = quadrature(triangles, wave / resolution)
    look, vertical = directions(az, el)
    print(mesh.name, "surface samples", len(points), "directions", len(look), flush=True)

    def visible(pos, look):
        # An outward ray must clear every other part of the target.
        result = np.empty((len(look), len(pos)), dtype=bool)
        for i in range(0, len(look), 128):
            rays = look[i : i + 128]
            d = mi.Vector3f(np.repeat(rays, len(pos), axis=0).T.copy())
            o = mi.Point3f(np.tile(pos, (len(rays), 1)).T.copy())
            hit = scene.ray_test(mi.Ray3f(o + 1e-5 * d, d))
            result[i : i + 128] = ~np.asarray(hit).reshape(-1, len(pos))
        return result

    return integrate(points, normals, areas, look, vertical, wave, visible)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mesh", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--frequency", type=float, default=2.4e9)
    parser.add_argument("--az-step", type=int, default=3)
    parser.add_argument("--elevation", type=float, nargs="+", required=True)
    parser.add_argument(
        "--resolution",
        type=float,
        default=4,
        help="Divide wavelength by this value to get the maximum edge length",
    )
    parser.add_argument("--variant", default="llvm_ad_mono_polarized")
    args = parser.parse_args()
    el = np.array(args.elevation)
    if (
        not 1 <= args.az_step <= 180
        or 360 % args.az_step
        or len(el) < 2
        or not np.all(np.diff(el) > 0)
        or not np.all(abs(el) < 90)
        or not np.isfinite([args.frequency, args.resolution]).all()
        or args.frequency <= 0
        or args.resolution < 2
    ):
        parser.error("Use a positive frequency, resolution >=2 and a sorted angular grid")
    az = np.arange(0, 360, args.az_step)
    sigma = simulate(args.mesh, args.frequency, az, el, args.resolution, args.variant)
    upper = sigma[np.triu_indices(len(sigma))]
    db = (10 * np.log10(np.maximum(upper, 1e-20))).astype(np.float16)
    np.savez_compressed(
        args.out,
        frequency_hz=args.frequency,
        polarization="VV",
        method="PEC-PO",
        mesh_sha256=hashlib.sha256(args.mesh.read_bytes()).hexdigest(),
        resolution=args.resolution,
        azimuth_deg=az,
        elevation_deg=el,
        upper_dbsm=db,
    )
    print(args.out, "dBsm percentiles", np.percentile(db.astype(float), [0, 10, 50, 90, 100]), flush=True)


if __name__ == "__main__":
    main()
