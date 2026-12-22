"""Physical scene evaluation. Replay does not import Mitsuba or Sionna."""

from __future__ import annotations

import io
import math
from pathlib import Path

import numpy as np
import yaml

from bridge import PATH
from scattering import C, load_targets, rotation, vector


def pose(item, t, tx, commands):
    """Evaluate a bounded leg in simulation time, rebasing on manual edits."""
    vel = vector(item.get("velocity", [0, 0, 0]))
    elapsed = t - item.get("epoch", 0)
    dt = elapsed
    reverse = False
    if "leg_seconds" in item:
        leg = float(item["leg_seconds"])
        if not math.isfinite(leg) or leg <= 0:
            raise ValueError("leg_seconds must be positive")
        dt %= 2 * leg
        reverse = dt >= leg
        if reverse:
            dt = 2 * leg - dt
    pos = vector(item["position"]) + vel * dt
    if reverse:
        vel = -vel
    yaw = math.radians(item.get("yaw_deg", 0))
    roll = item.get("roll_m", 0)
    if "heading_offset_deg" in item:
        offset = math.radians(item["heading_offset_deg"])
        roll += elapsed * math.hypot(*vel[:2]) * math.cos(offset)
        if np.any(vel[:2]):
            yaw = math.atan2(vel[1], vel[0]) + offset
    else:
        roll += (pos - item["position"]) @ rotation(yaw)[:, 0]
    for cmd in commands:
        pos = vector(cmd.get("position", pos))
        vel = vector(cmd.get("velocity", vel))
        if "heading_offset_deg" in item and np.any(vel[:2]):
            yaw = math.atan2(vel[1], vel[0]) + offset
        item.pop("leg_seconds", None)
        item.update(position=pos.tolist(), velocity=vel.tolist(), epoch=t, roll_m=float(roll))
        if "heading_offset_deg" in item:
            item["yaw_deg"] = math.degrees(yaw)
    state = dict(position=pos.tolist(), velocity=vel.tolist())
    if item.get("face_bs"):
        x, y = (tx - pos)[:2]
        yaw = math.atan2(y, x)
        state["yaw_rate"] = float((y * vel[0] - x * vel[1]) / max(x * x + y * y, 1e-12))
    if item.get("face_bs") or "heading_offset_deg" in item or "yaw_deg" in item or "scattering" in item:
        state["yaw"] = yaw
    if "scattering" in item:
        state["roll_m"] = float(roll)
    return state


class Tracer:
    def __init__(self, config, base: Path, channels):
        import mitsuba as mi

        mi.set_variant(config["simulation"]["sionna_rt"].get("variant", "cuda_ad_mono_polarized"))
        from sionna import rt

        self.opt = config["simulation"]["sionna_rt"]
        scenario = base / self.opt["scenario"]
        self.scenario = yaml.safe_load(scenario.read_text())
        params = self.scenario
        self.motion = dict(params.get("objects", {}))
        self.fc = config["downlink"]["center_freq"]
        self.targets = load_targets(params, scenario.parent, self.fc)
        self.motion["ue"] = params["ue"]
        self.scene = scene = rt.load_scene(str(base / self.opt["scene"]), merge_shapes=False)
        scene.frequency = self.fc
        scene.tx_array = rt.PlanarArray(
            num_rows=1, num_cols=1, pattern=params.get("tx_pattern", "iso"), polarization="V"
        )
        scene.rx_array = rt.PlanarArray(
            num_rows=1, num_cols=1, pattern=params.get("rx_pattern", "iso"), polarization="V"
        )
        self.tx = vector(params["bs"])
        scene.add(
            rt.Transmitter(name="bs", position=self.tx.tolist(), orientation=params.get("tx_orientation"))
        )
        scene.add(
            rt.Receiver(
                name="ue", position=params["ue"]["position"], orientation=params["ue"].get("orientation")
            )
        )
        self.rx = vector(params["mono_rx"])
        self.n = channels
        self.synthetic = self.opt.get("synthetic_array", True)
        self.axis = vector(params.get("array_axis", [0, 1, 0]))
        if abs(np.linalg.norm(self.axis) - 1) > 1e-6:
            raise ValueError("array_axis must be a unit vector")
        self.spacing = config["simulation"].get("array_spacing_m", 0)
        if self.spacing <= 0:
            self.spacing = config["simulation"].get("array_spacing_lambda", 0.5) * C / self.fc
        self.receivers = [(self.rx + i * self.spacing * self.axis).tolist() for i in range(channels)]
        for i, position in enumerate(self.receivers[:1] if self.synthetic else self.receivers):
            if np.linalg.norm(self.tx - position) < 1e-5:
                raise ValueError("Separate BS TX and RX physically")
            scene.add(
                rt.Receiver(name=f"mono{i}", position=position, orientation=params.get("rx_orientation"))
            )
        self.ids = {int(obj.object_id): name for name, obj in scene.objects.items()}
        if missing := self.targets.keys() - scene.objects.keys():
            raise ValueError(f"Missing scattering meshes: {sorted(missing)}")
        self.last_yaw = {}
        self.solver = rt.PathSolver()
        self.options = {
            k: self.opt[k]
            for k in (
                "max_depth",
                "samples_per_src",
                "synthetic_array",
                "los",
                "specular_reflection",
                "diffuse_reflection",
                "refraction",
                "diffraction",
                "seed",
            )
            if k in self.opt
        }
        self.options["max_num_paths_per_src"] = self.opt.get("solver_capacity", 65536)
        self.limits = self.opt["max_paths_per_link"]
        self.extents = {}
        for name, obj in scene.objects.items():
            box = obj.mi_mesh.bbox()
            self.extents[name] = [np.asarray(v).reshape(3).tolist() for v in (box.min, box.max)]
        print(f"Sionna RT {rt.__version__} {mi.variant()} objects={self.ids}", flush=True)

    def geometry(self):
        """Export the same transformed mesh vertices used for ray tracing, once per run."""
        import mitsuba as mi

        arrays = {"names": np.asarray(list(self.scene.objects), dtype=str)}
        for i, (name, obj) in enumerate(self.scene.objects.items()):
            params = mi.traverse(obj.mi_mesh)
            vertices = np.asarray(params["vertex_positions"], dtype="<f4").reshape(-1, 3)
            arrays[f"v{i}"] = vertices - np.asarray(obj.position, dtype="<f4").reshape(3)
            arrays[f"f{i}"] = np.asarray(params["faces"], dtype="<u4").reshape(-1, 3)
        out = io.BytesIO()
        np.savez(out, **arrays)
        return out.getvalue()

    def snapshot(self, sample, fs, commands):
        t = sample / fs
        truth = dict(
            sample=sample,
            time=t,
            bs=self.tx.tolist(),
            mono=self.receivers,
            objects={},
            events=commands,
            paths=[],
            bounds=self.extents,
        )
        for command in commands:
            name = command["name"]
            if name not in self.motion:
                # An initially static mesh can be moved by its XML object name.
                center = np.mean(self.extents[name], axis=0)
                self.motion[name] = dict(position=center.tolist())
        for name, item in self.motion.items():
            device = self.scene.get(name)
            if device is None:
                raise ValueError(f"Unknown scene object {name}")
            state = pose(item, t, self.tx, [cmd for cmd in commands if cmd["name"] == name])
            device.position = state["position"]
            device.velocity = state["velocity"]
            if "yaw" in state and self.last_yaw.get(name) != state["yaw"]:
                device.orientation = [state["yaw"], 0.0, 0.0]
                self.last_yaw[name] = state["yaw"]
            truth["objects"][name] = state

        receivers = [
            truth["objects"]["ue"]["position"],
            *(self.receivers[:1] if self.synthetic else self.receivers),
        ]
        links = [[] for _ in receivers]
        self._environment(links, truth)
        if self.targets:
            self._targets(links, truth, np.asarray(receivers))
        packet = bytearray()
        for r, rays in enumerate(links):
            if len(rays) > self.limits:
                truth["truncated"] = True
                rays.sort(key=lambda pair: -abs(pair[0]))
            for gain, path in rays[: self.limits]:
                phi, theta = path["aoa"]
                direction = [
                    math.cos(phi) * math.sin(theta),
                    math.sin(phi) * math.sin(theta),
                    math.cos(theta),
                ]
                step = 2 * math.pi * self.spacing * self.fc / C * np.dot(direction, self.axis)
                for k in range(self.n if r and self.synthetic else 1):
                    a = gain * np.exp(1j * k * step)
                    packet.extend(PATH.pack(r + k, path["delay"], path["doppler"], a.real, a.imag))
                path["gain_db"] = 20 * math.log10(abs(gain))
                truth["paths"].append(path)
        return bytes(packet), truth

    def _targets(self, links, truth, receivers):
        """Trace both legs to every centre in one Mitsuba intersection batch."""
        import drjit as dr
        import mitsuba as mi

        objects = truth["objects"]
        groups = {name: model.centres(objects[name]) for name, model in self.targets.items()}
        points = np.concatenate(list(groups.values()))
        ids = np.concatenate(
            [
                np.full(len(v), int(self.scene.objects[name].object_id), dtype=np.uint32)
                for name, v in groups.items()
            ]
        )
        origins = np.vstack([self.tx, receivers])[:, None, :]
        delta = points - origins
        start = np.broadcast_to(origins, delta.shape).reshape(-1, 3)
        ray = mi.Ray3f(mi.Point3f(start.T.copy()), mi.Vector3f(delta.reshape(-1, 3).T.copy()))
        ray.maxt = 1 - 1e-5
        hit = self.scene.mi_scene.ray_intersect_preliminary(ray)
        first = np.asarray(dr.reinterpret_array(mi.UInt32, hit.shape)).reshape(-1, len(points))
        blocked = np.asarray(hit.is_valid()).reshape(first.shape) & (first != ids)
        truth["scattering"] = []
        index = 0
        for name, centres in groups.items():
            mask = blocked[:, index : index + len(centres)]
            index += len(centres)
            for r, rx in enumerate(receivers):
                vel = objects["ue"]["velocity"] if r == 0 else [0, 0, 0]
                rays, summary = self.targets[name].echoes(
                    name,
                    objects[name],
                    centres,
                    self.tx,
                    rx,
                    vel,
                    C / self.fc,
                    truth["time"],
                    ~(mask[0] | mask[r + 1]),
                    r,
                )
                summary.update(tx_blocked=int(mask[0].sum()), rx_blocked=int(mask[r + 1].sum()))
                truth["scattering"].append(summary)
                links[r].extend(rays)

    def _environment(self, links, truth):
        paths = self.solver(self.scene, **self.options)
        gains, delays = paths.cir(normalize_delays=False, out_type="numpy")
        if not gains.size:
            return
        n_rx = gains.shape[0]
        gains = gains.reshape(n_rx, -1)
        delays = delays.reshape(n_rx, -1)
        fd, az, zen, az_tx, zen_tx = [
            np.asarray(x).reshape(n_rx, -1)
            for x in (paths.doppler, paths.phi_r, paths.theta_r, paths.phi_t, paths.theta_t)
        ]
        ids = np.asarray(paths.objects).reshape(-1, n_rx, gains.shape[1])
        vertices = np.asarray(paths.vertices).reshape(-1, n_rx, gains.shape[1], 3)
        for r in range(n_rx):
            selected = 0
            for j in np.argsort(-abs(gains[r])):
                delay = float(delays[r, j])
                gain = complex(gains[r, j])
                if delay < 0 or not gain:
                    continue
                if not np.isfinite([delay, gain.real, gain.imag, fd[r, j]]).all():
                    raise ValueError("Nonfinite Sionna path")
                valid = ids[:, r, j] != 0xFFFFFFFF
                objects = [self.ids.get(int(i), str(i)) for i in ids[valid, r, j]]
                # The same target mesh still blocks rays, but its returns are
                # represented once by its coherent scattering centres.
                if any(name in self.targets for name in objects):
                    continue
                if r and not objects and not self.opt.get("direct_leakage", False):
                    continue
                if selected == self.limits:
                    truth["truncated"] = True
                    break
                selected += 1
                phi = float(az[r, j])
                theta = float(zen[r, j])
                links[r].append(
                    (
                        gain,
                        dict(
                            rx=r,
                            delay=delay,
                            doppler=float(fd[r, j]),
                            aoa=[phi, theta],
                            aod=[float(az_tx[r, j]), float(zen_tx[r, j])],
                            objects=objects,
                            vertices=vertices[valid, r, j].tolist(),
                        ),
                    )
                )
