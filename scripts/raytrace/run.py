"""Launch the shared-memory air, BS and UE in a fresh working directory."""

from __future__ import annotations

import argparse
from collections import deque
import contextlib
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time

# Keep small NumPy geometry operations from competing with BS and UE threads.
if __name__ == "__main__":
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np
import yaml
import zmq

from presets import URBAN, select_example
from bridge import Bridge, Recording
from scene import Tracer, vector
from timing import real_time
from viewers import close_viewer, enabled_viewers, launch_viewer

ROOT = Path(__file__).resolve().parents[2]


def stop(children):
    for child in reversed(children[1:]):
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
    for child in reversed(children):
        if child is children[0] and child.poll() is None:
            child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
    if children and children[0].returncode not in (0, -signal.SIGINT):
        raise RuntimeError(f"ChannelSimulator stopped with status {children[0].returncode}")


def control(socket, tracer, pending, sample, geometry):
    if not socket.poll(0):
        return
    try:
        cmd = socket.recv_json()
        if cmd == {"query": "geometry"}:
            socket.send(geometry)
            return
        if (
            tracer is None
            or not isinstance(cmd, dict)
            or (cmd.get("name") not in tracer.motion and cmd.get("name") not in tracer.extents)
        ):
            raise ValueError("Unknown target or read-only replay")
        if not ({"position", "velocity"} & cmd.keys()):
            raise ValueError("Supply position or velocity")
        item = {"name": cmd["name"]}
        for key in ("position", "velocity"):
            if key in cmd:
                item[key] = vector(cmd[key]).tolist()
        pending.append(item)
        socket.send_json({"effective_sample": sample})
    except (TypeError, ValueError) as exc:
        socket.send_json({"error": str(exc)})


def run(args, stack):
    bs = yaml.safe_load(args.bs.read_text())
    ue = yaml.safe_load(args.ue.read_text())
    sim = bs["simulation"]
    opt = sim["sionna_rt"]
    if args.example:
        select_example(opt, args.example)
        sim["channel_model"] = "sionna_rt"
    rec = sim["recording"]
    if any(c["radio"]["radio_backend"] != "sim" for c in (bs, ue)):
        raise ValueError("Both radio backends must be sim")
    if sim["channel_model"] not in ("sionna_rt", "replay"):
        raise ValueError("Use ChannelSimulator directly for the analytic model")
    fs = bs["rf_sampling"]["sample_rate"]
    fc = bs["downlink"]["center_freq"]
    if fs != ue["rf_sampling"]["sample_rate"] or fc != ue["downlink"]["center_freq"]:
        raise ValueError("BS and UE clock or carrier mismatch")
    if args.session:
        sim["session"] = args.session
    ue["simulation"]["session"] = sim["session"]
    channels = bs["sensing"]["rx_channel_count"] if sim["enable_sensing_rx"] else 0
    period = round(fs / opt["update_rate_hz"])
    if args.record or args.replay:
        sim["channel_model"] = "replay" if args.replay else "sionna_rt"
        rec.update(file=str(args.record or args.replay), enabled=bool(args.record))
    replay = sim["channel_model"] == "replay"
    if args.backend:
        sim["channel_engine"]["backend"] = args.backend
    if not replay:
        # CUDA_VISIBLE_DEVICES remaps the chosen device to logical index 0.
        device = sim["channel_engine"].get("gpu_device", 0)
        visible = os.environ.get("CUDA_VISIBLE_DEVICES")
        if visible and device >= 0:
            os.environ["CUDA_VISIBLE_DEVICES"] = visible.split(",")[device]
        elif visible is None:
            os.environ["CUDA_VISIBLE_DEVICES"] = str(device)
        sim["channel_engine"]["gpu_device"] = 0
    directory = Path(tempfile.mkdtemp(prefix="openisac-rt-"))
    print(f"Run directory {directory}", flush=True)
    air = Bridge(
        sim["session"],
        fs,
        fc,
        channels + 1,
        period,
        opt["max_paths_per_link"],
        opt.get("prefetch_snapshots", 8),
    )
    stack.callback(air.close)
    ctx = stack.enter_context(zmq.Context())
    rep = stack.enter_context(ctx.socket(zmq.REP))
    pub = stack.enter_context(ctx.socket(zmq.PUB))
    for sock, key in ((rep, "control_port"), (pub, "truth_port")):
        sock.linger = 0
        sock.bind(f"tcp://127.0.0.1:{opt[key]}")
    tracer = None if replay else Tracer(bs, args.bs.resolve().parent, channels)
    geometry = tracer.geometry() if tracer else b""
    record = None
    if replay or rec["enabled"]:
        record = Recording(rec["file"], bs, channels + 1, period, replay)
        stack.callback(record.file.close)
        if replay and "geometry" in record.file:
            geometry = record.file["geometry"][()].tobytes()
        elif not replay:
            record.file.create_dataset("geometry", data=np.frombuffer(geometry, dtype="u1"))
    if rec.get("record_iq"):
        rec["file"] = str(Path(rec["file"]).resolve())
    for role, config in (("BS", bs), ("UE", ue)):
        (directory / f"{role}.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
    children = []
    stack.callback(stop, children)

    def launch(name):
        log = stack.enter_context((directory / (name + ".log")).open("w"))
        env = os.environ.copy()
        env.setdefault("OMP_NUM_THREADS", "4")
        if name != "ChannelSimulator":
            # A successful MCL_FUTURE with a small finite limit prevents
            # subsequent thread creation. SIM clients don't require locked RAM.
            cmd = ["prlimit", "--memlock=0:0", "--", str(args.build.resolve() / name)]
        else:
            cmd = [str(args.build.resolve() / name)]
        children.append(
            subprocess.Popen(
                cmd, cwd=directory, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True
            )
        )

    ctrl = air.path.with_suffix(".ctrl")
    pending = []
    states = {}
    elapsed = deque(maxlen=72000)
    updates = 0
    last = -1
    started = None
    origin = None
    end = None
    warm = None
    while True:
        for p in children:
            if p.poll() is not None:
                raise RuntimeError(f"{p.args[-1]} exited with {p.returncode}, see {directory}")
        control(rep, tracer, pending, air.sent * period, geometry)
        if end is None and air.ready():
            tick = time.monotonic()
            if replay:
                pair = record.read(air.sent)
                if pair is None:
                    end = (air.sent - 1) * period
                    continue
                packet, state = pair
                if state["sample"] != air.sent * period:
                    raise ValueError("Non-contiguous recording")
            else:
                packet, state = tracer.snapshot(air.sent * period, fs, pending)
                pending = []
            if record and not replay:
                record.append(packet, state)
            if air.sent >= air.slots:
                updates += 1
                elapsed.append(1e3 * (time.monotonic() - tick))
            states[air.sent] = state
            air.publish(packet)
        else:
            time.sleep(0.001)
        if not children and (air.sent >= air.slots or end is not None):
            launch("ChannelSimulator")
            timeout = time.monotonic() + 30
            while not ctrl.exists():
                if children[0].poll() is not None or time.monotonic() > timeout:
                    raise RuntimeError(f"Simulator startup failed, see {directory}")
                time.sleep(0.02)
            if not args.air_only:
                if sim["enable_comm_rx"] or sim["enable_uplink"]:
                    launch("UE")
                launch("BS")
                if not args.no_plots and (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
                    for key in enabled_viewers(bs, ue):
                        config_path = directory / ("BS.yaml" if key == "mono" else "UE.yaml")
                        stack.callback(close_viewer, launch_viewer(key, config_path, args.viewer_python))
            started = time.monotonic()
            print(f"Ready session={sim['session']} rate={fs} outputs={channels + 1}", flush=True)
        if not children:
            continue
        sample = struct.unpack_from("<Q", ctrl.read_bytes(), 16)[0]
        if not sample:
            if not args.air_only and time.monotonic() - started > 60:
                raise RuntimeError(f"TX clock did not start, see {directory}")
            continue
        if origin is None:
            with air.path.with_suffix(".tx").open("rb") as tx:
                origin = struct.unpack_from("<q", tx.read(24), 16)[0]
        relative = sample - origin
        index = relative // period
        while last < index and last + 1 in states:
            last += 1
            pub.send_json(states.pop(last))
        if warm is None and relative >= fs * args.warmup:
            warm = (time.monotonic(), relative)
            elapsed.clear()
            updates = 0
            print("Measurement started", flush=True)
        if end is not None and relative >= end:
            break
        if warm and args.seconds and time.monotonic() - warm[0] >= args.seconds:
            break
        if (
            not args.air_only
            and args.seconds
            and time.monotonic() - started > args.seconds + args.warmup + 90
        ):
            raise RuntimeError("Simulation clock stalled")
    if args.seconds and not warm:
        raise RuntimeError("Recording ended before warmup completed")
    if warm:
        duration = time.monotonic() - warm[0]
        stats = {
            "seconds": duration,
            "ratio": (relative - warm[1]) / fs / duration,
            "updates": updates,
            "trace_ms_p50_p99_max": np.percentile(elapsed, [50, 99, 100]).tolist() if elapsed else [],
        }
        stats["realtime"] = real_time(stats["ratio"])
        stats["update_rate_hz"] = fs / period
        print(json.dumps(stats), flush=True)
        (directory / "stats.json").write_text(json.dumps(stats, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--example", choices=URBAN)
    parser.add_argument("--bs", type=Path, default=ROOT / "config/BS_Sim_RT.yaml")
    parser.add_argument("--ue", type=Path, default=ROOT / "config/UE_Sim_RT.yaml")
    parser.add_argument("--build", type=Path, default=ROOT / "build")
    parser.add_argument("--backend", choices=("cpu", "cuda", "auto"))
    parser.add_argument("--air-only", action="store_true")
    parser.add_argument("--no-plots", action="store_true", help="Disable automatic fast sensing windows")
    parser.add_argument("--viewer-python", default="python3", help="Python with PyQt6 and pyqtgraph")
    parser.add_argument("--session")
    parser.add_argument("--seconds", type=float, default=0)
    parser.add_argument("--warmup", type=float, default=2)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--record", type=Path)
    group.add_argument("--replay", type=Path)
    args = parser.parse_args()
    if args.example and args.replay:
        parser.error("--example selects a live scene and cannot be combined with --replay")
    local = args.build.resolve() / "optix/local"
    if (local / "libnvoptix.so.1").exists() and str(local) not in os.environ.get("LD_LIBRARY_PATH", "").split(
        ":"
    ):
        import sys

        os.environ["LD_LIBRARY_PATH"] = os.pathsep.join(
            filter(None, (str(local), os.environ.get("LD_LIBRARY_PATH")))
        )
        os.execv(sys.executable, [sys.executable, *sys.argv])
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    with contextlib.ExitStack() as stack:
        run(args, stack)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
