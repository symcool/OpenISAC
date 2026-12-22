"""Exercise the RT presets with both sensing streams active and known UDP payloads."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import select
import socket
import struct
import subprocess
import sys
import time

if __name__ == "__main__":
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import yaml
import zmq
import numpy as np

from presets import URBAN
from timing import enough_snapshots, real_time


def peak_error(payload, info, mono, cfg):
    frame = cfg["ofdm_frame"]
    fs = cfg["rf_sampling"]["sample_rate"]
    symbols = frame["sensing_symbol_num"]
    nfft = frame["fft_size"]
    duration = symbols * cfg["sensing"]["symbol_stride"] * (nfft + frame["cp_length"]) / fs
    # Compare the strongest moving return to the vehicle's first reflection.
    rows = np.frombuffer(payload, dtype="<c8", offset=24 if mono else 0).reshape(-1, symbols, nfft)
    rd = np.fft.fft(np.fft.ifft(rows, axis=-1), axis=1)
    d, k = np.unravel_index(np.argmax(abs(rd[0])), rd[0].shape)
    p = next(p for p in info["paths"] if p["rx"] == int(mono) and p["objects"] == ["car"])
    delay = p["delay"]
    doppler = p["doppler"]
    if not mono:
        los = next(p for p in info["paths"] if not p["rx"] and not p["objects"])
        delay -= los["delay"]
        doppler -= los["doppler"]
    elif len(rows) > 1:
        az, zen = p["aoa"]
        spatial_bin = np.argmax(abs(np.fft.fft(rd[:, d, k])))
        count = len(rows)
        step = np.subtract(info["mono"][1], info["mono"][0])
        u = [np.cos(az) * np.sin(zen), np.sin(az) * np.sin(zen), np.cos(zen)]
        expected = count * np.dot(step, u) * cfg["downlink"]["center_freq"] / 299792458
        if abs((spatial_bin - expected + count / 2) % count - count / 2) > 1:
            raise RuntimeError("array peak outside one bin")
    # Interpolate the same Doppler cut to avoid rounding both the tracked
    # reference and the target to integer fast-time bins.
    spectrum = np.fft.fft(rows[0], axis=0)[d]
    fine = np.fft.ifft(spectrum, n=nfft * 8)
    refined = np.argmax(abs(fine)) / 8
    if abs(refined - delay * fs) > 0.8:
        print("large range residual", mono, info["time"], k, refined, delay * fs, flush=True)
    return [
        abs(refined - delay * fs),
        abs((float(d) - doppler * duration + symbols / 2) % symbols - symbols / 2),
    ]


def validate(args):
    bs, ue = (yaml.safe_load(path.read_text()) for path in (args.bs, args.ue))
    rx = bs["sensing"]["rx_channel_count"]
    ports = bs["network_output"]
    net = ue["network_output"]
    rt = bs["simulation"]["sionna_rt"]
    frame_span = bs["ofdm_frame"]["sensing_symbol_num"] * bs["sensing"]["symbol_stride"]
    command = [
        sys.executable,
        str(Path(__file__).with_name("run.py")),
        "--bs",
        str(args.bs),
        "--ue",
        str(args.ue),
        "--build",
        args.build,
        "--no-plots",
        "--seconds",
        str(args.seconds),
    ]
    if args.example and not args.replay:
        command += ["--example", args.example]
    if args.replay:
        command += ["--replay", args.replay]
    elif args.record:
        command += ["--record", args.record]
    with zmq.Context() as ctx, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.bind(("127.0.0.2", net["udp_output_port"]))
        udp.setblocking(False)
        subs = []
        for port in (ports["mono_sensing_port"], net["bi_sensing_port"], rt["truth_port"]):
            s = ctx.socket(zmq.SUB)
            s.subscribe(b"")
            s.connect(f"tcp://127.0.0.1:{port}")
            subs.append(s)
        req = ctx.socket(zmq.REQ)
        req.linger = 0
        req.connect(f"tcp://127.0.0.1:{rt['control_port']}")
        with subprocess.Popen(command, stdout=subprocess.PIPE, bufsize=0) as proc:
            try:
                first = proc.stdout.readline().decode().strip()
                print(first, flush=True)
                run = Path(first.split(" ", 2)[2])
                # Drain the 3.3 MB array frames throughout startup. Otherwise the
                # subscriber itself can stall the publisher and carry stale data
                # across the measurement boundary.
                while True:
                    for sub in subs:
                        while sub.poll(0):
                            sub.recv_multipart(copy=False)
                    if select.select([proc.stdout], [], [], 0.005)[0]:
                        line = proc.stdout.readline().decode()
                        if not line:
                            raise RuntimeError("Startup failure")
                        print(line.strip(), flush=True)
                        if "Measurement started" in line:
                            break
                t0 = next_send = time.monotonic()
                sent = set()
                received = set()
                mono = bi = bad = truth = 0
                event = None
                applied = False
                indices = []
                info = None
                errors = [[], []]
                urban = bool(args.example)
                active_links = set()
                visible = set()
                offsets = {role: (run / (role + ".log")).stat().st_size for role in ("BS", "UE")}
                end_offsets = None
                while proc.poll() is None:
                    t = time.monotonic()
                    if t - t0 >= args.seconds:
                        end_offsets = {role: (run / (role + ".log")).stat().st_size for role in offsets}
                        break
                    if t >= next_send and t - t0 < args.seconds - 0.5:
                        packet = struct.pack("<Q", len(sent)) + bytes(range(256)) * 3
                        udp.sendto(packet, ("127.0.0.2", ports["udp_input_port"]))
                        sent.add(packet)
                        next_send = t + 0.1
                    if not urban and not args.replay and t - t0 > args.seconds * 0.3 and event is None:
                        req.send_json({"name": "car", "velocity": [1.1, 0, 0]})
                        if not req.poll(2000):
                            raise TimeoutError("no motion acknowledgement")
                        event = req.recv_json()["effective_sample"]
                    try:
                        data = udp.recv(4096)
                        if data in sent:
                            received.add(data)
                        else:
                            bad += 1
                    except BlockingIOError:
                        pass
                    for i, s in enumerate(subs):
                        if not s.poll(1):
                            continue
                        msg = s.recv_multipart()[0]
                        if i < 2 and info and (mono if i == 0 else bi) % 20 == 0:
                            if urban:
                                # A moving single-van peak is not a reference for a multi-target scene.
                                samples = np.frombuffer(msg, dtype="<c8", offset=24 if i == 0 else 0)
                                if not np.isfinite(samples).all():
                                    raise ValueError("Nonfinite sensing output")
                                if np.any(samples):
                                    active_links.add(i)
                            else:
                                errors[i].append(peak_error(msg, info, i == 0, bs if i == 0 else ue))
                        if i == 0:
                            magic, n, size, mask, index = struct.unpack_from("!4sIIIQ", msg)
                            if (
                                (magic, n, mask) != (b"ASG1", rx, (1 << rx) - 1)
                                or len(msg) != 24 + rx * size
                                or size == 0
                            ):
                                raise ValueError("Invalid aggregate")
                            indices.append(index)
                            mono += 1
                        elif i == 1:
                            if len(msg) < 1024:
                                raise ValueError("Empty bistatic output")
                            bi += 1
                        else:
                            info = json.loads(msg)
                            truth += 1
                            if urban:
                                if info.get("truncated"):
                                    raise ValueError("Unexpected path truncation")
                                for link in info["scattering"]:
                                    if link["visible"]:
                                        visible.add((link["target"], link["rx"]))
                                    power = sum(
                                        p["rcs_m2"]
                                        for p in info["paths"]
                                        if p["rx"] == link["rx"] and p["objects"] == [link["target"]]
                                    )
                                    if not np.isclose(power, link["visible_m2"], rtol=1e-6, atol=1e-15):
                                        raise ValueError("RCS power budget mismatch")
                            if event is not None and info["sample"] >= event:
                                applied |= info["objects"]["car"]["velocity"][0] == 1.1
                proc.wait(timeout=30)
                print(proc.stdout.read().decode().strip())
                if proc.returncode:
                    raise RuntimeError("Launcher failed")
                stats = json.loads((run / "stats.json").read_text())
                hub = (run / "ChannelSimulator.log").read_text()
                warnings = [
                    line
                    for role in ("BS", "UE")
                    for line in (run / (role + ".log"))
                    .read_bytes()[offsets[role] : (end_offsets or {}).get(role)]
                    .decode(errors="replace")
                    .splitlines()
                    if any(
                        k.lower() in line.lower()
                        for k in (
                            "short send",
                            "shared_restart_begin",
                            "queue full",
                            "overflow",
                            "underflow",
                            "missing sensing sample",
                            "dropping outbound",
                            "hard-gate BLANK",
                        )
                    )
                ]
                maxima = [np.max(e, axis=0).tolist() if e else [999, 999] for e in errors]
                stats.update(
                    max_range_doppler_error_bins=maxima,
                    mono=mono,
                    bi=bi,
                    truth=truth,
                    sent=len(sent),
                    received=len(received),
                    bad=bad,
                    control_sample=event,
                    applied=applied,
                    warning_count=len(warnings),
                    mono_max_gap=max((y - x for x, y in zip(indices, indices[1:])), default=0),
                )
                if urban:
                    targets = ["drone"] if args.example == "urban_drone" else ["inbound", "outbound"]
                    links_ok = all((target, r) in visible for target in targets for r in (0, 1))
                    stats.pop("max_range_doppler_error_bins")
                    stats.update(
                        example=args.example,
                        active_streams=sorted(active_links),
                        visible_links=sorted(visible),
                    )
                print(json.dumps(stats), flush=True)
                (run / "validation.json").write_text(json.dumps(stats, indent=2) + "\n")
                if (
                    stats["seconds"] < args.seconds - 0.1
                    or not real_time(stats["ratio"])
                    or not enough_snapshots(
                        stats["updates"], stats["seconds"] * stats["ratio"], stats["update_rate_hz"]
                    )
                    or min(mono, bi, truth) < args.seconds * 15
                    or not sent
                    or sent != received
                    or bad
                    or (not urban and not args.replay and not applied)
                    or (urban and (not links_ok or len(active_links) != 2))
                    or warnings
                    or (not urban and max(map(max, maxima)) > 1)
                    or stats["mono_max_gap"] > frame_span
                    or any("late=" in line and "late=0" not in line for line in hub.splitlines())
                ):
                    raise RuntimeError("RT acceptance failed")
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=30)
                for s in [req, *subs]:
                    s.close(0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    config = Path(__file__).resolve().parents[2] / "config"
    parser.add_argument("--bs", type=Path, default=config / "BS_Sim_RT.yaml")
    parser.add_argument("--ue", type=Path, default=config / "UE_Sim_RT.yaml")
    parser.add_argument("--example", choices=URBAN)
    parser.add_argument("--build", default="build")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--record")
    parser.add_argument("--replay")
    validate(parser.parse_args())
