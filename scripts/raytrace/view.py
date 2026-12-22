"""Inspect propagation geometry and change object motion in a running RT session."""

from __future__ import annotations

import argparse
import itertools
import json

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.ticker import MaxNLocator
from matplotlib.widgets import Button, TextBox
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
import zmq


def draw(ax, panel, state):
    ax.clear()
    ax.set_xlabel("x (m)", labelpad=16)
    ax.set_ylabel("y (m)", labelpad=12)
    ax.set_zlabel("z (m)")
    for axis in (ax.yaxis, ax.zaxis):
        axis.set_major_locator(MaxNLocator(4))
    objects = state["objects"]
    strongest = sorted(state["paths"], key=lambda p: -p["gain_db"])[:10]
    # Frame the links, so a long wall or large imported mesh doesn't hide the radios.
    focus = np.array(
        [state["bs"], *state["mono"], *(v["position"] for v in objects.values())]
        + [p for path in strongest for p in path["vertices"]]
    )
    margin = np.maximum(0.12 * np.ptp(focus, axis=0), [3, 3, 2])
    lower, upper = focus.min(axis=0) - margin, focus.max(axis=0) + margin
    for name, limits in state["bounds"].items():
        lo, hi = np.asarray(limits)
        center = np.array(objects[name]["position"]) if name in objects else (lo + hi) / 2
        half = (hi - lo) / 2
        lo, hi = np.maximum(center - half, lower), np.minimum(center + half, upper)
        if np.any(lo > hi):
            continue
        corners = np.array(list(itertools.product(*zip(lo, hi))))
        faces = [
            corners[list(ids)]
            for ids in ((0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5))
        ]
        ax.add_collection3d(
            Poly3DCollection(faces, facecolors="#ff9933" if name in objects else "#64748b", alpha=0.28)
        )
    for name, pos in [("BS", state["bs"])] + [(k, v["position"]) for k, v in objects.items()]:
        ax.scatter(*pos, s=38, color="#0f172a")
        ax.text(pos[0], pos[1], pos[2] + 0.14 * (upper[2] - lower[2]), name, weight="bold")
    if state["mono"]:
        ax.scatter(*np.array(state["mono"]).T, c="#0f766e", s=15)
    text = [f"Time   {state['time']:8.2f} s", "", "Link   Delay/ns  Doppler/Hz   Gain/dB"]
    for p in strongest:
        r = p["rx"]
        dst = state["mono"][r - 1] if r else objects["ue"]["position"]
        points = np.array([state["bs"], *p["vertices"], dst])
        ax.plot(
            *points.T, color="#0f766e" if r else "#2563eb", alpha=np.clip(1.6 + p["gain_db"] / 100, 0.1, 1)
        )
        text.append(
            f"{'RX' + str(r) if r else 'UE':<5} {p['delay'] * 1e9:9.2f} {p['doppler']:11.2f} {p['gain_db']:9.1f}"
        )
    for name, v in objects.items():
        distance = np.linalg.norm(np.array(v["position"]) - state["bs"])
        text.append(f"\n{name}  {distance:.1f} m  {np.linalg.norm(v['velocity']):.2f} m/s")
    panel.set_text("\n".join(text))
    ax.set(xlim=(lower[0], upper[0]), ylim=(lower[1], upper[1]), zlim=(lower[2], upper[2]))
    ax.set_box_aspect(np.maximum(upper - lower, np.max(upper - lower) * 0.24))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--truth-port", type=int, default=10004)
    parser.add_argument("--control-port", type=int, default=10003)
    parser.add_argument("--png", help="Save one frame and exit")
    args = parser.parse_args()
    ctx = zmq.Context.instance()
    sub = ctx.socket(zmq.SUB)
    sub.subscribe(b"")
    sub.setsockopt(zmq.CONFLATE, 1)
    sub.connect(f"tcp://127.0.0.1:{args.truth_port}")
    fig = plt.figure(figsize=(13, 7))
    fig.text(0.055, 0.92, "OpenISAC   /   Sionna RT", size=17, weight="bold", color="#0f172a")
    fig.text(0.055, 0.87, "Downlink + bistatic", color="#2563eb", weight="bold")
    fig.text(0.21, 0.87, "Monostatic", color="#0f766e", weight="bold")
    ax = fig.add_axes([0.0, 0.17, 0.62, 0.78], projection="3d")
    ax.view_init(elev=32, azim=115)
    ax.patch.set_alpha(0)
    panel = fig.text(0.61, 0.9, "Waiting for scene", va="top", fontfamily="monospace")
    status = fig.text(
        0.08, 0.04, "Enter x y z in metres or m/s. Leave position blank to continue the trajectory."
    )
    target = TextBox(fig.add_axes([0.08, 0.10, 0.12, 0.05]), "Object ", "car")
    position = TextBox(fig.add_axes([0.30, 0.10, 0.20, 0.05]), "Position ")
    velocity = TextBox(fig.add_axes([0.59, 0.10, 0.20, 0.05]), "Velocity ")
    button = Button(fig.add_axes([0.82, 0.10, 0.12, 0.05]), "Apply")

    def submit(_):
        try:
            command = {"name": target.text}
            for name, value in (("position", position.text), ("velocity", velocity.text)):
                if value.strip():
                    command[name] = [float(x) for x in value.replace(",", " ").split()]
            with ctx.socket(zmq.REQ) as req:
                req.linger = 0
                req.connect(f"tcp://127.0.0.1:{args.control_port}")
                req.send_json(command)
                status.set_text(json.dumps(req.recv_json()) if req.poll(1000) else "Control timeout")
        except ValueError as exc:
            status.set_text(str(exc))

    button.on_clicked(submit)

    def update(_):
        if sub.poll(0):
            draw(ax, panel, sub.recv_json())

    if args.png:
        if not sub.poll(30000):
            raise TimeoutError("Missing truth stream")
        update(0)
        fig.savefig(args.png)
    else:
        fig.animation = FuncAnimation(fig, update, interval=200, cache_frame_data=False)
        plt.show()


if __name__ == "__main__":
    main()
