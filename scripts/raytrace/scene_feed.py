"""Nonblocking scene-only subscription and local Sionna control channel."""

from __future__ import annotations

import io
import time

import numpy as np
import zmq


class SceneFeed:
    def __init__(self, rt):
        self.control = f"tcp://127.0.0.1:{rt['control_port']}"
        self.ctx = zmq.Context.instance()
        self.sub = self.ctx.socket(zmq.SUB)
        self.sub.setsockopt(zmq.SUBSCRIBE, b"")
        self.sub.setsockopt(zmq.CONFLATE, 1)
        self.sub.connect(f"tcp://127.0.0.1:{rt['truth_port']}")
        self.truth = (0.0, {})
        self.geometry = None
        self.pending = []

    def send(self, command):
        if len(self.pending) >= 8:
            return False
        req = self.ctx.socket(zmq.REQ)
        req.connect(self.control)
        req.send_json(command)
        self.pending.append((req, time.monotonic() + 2.0, "query" in command))
        return True

    def poll(self, now):
        if self.sub.poll(0):
            state = self.sub.recv_json()
            if not self.truth[1] or state["sample"] < self.truth[1]["sample"]:
                self.geometry = None
            self.truth = now, state
        response = None
        for item in self.pending.copy():
            req, deadline, mesh = item
            ready = req.poll(0)
            if not ready and now < deadline:
                continue
            self.pending.remove(item)
            try:
                if mesh and ready:
                    data = req.recv()
                    geometry = {}
                    if data.startswith(b"PK"):
                        with np.load(io.BytesIO(data), allow_pickle=False) as arrays:
                            for j, name in enumerate(arrays["names"]):
                                geometry[str(name)] = (arrays[f"v{j}"], arrays[f"f{j}"])
                    self.geometry = geometry
                elif not mesh:
                    response = req.recv_json() if ready else {"error": "控制请求超时"}
            finally:
                req.close(0)
        if self.geometry is None and self.truth[1] and not any(item[2] for item in self.pending):
            self.send({"query": "geometry"})
        return response

    def close(self):
        for req, _, _ in self.pending:
            req.close(0)
        self.pending.clear()
        self.sub.close(0)
