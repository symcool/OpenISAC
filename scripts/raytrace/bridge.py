"""Bounded local SPSC snapshot exchange. See include/RayChannel.hpp for the wire layout."""

from __future__ import annotations

import fcntl
import json
import os
from pathlib import Path
import re
import struct

import h5py
import numpy as np

HEADER = struct.Struct("<QQQQddIIQ")
PATH = struct.Struct("<Iffff")
MAGIC = 0x314E4F495341494F


class Bridge:
    def __init__(self, session, fs, fc, outputs, period, limit, slots=8):
        if not re.fullmatch(r"[A-Za-z0-9_.-]+", session):
            raise ValueError("Invalid simulation session")
        self.path = Path("/dev/shm") / (session + ".rays")
        if self.path.with_suffix(".ctrl").exists():
            raise RuntimeError(f"Simulator session already exists: {session}")
        self.capacity = outputs * limit
        if not isinstance(slots, int) or not 2 <= slots <= 32:
            raise ValueError("prefetch_snapshots must be an integer from 2 to 32")
        self.slots = slots
        if not 1 <= self.capacity <= 1048576 or period < 1:
            raise ValueError("Invalid path capacity or snapshot period")
        self.stride = 8 + self.capacity * PATH.size
        self.fd = os.open(self.path, os.O_CREAT | os.O_EXCL | os.O_RDWR, 0o600)
        self.sent = 0
        try:
            os.ftruncate(self.fd, HEADER.size + slots * self.stride)
            os.write(self.fd, HEADER.pack(MAGIC, 0, 0, period, fs, fc, outputs, self.capacity, slots))
        except BaseException:
            self.close()
            raise

    def ready(self):
        fcntl.flock(self.fd, fcntl.LOCK_SH)
        try:
            (read,) = struct.unpack("<Q", os.pread(self.fd, 8, 16))
            return self.sent - read < self.slots
        finally:
            fcntl.flock(self.fd, fcntl.LOCK_UN)

    def publish(self, packet):
        if len(packet) % PATH.size or len(packet) > self.stride - 8 or not self.ready():
            raise ValueError("Invalid or overflowing ray packet")
        data = struct.pack("<Q", len(packet) // PATH.size) + packet
        # Slot is private until the producer counter advances.
        if os.pwrite(self.fd, data, HEADER.size + self.sent % self.slots * self.stride) != len(data):
            raise IOError("Short ray write")
        self.sent += 1
        fcntl.flock(self.fd, fcntl.LOCK_EX)
        try:
            os.pwrite(self.fd, struct.pack("<Q", self.sent), 8)
        finally:
            fcntl.flock(self.fd, fcntl.LOCK_UN)

    def close(self):
        os.close(self.fd)
        self.path.unlink(missing_ok=True)


class Recording:
    """Append-only HDF5 with exact FIR input packets and human-readable geometry."""

    def __init__(self, path, config, outputs, period, replay):
        self.file = h5py.File(path, "r" if replay else "x")
        signature = [
            1,
            config["rf_sampling"]["sample_rate"],
            config["downlink"]["center_freq"],
            outputs,
            period,
        ]
        if replay:
            if json.loads(self.file.attrs["signature"]) != signature or len(self.file["rays"]) < 2:
                raise ValueError("Recording version, clock, carrier, array or snapshot period mismatch")
        else:
            self.file.attrs["signature"] = json.dumps(signature)
            self.file.attrs["config"] = json.dumps(config)
            for name, dtype in (("rays", h5py.vlen_dtype(np.dtype("uint8"))), ("truth", h5py.string_dtype())):
                self.file.create_dataset(name, (0,), maxshape=(None,), chunks=(32,), dtype=dtype)

    def append(self, packet, state):
        for name, value in (("rays", np.frombuffer(packet, dtype="u1")), ("truth", json.dumps(state))):
            ds = self.file[name]
            ds.resize((len(ds) + 1,))
            ds[-1] = value

    def read(self, index):
        if index >= len(self.file["rays"]):
            return None
        return self.file["rays"][index].tobytes(), json.loads(self.file["truth"][index])
