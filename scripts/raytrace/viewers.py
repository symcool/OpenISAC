"""Start only the existing fast viewers for enabled simulation outputs."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

SCRIPTS = Path(__file__).resolve().parents[1]


def enabled_viewers(bs, ue):
    if bs["simulation"].get("enable_sensing_rx") and bs["sensing"].get("mono_enabled", True):
        yield "mono"
    if ue["sensing"].get("bi_enabled") and ue["network_output"].get("bi_sensing_output_enabled", True):
        yield "bi"


def launch_viewer(key, config_path, python=sys.executable):
    script = "plot_sensing_fast.py" if key == "mono" else "plot_bi_sensing_fast.py"
    env = os.environ.copy()
    # Tiny dense solves for peak fits do not benefit from a large BLAS thread pool.
    env["OPENBLAS_NUM_THREADS"] = "1"
    return subprocess.Popen(
        [str(python), "-u", str(SCRIPTS / script), "--sim-config", str(config_path)],
        start_new_session=True,
        env=env,
    )


def close_viewer(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
