"""Scene / motion pairs shared by the Qt and headless launchers."""

from pathlib import Path

BASE = Path(__file__).resolve().parents[2] / "config/raytrace"
URBAN = {
    "urban_drone": "urban_drone",
    "urban_traffic": "urban_traffic",
    "urban_crossing": "urban_traffic",
}


def select_example(options, name):
    scene = URBAN[name]
    options.update(scene=str(BASE / f"{scene}.xml"), scenario=str(BASE / f"{name}.yaml"))
