---
title: Generating and Using Bistatic RCS Tables
description: Generate a bistatic radar cross section table from a mesh, import angular data, model wheels and rotors, and inspect per-link scattering records.
---

The bistatic radar cross section (RCS) describes how strongly a target scatters for a given pair of illumination and observation directions. RCS is expressed as an area in m² or in logarithmic units (dBsm) referenced to 1 m² (for example, 10 m² corresponds to 10 dBsm). Because scattering strength varies substantially with viewing geometry, both the transmit and receive directions must be specified in the target's local coordinate frame.

To run the bundled tables directly, start with the [urban drone or intersection scenes](/docs/simulation/sionna-rt/). This guide covers reading bistatic RCS plots, generating tables from PLY meshes, importing horizontal angular data, configuring scattering centers and micro-Doppler, and extracting per-link scattering records from HDF5 captures.

## Angle conventions and bistatic RCS plots

Both azimuth and elevation are defined in the target's local coordinates: the transmit direction points **from the target to the BS**, and the receive direction points **from the target to the receiver**. Azimuth increases from +X toward +Y, and elevation is positive above the horizontal plane. The 3D angle between these two rays is the bistatic angle displayed in the scene window.

![Horizontal slices of the quadrotor and van bistatic RCS at 2.4 GHz with VV polarization. Receive azimuth runs horizontally and transmit azimuth vertically.](/images/urban-bistatic-rcs.png)

Both elevations are 0° in these plots. Locate the transmit azimuth on the vertical axis and the receive azimuth on the horizontal axis. Along the bottom-left to top-right diagonal, the two directions coincide and give the monostatic RCS. Turning the target changes its orientation relative to both radios even when the bistatic angle remains unchanged.

The front of `vehicle.ply` points along −X. With the BS directly ahead (transmit azimuth 180°), the horizontal cut yields the following values:

| Receiver position | Receive azimuth | RCS |
| --- | --- | --- |
| In front of the van | 180° | 27.92 dBsm |
| Beside the van | 90° | 10.59 dBsm |
| Behind the van | 0° | 40.78 dBsm |

Moving the receiver from in front of the van to the side reduces RCS by about 17.3 dB. Received power also depends on the propagation distances on both legs, obstruction state, and the coherent sum of arriving path phases.

## 1. Generate an RCS table from a PLY mesh

Complete the setup in [Sionna RT Simulation](/docs/simulation/sionna-rt/), activate `build-rt/env` from the repository root, and copy the required files into a separate working directory. The command below generates a van RCS table with a 6° azimuth step:

```bash
mkdir -p build-rt/van
cp config/BS_Sim_RT.yaml build-rt/van/BS.yaml
cp config/raytrace/{urban_traffic.xml,urban_crossing.yaml,vehicle.ply,van_rcs.yaml} build-rt/van/
python scripts/raytrace/build_rcs.py build-rt/van/vehicle.ply \
    build-rt/van/vehicle-6deg.npz --frequency 2400000000 \
    --az-step 6 --elevation -5 0 2 4 6 10 20 35
```

The generator treats the target surface as a perfect conductor and computes far-field scattering using physical optics: it evaluates self-occlusion across the target, coherently sums fields from visible surface elements, and writes a single-frequency vertical-transmit, vertical-receive (VV) RCS table. Obstructions from streets, buildings, and other vehicles are evaluated during scene execution, so only the target mesh is supplied here.

| Option | Description |
| --- | --- |
| PLY | Triangular mesh in meters with outward-facing normals; origin, scale, and orientation must match the scene object and scattering centers. |
| `--frequency` | Carrier frequency in Hz, matching `downlink.center_freq` on BS and UE; regenerate the table when changing carrier frequency. |
| `--az-step` | Azimuth step in degrees (an integer from 1 to 180 that divides 360 evenly); use a smaller step to resolve narrow scattering peaks. |
| `--elevation` | At least two strictly increasing elevation angles strictly between −90° and 90°, shared by transmit and receive. Include negative elevations for targets above the radios (such as drones). |
| `--resolution` | Surface integration subdivides triangles until the longest edge is at most wavelength divided by this value (default `4`, minimum `2`); larger values produce denser sampling. |
| `--variant` | Default `llvm_ad_mono_polarized` evaluates visibility on the CPU; use `cuda_ad_mono_polarized` to trace visibility rays on an NVIDIA GPU. |

These settings define 60 azimuths and 8 elevations (480 directions) per end. By reciprocity, exchanging transmitter and receiver preserves RCS, so the file stores only the 115,440 unique direction pairs including the diagonal. During simulation, azimuth wraps periodically around 360°, out-of-range elevation clamps to the nearest boundary, and lookup interpolates linearly in power.

The generated table can be queried directly to verify the front, side, and rear directions. `RcsGrid` accepts transmit azimuth, transmit elevation, receive azimuth, and receive elevation in order and returns m²:

```bash
python - <<'PY'
import math
from pathlib import Path
from scripts.raytrace.scattering import RcsGrid

grid = RcsGrid(Path("build-rt/van/vehicle-6deg.npz"), 2400000000)
for az in (180, 90, 0):
    sigma = grid(180, 0, az, 0)
    print(f"RX {az:3d}°  {10 * math.log10(sigma):.2f} dBsm")
PY
```

## 2. Apply the generated table to a scene

Replace only the `rcs_grid` line in `build-rt/van/van_rcs.yaml` and retain `centres`. Both vans in `urban_crossing.yaml` reference this scattering file and will use the new table:

```yaml
rcs_grid: vehicle-6deg.npz
```

Update the following fields in `build-rt/van/BS.yaml` while leaving the remaining settings unchanged. When scattering centers are enabled, `tx_pattern` and `rx_pattern` in the motion file must remain at the default isotropic pattern `iso`:

```yaml
simulation:
  sionna_rt:
    scene: urban_traffic.xml
    scenario: urban_crossing.yaml
```

Launch the simulation with the custom BS configuration and omit `--example`:

```bash
python scripts/raytrace/dashboard.py --start --build build-rt \
    --bs build-rt/van/BS.yaml --no-plots
```

The bottom of the scene window lists the bistatic angle, total RCS, and visible center count for `outbound` and `inbound`. Because the radios sit at different heights and the vehicles change heading, runtime readouts query all four angles at each instant; the horizontal slice plot above corresponds specifically to 0° transmit and receive elevation.

### Import horizontal bistatic data

For existing horizontal bistatic data at a fixed elevation, replace `rcs_grid` with `aspect_table` in the scattering file (use one or the other) and retain `centres`. The example below samples the van horizontal cut above at 90° intervals:

```yaml
aspect_table:
  azimuth_deg: [0, 90, 180, 270]
  rcs_dbsm:
    - [29.08, 10.77, 40.78, 10.83]
    - [10.77, 32.97, 10.59, 45.50]
    - [40.78, 10.59, 27.92, 10.68]
    - [10.83, 45.50, 10.68, 32.97]
```

`azimuth_deg` must be strictly increasing and include only one of 0° or 360°. Rows correspond to transmit azimuth and columns to receive azimuth, in dBsm; both ends share the same angle grid, so the matrix must be square and symmetric. Monostatic measurements populate only the main diagonal, whereas off-diagonal entries require data for distinct transmit and receive directions. `aspect_table` queries azimuth only; use `rcs_grid` with elevation samples when target altitude varies significantly.

## 3. Configure scattering centers and moving parts

In the motion YAML, point `objects.<name>.scattering` to the scattering file. When enabled, Sionna RT computes environmental multipath, the target mesh continues to block rays, and scattering centers generate the target's echoes. Remove `scattering` from an object to evaluate reflections from its mesh material directly.

The `grille` entry from `van_rcs.yaml` illustrates the center parameters. Both `offset_m` (displacement from the target center) and `normal` (directional lobe orientation) use the target's local coordinate frame:

```yaml
- name: grille
  offset_m: [-2.02, 0, -0.2]
  normal: [-1, 0, 0]
  floor_m2: 0.18
  lobe_m2: 9
  half_power_deg: 11
```

- `floor_m2` sets the baseline response, `lobe_m2` adds a directional component, `half_power_deg` controls the half-power lobe width, and `phase_deg` sets the part's initial phase.
- When `rcs_grid` or `aspect_table` is configured, each center receives a share of the total RCS proportional to its directional response; when both tables are omitted, center responses are used directly in m².
- The simulator computes path length, delay, phase, and Doppler shift independently for each center. A path contributes only when both the BS-to-center and center-to-receiver segments are unobstructed, and the receiver sums arriving paths coherently.

**Rotor micro-Doppler:** The `spin` parameters for `rotor_1` in `quadrotor.yaml` are placed under the corresponding center entry:

```yaml
spin: {plane: xy, radius_m: 0.36, blades: 2, orders: 20, keep_pairs: 4, rps: 31, phase_deg: 80}
```

`rps` is the signed rotation rate in revolutions per second. Two blades at 31 revolutions per second produce a 62 Hz blade passage frequency, placing candidate sidebands at integer multiples of 62 Hz from the body Doppler. `orders: 20` evaluates harmonics up to order 20 and `keep_pairs: 4` retains the four strongest positive and negative sideband pairs; the dominant pairs vary with viewing direction.

**Wheel micro-Doppler:** With `plane: xz`, rotation rate is derived from longitudinal speed and `radius_m`, and `blades` specifies the number of equally spaced spokes. After adding sidebands, if a recorded frame reports `truncated: true`, increase `simulation.sionna_rt.max_paths_per_link` so additional paths are retained for IQ synthesis.

## Read scattering data from a recording

From the repository root with `build-rt/env` active, read `build-rt/crossing.h5` from [Recording and replay](/docs/simulation/sionna-rt/#3-recording-and-replay) to compare both links for `outbound` in the frame nearest 4 s (`rx=0` is the UE and `rx=1` is the first BS receive element):

```bash
python - <<'PY'
import json
import h5py

with h5py.File("build-rt/crossing.h5") as f:
    frames = (json.loads(row) for row in f["truth"])
    frame = min(frames, key=lambda row: abs(row["time"] - 4.0))

print(f't = {frame["time"]:.2f} s')
for s in frame["scattering"]:
    if s["target"] == "outbound" and s["rx"] in (0, 1):
        print(f'rx={s["rx"]}  {s["visible"]}/{s["centres"]}  '
              f'total={s["total_m2"]:.2f} m²  visible={s["visible_m2"]:.2f} m²')
PY
```

At 4 s in the original intersection scene, both receivers see all 14 scattering centers; total RCS is 385.28 m² toward the UE and 1607.46 m² toward the first BS element, reflecting the different viewing directions despite equal visibility counts.

`total_m2` reports the entire target's cross section for that direction pair, and `visible_m2` sums the shares assigned to unobstructed centers. Inspect `tx_blocked` and `rx_blocked` to identify which leg is obstructed, and read `tx_az_deg`, `tx_el_deg`, `rx_az_deg`, and `rx_el_deg` to verify the viewing angles. Target entries in `paths` also record the part name `centre`, harmonic index `harmonic`, and spectral-line cross section `rcs_m2`.

To reproduce the [obstruction experiment](/docs/simulation/sionna-scenes/#3-add-an-obstruction-between-the-van-and-the-ue), replace `--example urban_crossing` in the recording command with `--bs build-rt/junction/BS.yaml`, write to a new HDF5 file, and update the filename in the snippet above. At 4 s, the UE record reports 15.27 m² for `total_m2` and 0 m² for `visible_m2`. Because the obstruction experiment also modifies the van's speed, use the same speed configuration in both recordings when isolating the effect of the screen.
