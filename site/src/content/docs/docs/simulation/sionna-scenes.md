---
title: Custom Scenes and Target Motion
description: Modify vehicle trajectories, add obstructions to compare monostatic and bistatic echoes, and configure the BS receive array.
---

This guide explains how to copy and modify a Sionna RT scene to change target trajectories, place an obstruction on one link to compare monostatic and bistatic echoes, configure the BS receive array, and control motion at runtime.

Before starting, complete the setup in [Sionna RT Simulation](/docs/simulation/sionna-rt/) and activate `build-rt/env` from the repository root. The steps below operate on a separate copy so the modified layout can be compared with the original scene.

## 1. Copy the intersection scene

```bash
mkdir -p build-rt/junction
cp config/BS_Sim_RT.yaml build-rt/junction/BS.yaml
cp config/raytrace/{urban_traffic.xml,urban_crossing.yaml,vehicle.ply,van_rcs.yaml,vehicle-vv.npz} build-rt/junction/
```

In `build-rt/junction/BS.yaml`, update only these two filenames under `simulation.sionna_rt` and leave the remaining settings unchanged:

```yaml
simulation:
  sionna_rt:
    scene: urban_traffic.xml
    scenario: urban_crossing.yaml
```

| File | Purpose | Relative path base |
| --- | --- | --- |
| `BS.yaml` | Selects the scene, motion file, and BS receive array | `scene` and `scenario` are relative to the BS configuration directory. |
| `urban_traffic.xml` | Defines buildings, road, materials, and vehicle meshes | `vehicle.ply` is relative to the XML file directory. |
| `urban_crossing.yaml` | Sets radio positions, trajectories, headings, and scattering files | `scattering` is relative to the motion YAML directory. |
| `van_rcs.yaml` | Defines body and wheel scattering centers and the vehicle RCS table | `rcs_grid` is relative to the scattering YAML directory. |

## 2. Modify target trajectory and speed

Edit the copy of `urban_crossing.yaml` to change the speed of `objects.outbound` from 8 m/s to 6.4 m/s and each leg duration from 8 s to 10 s, keeping `inbound` and the radio positions unchanged:

```yaml
objects:
  outbound:
    position: [53.2, -32, 1.1]
    velocity: [0, 6.4, 0]
    leg_seconds: 10
    heading_offset_deg: 180
    scattering: van_rcs.yaml
```

The XML shape `mesh-outbound` maps to `outbound` in the motion file. Coordinates use `[x, y, z]` in meters with Z pointing up. The van starts at `y = -32 m` along the positive Y axis, crosses the BS–UE baseline at 5 s, and reverses at `y = 32 m` at 10 s while preserving both endpoints.

```bash
python scripts/raytrace/dashboard.py --start --build build-rt \
    --bs build-rt/junction/BS.yaml --no-plots
```

Pass `--bs` without `--example` so a built-in preset does not override the custom scene files. At 4 s, note the visible center count for `outbound` at the bottom of the window, then close the window.

## 3. Add an obstruction between the van and the UE

Insert the following shape before `</scene>` in the copy of `urban_traffic.xml`. The scene already defines the `concrete` material. The unit cube has a default side length of 2; after scaling and translation, the concrete screen is 0.3 m thick, 5 m wide, and 4 m tall with its base at ground level:

```xml
<shape type="cube" id="mesh-screen">
    <transform name="to_world">
        <scale x="0.15" y="2.5" z="2"/>
        <translate x="63" y="-3.3" z="2"/>
    </transform>
    <ref id="concrete" name="bsdf"/>
</shape>
```

Run the previous launch command again. At 4 s, the van is at `[53.2, -6.4, 1.1]` and the UE is at `[74, 0, 2]`; the van-to-UE segment intersects the screen while the return path to the BS remains unobstructed.

![At 4 seconds both layouts have 14 visible monostatic centers. Adding the screen reduces the bistatic count from 14 to zero.](/images/sionna-rt/visibility.png)

The left plot counts centers visible to the first BS receive element, and the right plot counts centers visible to the UE against simulation time. Solid lines represent the original layout and dashed lines represent the obstructed layout. The scene window displays the bistatic count on the right: for `outbound`, it drops from `14/14` to `0/14` at 4 s and returns to `14/14` by 6 s once the van clears the screen.

**Comparing with sensing spectra:** Open **单站感知** (monostatic) and **双站感知** (bistatic) and track the van's peak. The visibility count covers only the two straight segments through each scattering center of that van; the direct path, building reflections, and the second van may still appear in the spectrum. See [Read scattering data from a recording](/docs/simulation/sionna-rcs/#read-scattering-data-from-a-recording) to inspect individual targets and links.

## 4. Position the radios and array

In the motion file, `bs` defines the transmit antenna position and `mono_rx` defines the first BS receive element; keep them physically separate. `ue.position` sets the initial UE position. Antenna orientations `tx_orientation`, `rx_orientation`, and `ue.orientation` are in radians:

```yaml
bs: [8, 0, 4]
mono_rx: [8, 0.2, 4]
array_axis: [0, 1, 0]
ue:
  position: [74, 0, 2]
```

The unit vector `array_axis` points from the first element toward the next; here the array extends along positive Y. In the BS configuration, `sensing.rx_channel_count: 4` and `simulation.array_spacing_m: 0.04283` specify four elements spaced 42.83 mm apart, placing the fourth element at `y = 0.2 + 3 × 0.04283 = 0.32849 m`.

Use **场景与阵列** (scene and array) to change the receiver count and element spacing. Clicking **应用并重启仿真** applies the changes to the current session without modifying the source files on disk.

- With **均匀平面波简化** (plane wave approximation, `simulation.sionna_rt.synthetic_array: true`), all elements share the path amplitudes, delays, and Doppler shifts of the first element, with per-element phase computed from the arrival direction.
- Clear the option to trace each element individually when obstructions vary across the array aperture. Each additional element adds one traced link per scene update.

## 5. Configure custom targets and environments

**Reuse similar geometry presets:** Pair `wall.xml` with `static.yaml` for a single-wall reflection; pair `road.xml` with `vehicle.yaml` for a stationary UE or with `blockage.yaml` for vehicle blockage; pair `drone.xml` with `drone.yaml` for a 2D top-down flight with the drone facing the BS.

**Add a moving target:** Duplicate a target `shape` in the XML with a unique ID such as `mesh-van3` and point `filename` to the target mesh. Add the corresponding `van3` entry under `objects` in the motion YAML with initial position and velocity. Set `scattering: van_rcs.yaml` to reuse the intersection van's bistatic scattering and wheel motion, or update the mesh, scattering centers, and RCS table as described in [Generating and Using Bistatic RCS Tables](/docs/simulation/sionna-rcs/).

| Motion mode | Motion YAML setting |
| --- | --- |
| Constant velocity | Set the three components of `velocity` in m/s. Omit `leg_seconds` to maintain constant velocity until a control command arrives. |
| Fixed heading | Set `yaw_deg` in degrees about the Z axis. |
| Velocity-aligned heading | `heading_offset_deg` adds an offset to the horizontal velocity direction. The van mesh faces local −X, so this scene uses 180°. |
| Always facing the BS | Set `face_bs: true` to point the local +X axis toward the horizontal projection of the BS. |

**Select propagation interactions:** Under `simulation.sionna_rt` in the BS configuration, `los` enables direct paths and `direct_leakage` enables direct leakage from the BS transmitter to its receive array. Use `specular_reflection`, `diffuse_reflection`, `refraction`, and `diffraction` to enable individual mechanisms. Keep `seed` fixed when comparing layouts. For a free-space direct path, use an unobstructed `static.yaml` layout, enable `los`, set `max_depth` to `0`, and disable reflections, refraction, and diffraction.

### Change motion at runtime

Use **运动控制** (motion controls) to select an object and update its position or velocity; manual updates end automatic round trips for that object. For scenes such as `mobile.yaml` that define `shuttle_limits`, pass `--shuttle` to `dashboard.py --start` to enable **自动往返** (shuttle) at startup and reverse motion at the configured X boundaries.

Control commands can also be sent over the local ZeroMQ control port from a second terminal at the repository root while the scene is running. The example below stops `outbound`; the reply includes `effective_sample`, the sample index at which the change takes effect relative to the first transmitted sample:

```bash
source build-rt/env/bin/activate
python - <<'PY'
import zmq

with zmq.Context() as context, context.socket(zmq.REQ) as control:
    control.connect("tcp://127.0.0.1:10003")
    control.send_json({"name": "outbound", "velocity": [0, 0, 0]})
    if control.poll(3000):
        print(control.recv_json())
PY
```

`simulation.sionna_rt.control_port` defaults to `10003`. Live target positions, propagation paths, and scattering summaries are published on `truth_port` (default `10004`) over ZeroMQ PUB; subscribe with an empty prefix on a SUB socket to receive the JSON frames.
