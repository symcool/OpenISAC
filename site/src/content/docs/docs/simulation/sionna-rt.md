---
title: Sionna RT Simulation
description: Run BS and UE communication and sensing pipelines on a single Linux host with Sionna RT ray tracing, channel recording, and replay.
---

Sionna RT simulation generates time-varying multipath channels via 3D ray tracing, allowing the full BS and UE communication and sensing pipelines to run on a single Linux host without a USRP. During a session, the 3D scene window displays buildings, target motion, and propagation paths alongside the BS and UE sensing viewers.

Sionna RT computes the delay, gain, direction, and Doppler shift of each path, and `ChannelSimulator` applies those paths to the IQ samples transmitted by the BS. The BS receive array collects monostatic echoes, while the UE decodes downlink data and performs bistatic sensing on the same received IQ stream.

## 1. Build and install

Follow [Installation](/docs/getting-started/installation/) for the C++ backend dependencies. The build below enables only the shared-memory simulator backend. Live ray tracing defaults to an NVIDIA GPU with OptiX, and the scene window requires OpenGL 3.3; see [Ray tracing and IQ processing](#ray-tracing-and-iq-processing) for CPU-only execution.

Run these commands from the repository root. This setup creates a single Python 3.13 virtual environment for both simulation and the GUI viewers:

```bash
cmake -S . -B build-rt -DOPENISAC_RADIO_BACKENDS=sim
cmake --build build-rt -j$(nproc) --target ChannelSimulator BS UE

python3.13 -m venv build-rt/env
source build-rt/env/bin/activate
python -m pip install -r scripts/raytrace/requirements.txt PyQt6 pyqtgraph PyOpenGL
```

Run all remaining commands from the repository root as well. In each new terminal, run `source build-rt/env/bin/activate` first. If Qt is installed in a separate Python environment, start `dashboard.py` with that interpreter and pass `--rt-python build-rt/env/bin/python` for the Sionna RT process.

## 2. Run the urban drone scene

```bash
python scripts/raytrace/dashboard.py --start --build build-rt \
    --example urban_drone --no-plots
```

`--start` launches the simulator, BS, and UE together. `--no-plots` opens only the scene window while sensing continues in the background. Wait for the simulation clock at the top to advance, then inspect the drone trajectory and the **双站 RCS** (bistatic RCS) readout at the bottom.

![Quadrotor, BS, and UE between buildings. The controls at the lower left toggle bistatic paths and monostatic echoes separately.](/images/sionna-rt/flight.png)

1. **Inspect each link separately:** Clear **单站回波** (monostatic echoes) and keep **下行 / 双站** (downlink / bistatic) selected to view the cyan BS-to-UE paths; select only **单站回波** to view the orange returns to the BS. Drag with the left button to rotate, drag with the right button to pan, and scroll to zoom.
2. **Observe blockage:** After `drone`, the readout lists the bistatic angle, radar cross section (RCS), and visible scattering centers. `14/14` indicates that all 14 centers have unobstructed paths to both radios. Around 8 seconds into the flight, a building blocks the BS-to-drone path; the target echo at the UE disappears even though the readout still reports a tabulated RCS value.
3. **Compare the spectra:** Open **单站感知** (monostatic) and **双站感知** (bistatic). The monostatic vertical axis displays range in meters derived from round-trip delay. With direct-path tracking, the bistatic vertical axis displays excess delay in ns relative to the BS–UE direct path. Both plots can display Doppler frequency in Hz on the horizontal axis.
4. **Inspect rotor micro-Doppler:** In the sensing viewer, turn on **Micro-Doppler** and use **Range Bin** to select the bin containing the drone body. Update the bin as the target moves across range cells. Rotor rotation produces sidebands around the body Doppler frequency.

**冻结画面** (freeze display) pauses rendering only without pausing the simulation. To hold the drone in place, open **运动控制** (motion controls), select `drone`, and click **停止运动** (stop motion); the rotors continue spinning at the rates configured in the scattering file. Closing the main window ends the simulation launched with `--start`. Close the current session before starting the next experiment.

### Built-in scenes

Replace `urban_drone` in the launch command with a preset name below, or open **场景与阵列** (scene and array), select the matching XML and motion YAML under `config/raytrace/`, and click **应用并重启仿真** to apply and restart.

| `--example` | Scene XML | Motion YAML | Scenario and observation focus |
| --- | --- | --- | --- |
| `urban_drone` | `urban_drone.xml` | `urban_drone.yaml` | Climbing quadrotor crossing an intersection; building blockage and rotor micro-Doppler. |
| `urban_traffic` | `urban_traffic.xml` | `urban_traffic.yaml` | Two vans approaching each other at 8.5 m/s and 10 m/s; front, side, and rear echo comparison. |
| `urban_crossing` | `urban_traffic.xml` | `urban_crossing.yaml` | Two vans crossing the BS–UE baseline in succession; scattering variation near a 180° bistatic angle. |

When `--example` is omitted, the launcher loads the files specified in the BS configuration (default `road.xml` and `mobile.yaml`, containing a wall, a van, and a moving UE). To modify trajectories, add obstructions, or adjust the array, see [Custom Scenes and Target Motion](/docs/simulation/sionna-scenes/). To replace the target scattering model, see [Generating and Using Bistatic RCS Tables](/docs/simulation/sionna-rcs/).

## 3. Recording and replay

To compare sensing settings on the exact same channel, record a session to HDF5 and replay it as needed. The command below records the intersection scene; `--seconds 12` runs for 12 seconds after warm-up. Use a fresh filename for each recording:

```bash
python scripts/raytrace/run.py --build build-rt --example urban_crossing \
    --no-plots --seconds 12 --record build-rt/crossing.h5
```

After the command exits, replay the file in the scene window. Omitting `--no-plots` launches the enabled sensing viewers automatically:

```bash
python scripts/raytrace/dashboard.py --start --build build-rt \
    --replay build-rt/crossing.h5
```

The HDF5 file stores path coefficients, scene geometry, target motion, and control events. During replay, the BS and UE execute normally while the simulator reads the recorded channel (older recordings without mesh geometry are rendered as bounding boxes). Keep the sample rate, carrier frequency, receive channel count, and scene update interval identical to the recording. Motion is determined by the recording; pass `--replay` and omit `--example`.

| Scenario | Command or setting |
| --- | --- |
| Headless execution | Run `run.py --build build-rt --no-plots` with `--record` or `--replay`. When `--seconds` is omitted, stop with `Ctrl+C`. |
| Attach to a running local session | Run `python scripts/raytrace/dashboard.py` in another terminal. Closing this viewer leaves the session running. Pass matching `--bs` and `--ue` paths for custom configurations. |
| Record during an interactive session | Pass `--record` and a fresh filename to `dashboard.py --start`. Finish recording before switching scenes. |
| Capture raw IQ from one channel | Enable `simulation.recording.record_iq` in the BS configuration and set `iq_channel` to `0` (downlink) or `1` through `N` (monostatic element). The simulator appends `.cf32` to the recording path; at 50 MS/s, one complex float32 stream requires about 400 MB/s of sustained write throughput. |

## Simulation settings

The launcher reads `config/BS_Sim_RT.yaml` and `config/UE_Sim_RT.yaml` by default. Set `radio.radio_backend` to `sim` on both ends and match `rf_sampling.sample_rate` and `downlink.center_freq`. Pass `--bs` and `--ue` to use custom copies. The terminal prints a `Run directory` containing the resolved configurations and logs for all three processes.

### Ray tracing and IQ processing

The two compute devices are selected independently: `simulation.sionna_rt.variant` selects the ray-tracing device (default `cuda_ad_mono_polarized` on an NVIDIA GPU), and `simulation.channel_engine.backend` selects the IQ processing backend. The `run.py --backend cpu` option modifies only IQ processing.

CMake enables GPU acceleration for the channel simulator when it finds a CUDA compiler and cuFFT. Add `-DOPENISAC_RAY_CUDA=OFF` to the configure command to build CPU-only IQ processing. The `variant` setting still selects the Sionna RT tracing device.

For CPU-only execution, merge the following fields into the BS configuration while keeping scene and sibling parameters unchanged:

```yaml
simulation:
  sionna_rt:
    variant: llvm_ad_mono_polarized
  channel_engine:
    backend: cpu
```

All fields below are relative to `simulation` in the BS configuration:

| Field | Preset or options | Description |
| --- | --- | --- |
| `channel_model` | `sionna_rt`, `replay` | Select live ray tracing or recorded playback. The `--record` and `--replay` flags select the corresponding modes. |
| `sionna_rt.update_rate_hz` | 20 Hz | Refresh geometry and paths every 50 ms; path phases advance according to Doppler between updates. |
| `sionna_rt.prefetch_snapshots` | 8 (range 2–32) | Number of precomputed scene frames. Lower values reduce motion-command latency; higher values absorb brief solve-time spikes. |
| `sionna_rt.max_depth` | 2 | Maximum interactions per environmental path; increase to include higher-order reflections. |
| `sionna_rt.samples_per_src` | 65536 | Ray samples per source; higher counts help capture reflections from small objects. |
| `sionna_rt.max_paths_per_link` | 128 | Maximum paths retained per link. Environmental paths and target sidebands share this budget, keeping the strongest paths. |
| `channel_engine.backend` | `auto`, `cuda`, `cpu` | IQ processing backend. `auto` selects CUDA when available. |
| `channel_engine.max_delay_us` | 20 µs | Must cover the absolute delay of the longest path, including multiple reflections. |
| `channel_engine.fractional_delay_taps` | 32 | Fractional delay filter length; use an even integer from 4 to 128. |
| `channel_engine.rx_gain_db` | 36 dB | Receive amplitude gain. With `simulation.snr_control_enable: false`, a fixed gain and noise floor preserve blockage and fading variations. |

If a new frame is not yet ready, the simulator advances the previous frame using path Doppler. The log counter `late` counts IQ blocks using a frame at least two update periods old.

For a reciprocal uplink, configure TDD on both sides, enable `simulation.enable_uplink`, and set `simulation.sample_rate_offset_ppm` to `0`.

To evaluate [eRTM bidirectional timing](/docs/signal-processing/bistatic-sensing/#ertm-bidirectional-timing-option-1) on bistatic delay in isolation, start with the analytic [eRTM simulation preset](/docs/simulation/channel-simulator/#ertm-simulation-preset). The urban scenes on this page enable downlink only by default.

### Sensing viewer defaults

The launcher passes the active settings via `--sim-config`, and each viewer saves simulation preferences separately. Both axes use Blackman windows and 4× zero padding by default. The display refreshes about 10 times a second, and the micro-Doppler view starts off.

- **Array bearing estimation:** **Top Targets** lists detections and shows a sector plot for multiple monostatic receivers. **AoA · Auto** selects **Phase** for 2–7 elements, fitting the unwrapped phase slope across receivers at the same delay–Doppler bin, and selects **Spectrum peak** for 8 or more elements to search the Bartlett spectrum. You can switch methods manually. One element cannot resolve bearing, and element spacing above half a wavelength can cause angle ambiguity.
- **Sub-bin peak fitting:** In the main sensing window, open **Target Detection** and select **Peak interpolation** to fit a 3×3 log-power neighborhood around FFT peaks detected by OS-CFAR and to refine spatial spectrum peaks. Padding and interpolation reduce jumps between bins, while bandwidth, observation time, and array aperture still determine physical resolution.
- **Simulation detector preset:** On each axis, the simulation OS-CFAR preset uses 7 training cells and 5 guard cells per side with a suppression radius of 5 bins. The monostatic preset uses a 13 dB threshold offset, −78 dB minimum power, and −118 to −14 dB color scale; the bistatic preset uses 12 dB, −94 dB, and −148 to −42 dB. Adjust the color scale and detection threshold independently after changing gain or noise.

## Troubleshooting

- **The scene opens but the clock stays at zero.** Read the first terminal error and inspect `ChannelSimulator.log`, `BS.log`, and `UE.log` in the run directory. Check carrier frequency and sample rate at both ends. If WSL cannot find OptiX, check the driver libraries using [Mitsuba's WSL 2 setup instructions](https://mitsuba.readthedocs.io/en/stable/src/optix_setup.html).
- **Motion commands take time to apply.** Prefetched frames play first. At 20 Hz, eight frames span about 0.4 seconds, and the bottom of the window shows the sample index when the change takes effect.
- **The window reports slower than real time.** The top ratio compares simulation time to elapsed wall time; the viewer marks 0.90× and above as real time. FPS at the bottom measures display updates separately from the scene update rate. Try `--no-plots`, then check array tracing mode, sample count, and path depth.
- **The sensing viewers did not open.** Check for `--no-plots`. Monostatic sensing requires `simulation.enable_sensing_rx` on the BS; bistatic sensing requires `sensing.bi_enabled` and `network_output.bi_sensing_output_enabled` on the UE. For `run.py`, use `--viewer-python` to select an interpreter with Qt.
- **Peaks are visible but the target list is empty.** Check the color scale and the **Target Detection** threshold, particularly after changing the gain or noise floor. See the [Sensing Viewer Guide](/docs/tools-workflows/sensing-viewers/) for detection, bearing, and micro-Doppler controls.
