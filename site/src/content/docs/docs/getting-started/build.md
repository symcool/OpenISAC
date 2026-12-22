---
title: Build
description: Build commands and generated backend binaries.
---

OpenISAC uses CMake and requires C++17.

## Build OpenISAC

Build the project using CMake:

```bash
sudo apt-get install libyaml-cpp-dev libzmq3-dev cppzmq-dev
cd OpenISAC
mkdir build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```

> Backend↔Frontend communication (sensing streams + the control/params channel) runs over **ZeroMQ**. The backend binds PUB sockets for the sensing/debug streams and a ROUTER socket for control on the configured listen IP/ports; the sample YAMLs use `0.0.0.0` for sensing/debug/control listen IPs. Python viewers connect with SUB/DEALER sockets. Point a viewer at a remote backend with its `--host <ip>` flag or Backend IP field (default `127.0.0.1`).

## Select radio backends

Set `OPENISAC_RADIO_BACKENDS` at configure time. The default (`auto`) builds UHD, SIM and XR1710G, and adds OmniSDR when CMake finds OmniCore Host 1.0.2 or newer. To build on a host without UHD, choose the backends explicitly.

```bash
cmake -S . -B build-sim -DOPENISAC_RADIO_BACKENDS=sim
cmake --build build-sim --target BS UE ChannelSimulator

cmake -S . -B build-omni -DOPENISAC_RADIO_BACKENDS=omnisdr
cmake --build build-omni --target BS UE
```

Use `uhd` for USRPs, `sim` for the shared-memory simulator, `omnisdr` for native OmniCore Host, and `xr1710g` for receive-only UE. For multiple backends, quote the list, for example `-DOPENISAC_RADIO_BACKENDS="sim;omnisdr"`. An explicit OmniSDR build requires OmniCore Host. Set `OmniCoreHost_DIR` to its CMake package directory if installed in a custom prefix.

At runtime, set `radio.radio_backend` in `BS.yaml` or `UE.yaml` to a compiled backend. For the SIM build, use `BS_Sim.yaml` and `UE_Sim.yaml`.

## Generated binaries

The primary generated binaries are:

- `build/BS`
- `build/UE`

## Build type

This guide uses `-DCMAKE_BUILD_TYPE=Release` by default to produce an optimized build for normal runtime use.

## Clean rebuild

Use a clean rebuild when CMake cache state is suspect:

```bash
rm -rf build
mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```
