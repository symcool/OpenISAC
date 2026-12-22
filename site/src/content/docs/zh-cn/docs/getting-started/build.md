---
title: 编译
description: 后端编译命令和生成的二进制文件。
---

OpenISAC 使用 CMake，并要求 C++17。

## 构建 OpenISAC

使用 CMake 构建项目：

```bash
# 安装 libyaml-cpp-dev 与 ZeroMQ（libzmq + cppzmq 头文件）
sudo apt-get install libyaml-cpp-dev libzmq3-dev cppzmq-dev

cd OpenISAC
mkdir build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```

> 后端↔前端通信（感知数据流 + 控制/参数通道）现已基于 **ZeroMQ**。后端按配置的监听 IP/端口为感知/调试数据流绑定 PUB socket、为控制通道绑定 ROUTER socket；示例 YAML 使用 `0.0.0.0` 作为感知/调试/控制监听 IP。Python 前端用 SUB/DEALER socket 连接。让某个前端连接远端后端时，使用其 `--host <ip>` 参数或 Backend IP 输入框（默认 `127.0.0.1`）。

## 选择无线设备后端

配置 CMake 时用 `OPENISAC_RADIO_BACKENDS` 选择后端。默认值 `auto` 编译 UHD、SIM 和 XR1710G，并在检测到 OmniCore Host 1.0.2 或更新版本时加入 OmniSDR。未安装 UHD 的主机可以显式选择需要的后端。

```bash
cmake -S . -B build-sim -DOPENISAC_RADIO_BACKENDS=sim
cmake --build build-sim --target BS UE ChannelSimulator

cmake -S . -B build-omni -DOPENISAC_RADIO_BACKENDS=omnisdr
cmake --build build-omni --target BS UE
```

`uhd` 对应 USRP，`sim` 对应共享内存仿真，`omnisdr` 使用原生 OmniCore Host，`xr1710g` 仅支持 UE 接收。可用引号和分号组合多个后端，例如 `-DOPENISAC_RADIO_BACKENDS="sim;omnisdr"`。显式选择 OmniSDR 时需要安装 OmniCore Host。自定义安装路径可用 `OmniCoreHost_DIR` 指定其 CMake 包目录。

启动时，在 `BS.yaml` 或 `UE.yaml` 的 `radio.radio_backend` 中选择已编译的后端。SIM 构建可使用 `BS_Sim.yaml` 和 `UE_Sim.yaml` 预设。

## 生成文件

主要生成文件为：

- `build/BS`
- `build/UE`

## 编译类型

本文默认使用 `-DCMAKE_BUILD_TYPE=Release` 构建，以生成适合实际运行的优化版本。

## 干净重编译

当 CMake 缓存状态可疑时使用：

```bash
rm -rf build
mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```
