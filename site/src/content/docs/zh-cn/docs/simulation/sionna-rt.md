---
title: Sionna RT 信道仿真
description: 在单台 Linux 主机上通过 Sionna RT 射线追踪运行 BS 和 UE 通信与感知流程，并支持信道录制与回放。
---

Sionna RT 信道仿真通过三维射线追踪生成时变多径信道，可在单台 Linux 主机上无 USRP 运行完整的 BS 和 UE 通信与感知流程。运行期间，三维场景窗口实时显示建筑、目标运动与传播路径，BS 与 UE 感知界面同步显示对应的单站和双站回波。

Sionna RT 根据场景几何计算各条路径的时延、增益、方向和多普勒，由 `ChannelSimulator` 将这些路径作用于 BS 发射的 IQ 样本。BS 接收阵列采集单站回波，UE 则基于同一路下行 IQ 完成通信解调与双站感知。

## 1. 编译与安装

先按[软件安装](/zh-cn/docs/getting-started/installation/)准备 C++ 后端依赖。以下命令仅编译共享内存仿真后端。默认在线射线追踪使用 NVIDIA GPU 与 OptiX，场景窗口需要 OpenGL 3.3；纯 CPU 运行配置见下方[射线追踪与采样处理](#射线追踪与采样处理)。

以下命令在仓库根目录执行，使用 Python 3.13 为仿真与图形界面创建同一虚拟环境：

```bash
cmake -S . -B build-rt -DOPENISAC_RADIO_BACKENDS=sim
cmake --build build-rt -j$(nproc) --target ChannelSimulator BS UE

python3.13 -m venv build-rt/env
source build-rt/env/bin/activate
python -m pip install -r scripts/raytrace/requirements.txt PyQt6 pyqtgraph PyOpenGL
```

后续命令均在仓库根目录执行。开启新终端时，先运行 `source build-rt/env/bin/activate`。若桌面环境已单独安装 Qt，也可用桌面 Python 启动 `dashboard.py`，并通过 `--rt-python build-rt/env/bin/python` 指定运行 Sionna RT 的解释器。

## 2. 运行城市无人机场景

```bash
python scripts/raytrace/dashboard.py --start --build build-rt \
    --example urban_drone --no-plots
```

`--start` 会一次启动仿真器、BS 和 UE；`--no-plots` 仅打开场景窗口，感知处理仍在后台运行。等待窗口顶部的仿真时钟开始推进后，查看无人机轨迹及底部的 **双站 RCS** 读数。

![楼群中的四旋翼、BS 和 UE，左下方可分别开关双站路径与单站回波](/images/sionna-rt/flight.png)

1. **分别查看两条链路**：取消勾选 **单站回波**、仅保留 **下行 / 双站**，可观察青色的 BS 到 UE 路径；仅勾选 **单站回波**，可观察返回 BS 的橙色路径。左键拖动旋转视角，右键拖动平移，滚轮缩放。
2. **观察遮挡变化**：底部 `drone` 后依次显示双站夹角、雷达散射截面（RCS）和可见散射中心数。`14/14` 表示全部 14 个中心到 BS 与 UE 的两段路径均未被遮挡。飞行约 8 秒时，楼宇遮挡 BS 到无人机的路径，此时尽管 RCS 仍有查表读数，到达 UE 的目标回波会随之消失。
3. **对照感知谱图**：点击顶部的 **单站感知** 和 **双站感知**。单站纵轴按往返时延换算为距离（单位 m）；双站在直达径跟踪下，纵轴为散射路径相对 BS–UE 直达路径多出的时延（单位 ns）。两者横轴均可显示多普勒频率（单位 Hz）。
4. **观察旋翼微动**：在感知界面开启 **Micro-Doppler**，通过 **Range Bin** 选择机身回波所在的距离单元；目标跨越距离单元后需重新选择。旋翼转动会在机身多普勒附近形成边带。

**冻结画面** 仅暂停场景渲染，不暂停后台仿真。如需让无人机悬停，点击 **运动控制**，选择 `drone`，再点击 **停止运动**；机身平移停止后，旋翼仍按散射文件中的转速旋转。关闭通过 `--start` 启动的主窗口会同时停止本次仿真会话；运行下一实验前请先关闭当前窗口。

### 切换内置场景

将启动命令中的 `urban_drone` 替换为下表中的预设名称，或在 **场景与阵列** 中选择 `config/raytrace/` 下对应的场景 XML 与运动 YAML，再点击 **应用并重启仿真**。

| `--example` | 场景 XML | 运动 YAML | 场景内容与观察重点 |
| --- | --- | --- | --- |
| `urban_drone` | `urban_drone.xml` | `urban_drone.yaml` | 四旋翼穿过街口并爬升，适合观察楼宇遮挡和旋翼微动。 |
| `urban_traffic` | `urban_traffic.xml` | `urban_traffic.yaml` | 两辆厢式车分别以 8.5 m/s 和 10 m/s 相向行驶，适合比较车头、车侧与车尾回波。 |
| `urban_crossing` | `urban_traffic.xml` | `urban_crossing.yaml` | 两辆厢式车先后穿过 BS–UE 基线，适合观察双站夹角接近 180° 时的散射变化。 |

省略 `--example` 时，启动器读取 BS 配置文件指定的场景，默认组合为 `road.xml` 与 `mobile.yaml`（包含单墙、厢式车和移动 UE）。如需调整目标速度、添加遮挡物或修改阵列，请参考[自定义场景与目标运动](/zh-cn/docs/simulation/sionna-scenes/)；如需更换目标散射模型，请参考[生成与使用双站 RCS 表](/zh-cn/docs/simulation/sionna-rcs/)。

## 3. 录制与回放

需要在相同信道条件下对比不同感知参数时，可先将信道录制为 HDF5 文件，再重复回放。以下命令录制路口场景，其中 `--seconds 12` 表示预热完成后再运行 12 秒；每次录制应指定新的文件名：

```bash
python scripts/raytrace/run.py --build build-rt --example urban_crossing \
    --no-plots --seconds 12 --record build-rt/crossing.h5
```

等待命令退出后，通过场景窗口回放录制文件。省略 `--no-plots` 时，已启用的感知窗口会自动打开：

```bash
python scripts/raytrace/dashboard.py --start --build build-rt \
    --replay build-rt/crossing.h5
```

HDF5 文件保存路径系数、场景几何、目标运动和控制事件。回放时 BS 和 UE 重新运行，仿真器直接加载录制信道（旧版本录制缺少网格数据时，窗口以包围盒显示物体）。回放期间须保持采样率、载频、接收通道数和场景更新周期与录制时一致；目标运动完全由录制文件决定，启动时传入 `--replay` 并省略 `--example`。

| 场景 | 操作 |
| --- | --- |
| 无图形桌面环境运行 | 使用 `run.py --build build-rt --no-plots` 配合 `--record` 或 `--replay`。省略 `--seconds` 时按 `Ctrl+C` 停止。 |
| 连接本机已运行的会话 | 另开终端执行 `python scripts/raytrace/dashboard.py`。关闭该查看窗口不会停止原会话；自定义配置需传入相同的 `--bs` 和 `--ue`。 |
| 交互运行的同时录制 | 启动 `dashboard.py --start` 时附加 `--record` 和新文件名。切换场景前先结束录制。 |
| 保存单路原始 IQ | 在 BS 配置中启用 `simulation.recording.record_iq`，通过 `iq_channel` 选择下行（`0`）或单站阵元（`1` 至 `N`）。仿真器会在录制路径后追加 `.cf32`；50 MS/s 下单路复数浮点样本约需 400 MB/s 持续写入带宽。 |

## 仿真配置

启动器默认读取 `config/BS_Sim_RT.yaml` 和 `config/UE_Sim_RT.yaml`。两端的 `radio.radio_backend` 均须设为 `sim`，且 `rf_sampling.sample_rate` 与 `downlink.center_freq` 保持一致。可使用 `--bs` 和 `--ue` 指定配置文件副本；启动器会将本次生效的配置与三个进程的日志写入终端 `Run directory` 指定的目录。

### 射线追踪与采样处理

计算设备在两处独立选择：`simulation.sionna_rt.variant` 指定路径追踪设备（默认 `cuda_ad_mono_polarized`，在 NVIDIA GPU 上运行）；`simulation.channel_engine.backend` 指定 IQ 信道处理设备。命令行参数 `run.py --backend cpu` 仅修改后者。

编译时检测到 CUDA 编译器和 cuFFT 后，信道仿真器会启用 GPU 加速。给 CMake 配置命令加上 `-DOPENISAC_RAY_CUDA=OFF` 可仅编译 CPU 版 IQ 信道处理。Sionna RT 的射线追踪设备仍由 `variant` 选择。

如需全程在 CPU 上运行，可在 BS 配置的对应层级合并以下字段，并保留同级场景与其他参数：

```yaml
simulation:
  sionna_rt:
    variant: llvm_ad_mono_polarized
  channel_engine:
    backend: cpu
```

下表参数路径均相对于 BS 配置中的 `simulation`：

| 参数 | 模板值或可选项 | 说明 |
| --- | --- | --- |
| `channel_model` | `sionna_rt`、`replay` | 选择在线路径追踪或读取录制文件。命令行 `--record` 和 `--replay` 会自动设置对应模式。 |
| `sionna_rt.update_rate_hz` | 20 Hz | 每 50 ms 更新一次几何与路径；两次更新之间仍按各路径多普勒推进相位。 |
| `sionna_rt.prefetch_snapshots` | 8（范围 2–32） | 预先计算的场景帧数。减小可降低运动控制延迟，增大可吸收短时求解波动。 |
| `sionna_rt.max_depth` | 2 | 每条环境路径的最大交互次数；增大可纳入更多次反射。 |
| `sionna_rt.samples_per_src` | 65536 | 每个发射源的射线采样数；增大有助于捕捉小尺寸物体的反射路径。 |
| `sionna_rt.max_paths_per_link` | 128 | 每条链路保留的路径上限。环境路径与目标边带共用该额度，超出时保留增益较强的路径。 |
| `channel_engine.backend` | `auto`、`cuda`、`cpu` | IQ 处理设备。`auto` 优先选用可用的 CUDA 实现。 |
| `channel_engine.max_delay_us` | 20 µs | 覆盖最长传播路径的绝对时延（含多次反射）。 |
| `channel_engine.fractional_delay_taps` | 32 | 分数时延滤波器长度，取 4 至 128 之间的偶数。 |
| `channel_engine.rx_gain_db` | 36 dB | 接收信号增益。关闭 `simulation.snr_control_enable` 后，固定增益与噪声底便于观察遮挡和衰落。 |

若下一帧尚未计算完成，仿真器会沿用上一帧并按多普勒推进相位；日志中的 `late` 统计所用场景帧已滞后至少两个更新周期的 IQ 块数。

如需模拟互易上行，两端应配置 TDD，开启 `simulation.enable_uplink`，并将采样时钟偏差 `simulation.sample_rate_offset_ppm` 设为 `0`。

如需单独验证 [eRTM 双向定时](/zh-cn/docs/signal-processing/bistatic-sensing/#ertm-双向定时选项-1)对双站时延的校正效果，可从解析信道的 [eRTM 专用仿真模板](/zh-cn/docs/simulation/channel-simulator/#ertm-专用仿真模板)开始；本页城市场景默认仅启用下行。

### 感知查看器的初始设置

启动器通过 `--sim-config` 传入本次仿真配置，查看器单独保存仿真偏好。距离和多普勒两维默认使用 Blackman 窗和 4 倍补零，界面约每秒刷新 10 次，微多普勒视图默认关闭。

- **多阵元测角**：**Top Targets** 列出检测结果，单站多阵元时还在扇形图上显示目标方位。**AoA · Auto** 在 2–7 个阵元下采用 **Phase**，对同一时延–多普勒单元上各阵元的展开相位拟合斜率；8 个及以上阵元时采用 **Spectrum peak** 搜索 Bartlett 空间谱峰，也可手动切换。单阵元无法测角，阵元间距超过半波长时可能出现角度模糊。
- **亚格峰值拟合**：在感知主窗口展开 **Target Detection** 并勾选 **Peak interpolation**，即可对 FFT 与 OS-CFAR 检出的峰用 3×3 邻域对数功率做亚格拟合，并细化空间谱峰。补零与拟合可减小栅格跳动，但物理分辨率仍由带宽、观测时长和阵列孔径决定。
- **仿真检测预设**：OS-CFAR 在距离和多普勒两维各取每侧 7 个训练单元、5 个保护单元，峰值抑制半径为 5 格。单站门限偏移 13 dB、最低功率 −78 dB、色阶 −118 至 −14 dB；双站分别为 12 dB、−94 dB 和 −148 至 −42 dB。修改接收增益或噪声底后，应分别调整色阶和检测门限。

## 常见问题

- **场景窗口能打开，时钟没有走动。** 先看终端首条错误和运行目录中的 `ChannelSimulator.log`、`BS.log` 与 `UE.log`，并核对两端配置的载频和采样率。WSL 下找不到 OptiX 时，按 [Mitsuba 的 WSL 2 配置说明](https://mitsuba.readthedocs.io/en/stable/src/optix_setup.html)检查驱动库。
- **运动指令稍后才生效。** 已算好的场景帧会先播放完。20 Hz、预取 8 帧对应约 0.4 秒的预取时长，窗口下方会显示指令的生效样点。
- **窗口显示低于实时。** 顶部倍数是仿真时间与实际经过时间之比，达到 0.90× 显示实时；底部 FPS 是绘图速率，与场景更新率分开看。先用 `--no-plots` 排查，再检查阵列追踪方式、射线采样数和路径深度。
- **没有打开感知窗口。** 先检查是否传入了 `--no-plots`。单站需开启 BS 的 `simulation.enable_sensing_rx`，双站需开启 UE 的 `sensing.bi_enabled` 和 `network_output.bi_sensing_output_enabled`。使用 `run.py` 时可用 `--viewer-python` 指定装有 Qt 的 Python。
- **能看见谱峰，目标列表却为空。** 对照色阶与 **Target Detection** 中的检测门限，尤其是在改过增益或噪声底之后。目标提取、角度估计和微多普勒操作见[感知界面操作指南](/zh-cn/docs/tools-workflows/sensing-viewers/)。
