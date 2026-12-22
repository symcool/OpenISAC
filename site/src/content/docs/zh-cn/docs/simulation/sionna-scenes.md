---
title: 自定义场景与目标运动
description: 修改路口车辆的轨迹，添加遮挡物，对照单站与双站回波，并调整 BS 接收阵列。
---

本页说明如何复制并修改 Sionna RT 场景文件，调整目标运动轨迹、在指定链路中插入遮挡物以对比单站与双站回波变化，以及配置 BS 接收阵列与在线运动控制。

开始前请先完成 [Sionna RT 信道仿真](/zh-cn/docs/simulation/sionna-rt/)中的环境搭建，并在仓库根目录激活 `build-rt/env`。以下操作在独立副本目录中进行，便于与原场景对比。

## 1. 复制路口场景

```bash
mkdir -p build-rt/junction
cp config/BS_Sim_RT.yaml build-rt/junction/BS.yaml
cp config/raytrace/{urban_traffic.xml,urban_crossing.yaml,vehicle.ply,van_rcs.yaml,vehicle-vv.npz} build-rt/junction/
```

在 `build-rt/junction/BS.yaml` 中找到 `simulation.sionna_rt`，仅修改以下两个文件名，保留其余参数：

```yaml
simulation:
  sionna_rt:
    scene: urban_traffic.xml
    scenario: urban_crossing.yaml
```

| 文件 | 用途 | 相对路径基准 |
| --- | --- | --- |
| `BS.yaml` | 选择场景、运动文件和 BS 接收阵列 | `scene` 和 `scenario` 相对于 BS 配置所在目录 |
| `urban_traffic.xml` | 定义建筑、路面、材质和车辆网格 | `vehicle.ply` 相对于 XML 文件所在目录 |
| `urban_crossing.yaml` | 配置收发机位置、车辆轨迹、朝向和散射文件 | `scattering` 相对于运动 YAML 所在目录 |
| `van_rcs.yaml` | 定义车身、车轮等散射中心和整车 RCS 表 | `rcs_grid` 相对于散射 YAML 所在目录 |

## 2. 修改车辆轨迹与速度

编辑副本 `urban_crossing.yaml`，将 `objects.outbound` 的速度由 8 m/s 调整为 6.4 m/s，单程时长由 8 秒调整为 10 秒，保留另一辆车 `inbound` 及文件开头的收发机位置：

```yaml
objects:
  outbound:
    position: [53.2, -32, 1.1]
    velocity: [0, 6.4, 0]
    leg_seconds: 10
    heading_offset_deg: 180
    scattering: van_rcs.yaml
```

XML 中的 `mesh-outbound` 对应运动文件中的 `outbound`。坐标按 `[x, y, z]` 排列，单位为 m，Z 轴朝上。车辆从 `y = -32 m` 处沿 Y 轴正向行驶；修改后于第 5 秒经过 BS–UE 连线，第 10 秒到达 `y = 32 m` 处折返，起点与终点保持不变。

```bash
python scripts/raytrace/dashboard.py --start --build build-rt \
    --bs build-rt/junction/BS.yaml --no-plots
```

此处仅通过 `--bs` 指定自定义配置并省略 `--example`，避免内置预设覆盖文件选择。在第 4 秒记录窗口下方 `outbound` 的可见散射中心数，随后关闭窗口。

## 3. 在车辆与 UE 之间添加遮挡物

在副本 `urban_traffic.xml` 的 `</scene>` 前插入以下节点。该场景已定义混凝土材质 `concrete`；单位立方体默认边长为 2，按下方比例缩放和平移后，挡板厚 0.3 m、宽 5 m、高 4 m，底面位于地面高度：

```xml
<shape type="cube" id="mesh-screen">
    <transform name="to_world">
        <scale x="0.15" y="2.5" z="2"/>
        <translate x="63" y="-3.3" z="2"/>
    </transform>
    <ref id="concrete" name="bsdf"/>
</shape>
```

重新运行上一步的启动命令。第 4 秒时，车辆位于 `[53.2, -6.4, 1.1]`，UE 位于 `[74, 0, 2]`；车辆至 UE 的路径被挡板遮挡，返回 BS 的路径仍保持畅通。

![两次仿真中同一辆车的可见散射中心数。第 4 秒，单站均为 14 个，加挡板后双站由 14 个降至 0 个。](/images/sionna-rt/visibility.png)

左图统计返回 BS 首阵元的可见中心数，右图统计到达 UE 的可见中心数。横轴为仿真时间，实线对应原场景，虚线对应添加挡板后的场景。场景窗口底部显示的是右图的双站计数：第 4 秒时 `outbound` 由 `14/14` 降至 `0/14`，第 6 秒驶出遮挡区后恢复为 `14/14`。

**对照感知谱图**：打开 **单站感知** 与 **双站感知**，跟踪该车辆的谱峰变化。可见计数仅统计目标各散射中心的两段直连路径，直达波、建筑反射和另一辆车的回波仍可能出现在谱图中。如需逐目标、逐链路核对数值，见[读取录制文件中的散射结果](/zh-cn/docs/simulation/sionna-rcs/#读取录制文件中的散射结果)。

## 4. 布置收发机与阵列

运动文件中的 `bs` 表示发射天线位置，`mono_rx` 表示 BS 接收阵列首阵元位置，两者须物理分离；`ue.position` 为 UE 起始位置。天线姿态 `tx_orientation`、`rx_orientation` 和 `ue.orientation` 均以弧度为单位：

```yaml
bs: [8, 0, 4]
mono_rx: [8, 0.2, 4]
array_axis: [0, 1, 0]
ue:
  position: [74, 0, 2]
```

`array_axis` 为从首阵元指向相邻阵元的单位向量，此处阵列沿 Y 轴正向排列。在 BS 配置中，`sensing.rx_channel_count: 4` 与 `simulation.array_spacing_m: 0.04283` 表示 4 阵元、间距 42.83 mm，第 4 个阵元的 Y 坐标为 `0.2 + 3 × 0.04283 = 0.32849 m`。

在 **场景与阵列** 中可修改 **单站 RX 数** 和 **阵元间距**。点击 **应用并重启仿真** 后，新参数仅作用于当前会话，不修改磁盘上的原始配置文件。

- 勾选 **均匀平面波简化**（`simulation.sionna_rt.synthetic_array: true`）时，各阵元共用首阵元的路径幅度、时延和多普勒，仅按到达方向计算相位差。
- 如需模拟阵列不同阵元受遮挡程度不同的情况，取消勾选以启用逐阵元追踪；阵元数越多，每次更新需要求解的链路数也越多。

## 5. 自定义目标与环境

**复用相近几何模板**：`wall.xml` 搭配 `static.yaml` 可用于单墙反射测试；`road.xml` 搭配 `vehicle.yaml` 保持 UE 静止，搭配 `blockage.yaml` 用于车辆遮挡场景；`drone.xml` 搭配 `drone.yaml` 提供机身始终朝向 BS 的二维俯视飞行场景。

**添加运动目标**：在 XML 中复制目标 `shape` 节点并指定唯一 ID（例如 `mesh-van3`），将 `filename` 指向目标网格；再在运动 YAML 的 `objects` 下添加对应条目 `van3`，配置起始位置与速度。若沿用路口场景的车辆双站散射与车轮微动，直接设置 `scattering: van_rcs.yaml`；若更换为其他目标模型，请按[生成与使用双站 RCS 表](/zh-cn/docs/simulation/sionna-rcs/)更新网格、散射中心和散射表。

| 运动模式 | 运动 YAML 配置 |
| --- | --- |
| 匀速直线运动 | 通过 `velocity` 指定三轴速度（单位 m/s）。省略 `leg_seconds` 时保持匀速，直至收到新的运动指令。 |
| 固定朝向 | 通过 `yaw_deg` 指定绕 Z 轴的偏航角（单位度）。 |
| 随速度方向转向 | `heading_offset_deg` 在水平速度方向上叠加偏角；本场景车头沿网格 −X 轴，故设为 180°。 |
| 机身始终朝向 BS | 设置 `face_bs: true`，使目标局部 +X 轴指向 BS 的水平投影方向。 |

**选择传播路径类型**：在 BS 配置的 `simulation.sionna_rt` 下，`los` 控制直达路径，`direct_leakage` 控制 BS 发射到本机接收阵列的直泄；`specular_reflection`、`diffuse_reflection`、`refraction` 和 `diffraction` 分别开关镜面反射、漫反射、折射与绕射。对比不同布局时应保持 `seed` 一致。仅验证自由空间直达路径时，可使用无遮挡的 `static.yaml`，开启 `los`，将 `max_depth` 设为 `0` 并关闭反射、折射与绕射。

### 运行时修改目标运动

在 **运动控制** 中选择目标并修改其位置或速度；手动调整会结束该目标的自动往返。对于 `mobile.yaml` 等定义了 `shuttle_limits` 的场景，启动 `dashboard.py --start` 时附加 `--shuttle` 会默认勾选窗口底部的 **自动往返**，使目标在设定的 X 坐标边界内往返运动。

也可在场景运行期间，于仓库根目录另开终端向本机 ZeroMQ 控制端口发送 JSON 指令。以下示例停止 `outbound` 的运动，返回的 `effective_sample` 为指令生效时刻相对首个发射样本的索引：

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

`simulation.sionna_rt.control_port` 默认为 `10003`。实时目标位置、传播路径和散射统计由 `truth_port`（默认 `10004`）通过 ZeroMQ PUB 发布，使用 SUB socket 订阅空前缀即可接收 JSON 数据。
