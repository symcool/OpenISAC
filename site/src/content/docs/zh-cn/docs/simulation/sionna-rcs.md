---
title: 生成与使用双站 RCS 表
description: 从目标网格生成双站雷达散射截面表，导入已有角度数据，配置车轮与旋翼微动，并读取各链路的散射结果。
---

双站雷达散射截面（RCS）用于描述目标在给定入射方向与观察方向下的散射强度，面积单位为 m²；换算为对数单位 dBsm 时以 1 m² 为参考（例如 10 m² 对应 10 dBsm）。同一目标在不同收发几何下的散射强度差异显著，因此查表时需同时指定目标坐标系中的发射方向与接收方向。

如需直接运行内置散射表，可先启动[城市无人机或路口场景](/zh-cn/docs/simulation/sionna-rt/)。本页说明如何解读双站 RCS 图、从 PLY 网格生成新表、导入水平双站数据、配置散射中心与微动，以及从录制文件中读取每条链路的散射统计。

## 角度定义与双站 RCS 图

方位角和俯仰角均在目标自身的局部坐标系中定义：发射方向**从目标指向 BS**，接收方向**从目标指向接收机**。方位角由 +X 轴向 +Y 轴递增，水平面上方的俯仰角为正。两条射线的三维夹角即场景窗口中显示的双站夹角。

![2.4 GHz、VV 极化下四旋翼与厢式车的双站 RCS 水平切面。横轴为接收方位角，纵轴为发射方位角。](/images/urban-bistatic-rcs.png)

图中收发俯仰角均为 0°。查表时先沿纵轴定位发射方位角，再沿横轴定位接收方位角。从左下到右上的主对角线上两个方向重合，对应单站 RCS。即使双站夹角相同，目标朝向变化也会改变收发两端相对于目标的方向。

以 `vehicle.ply` 为例，车头沿 −X 轴。当 BS 位于车头正前方（发射方位角 180°）时，不同接收方位对应的 RCS 如下：

| 接收机位置 | 接收方位角 | RCS |
| --- | --- | --- |
| 车头正前方 | 180° | 27.92 dBsm |
| 车侧 | 90° | 10.59 dBsm |
| 车尾正后方 | 0° | 40.78 dBsm |

接收机由车头正前方移至车侧时，RCS 下降约 17.3 dB。实际接收功率还取决于收发两段传播距离、遮挡状态以及各路径的相干叠加相位。

## 1. 从 PLY 网格生成双站 RCS 表

先按 [Sionna RT 信道仿真](/zh-cn/docs/simulation/sionna-rt/)完成环境搭建，在仓库根目录激活 `build-rt/env`，并将所需文件复制到独立目录。以下示例以 6° 方位角步长生成车身散射表：

```bash
mkdir -p build-rt/van
cp config/BS_Sim_RT.yaml build-rt/van/BS.yaml
cp config/raytrace/{urban_traffic.xml,urban_crossing.yaml,vehicle.ply,van_rcs.yaml} build-rt/van/
python scripts/raytrace/build_rcs.py build-rt/van/vehicle.ply \
    build-rt/van/vehicle-6deg.npz --frequency 2400000000 \
    --az-step 6 --elevation -5 0 2 4 6 10 20 35
```

生成器将目标表面视为理想导体，采用物理光学法计算远场散射：检查目标自身遮挡，对可见表面单元的散射场做相干叠加，输出垂直发射、垂直接收（VV）的单频 RCS 表。街道、建筑及其他车辆引起的遮挡在场景运行时计算，生成散射表时仅需目标自身网格。

| 参数 | 说明 |
| --- | --- |
| PLY | 以米为单位、三角面法向朝外的网格；原点、尺度和朝向须与场景对象及散射中心一致。 |
| `--frequency` | 载波频率，单位 Hz，须与 BS 和 UE 的 `downlink.center_freq` 一致；更换载频时需重新生成。 |
| `--az-step` | 方位角步长（度），取 1 至 180 之间能整除 360 的整数；存在较窄散射峰时可减小步长。 |
| `--elevation` | 严格递增的至少两个俯仰角，均位于 −90° 与 90° 之间（不含端点），收发共用。目标高于收发机（如无人机）时应覆盖负俯仰角。 |
| `--resolution` | 表面积分细分的最大边长为波长除以此值，默认 `4`，最小 `2`；增大可提高表面采样密度。 |
| `--variant` | 默认 `llvm_ad_mono_polarized` 在 CPU 上计算可见性；设为 `cuda_ad_mono_polarized` 可在 NVIDIA GPU 上执行射线追踪。 |

上述参数在每端包含 60 个方位角和 8 个俯仰角（共 480 个方向）。由互易性，交换收发方向得到相同 RCS，因此文件仅保存含对角线在内的 115,440 组方向组合。仿真查表时方位角按 360° 周期环绕，俯仰角超出范围时钳位至边界值，并在功率域执行线性插值。

可直接读取新表核对车头、车侧与车尾三个方向。`RcsGrid` 的四个参数依次为发射方位角、发射俯仰角、接收方位角和接收俯仰角，返回单位为 m²：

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

## 2. 在场景中使用新表

在 `build-rt/van/van_rcs.yaml` 中仅替换 `rcs_grid` 字段并保留 `centres`。`urban_crossing.yaml` 中两辆车均引用该散射文件，因此会同时启用新表：

```yaml
rcs_grid: vehicle-6deg.npz
```

在 `build-rt/van/BS.yaml` 中更新以下两个字段，保留其余配置。使用散射中心时，运动文件中的 `tx_pattern` 和 `rx_pattern` 必须保持默认的全向模式 `iso`：

```yaml
simulation:
  sionna_rt:
    scene: urban_traffic.xml
    scenario: urban_crossing.yaml
```

使用自定义 BS 配置启动仿真并省略 `--example`：

```bash
python scripts/raytrace/dashboard.py --start --build build-rt \
    --bs build-rt/van/BS.yaml --no-plots
```

场景窗口底部会列出 `outbound` 与 `inbound` 的双站夹角、整车 RCS 和可见散射中心数。由于路口场景存在收发高度差且车辆朝向随运动变化，实时读数按当前时刻的四个角度查表；前文水平切面图仅对应收发俯仰角均为 0° 的情形。

### 导入已有的水平双站数据

若已有固定俯仰角的水平双站数据，可将散射文件中的 `rcs_grid` 替换为 `aspect_table`（两者二选一），并保留 `centres`。以下示例取自上图的车辆水平切面（90° 步长）：

```yaml
aspect_table:
  azimuth_deg: [0, 90, 180, 270]
  rcs_dbsm:
    - [29.08, 10.77, 40.78, 10.83]
    - [10.77, 32.97, 10.59, 45.50]
    - [40.78, 10.59, 27.92, 10.68]
    - [10.83, 45.50, 10.68, 32.97]
```

`azimuth_deg` 须严格递增，0° 与 360° 仅保留其一。矩阵行对应发射方位角，列对应接收方位角，单位为 dBsm；收发共用同一角度网格，矩阵应为对称方阵。仅凭单站数据只能确定主对角线，非对角元素需要不同收发方向的散射数据。`aspect_table` 仅按方位角查表；当目标高度变化较大时，应使用包含俯仰维度的 `rcs_grid`。

## 3. 配置散射中心与微动

在运动 YAML 中通过 `objects.<名称>.scattering` 指向散射文件。启用后，Sionna RT 负责计算环境多径，目标网格仍参与遮挡，目标回波由散射中心生成。如需直接观察目标网格材质的反射，移除该对象的 `scattering` 字段即可。

以下为 `van_rcs.yaml` 中的车头格栅条目。`offset_m` 为相对目标中心的位移，`normal` 为方向瓣法向，均定义在目标局部坐标系中：

```yaml
- name: grille
  offset_m: [-2.02, 0, -0.2]
  normal: [-1, 0, 0]
  floor_m2: 0.18
  lobe_m2: 9
  half_power_deg: 11
```

- `floor_m2` 指定基础响应，`lobe_m2` 指定方向瓣增量，`half_power_deg` 控制方向瓣半功率宽度，`phase_deg` 设置部件初相。
- 配置 `rcs_grid` 或 `aspect_table` 时，各散射中心按当前方向响应权重分配整车 RCS；省略散射表时，各中心响应直接作为其散射截面（单位 m²）。
- 仿真器为每个中心独立计算传播距离、时延、相位与多普勒；仅当 BS 到中心、中心到接收机两段路径均未被遮挡时才输出对应路径，并在接收端相干叠加。

**旋翼微动**：`quadrotor.yaml` 中 `rotor_1` 的 `spin` 配置如下，置于对应散射中心条目下：

```yaml
spin: {plane: xy, radius_m: 0.36, blades: 2, orders: 20, keep_pairs: 4, rps: 31, phase_deg: 80}
```

`rps` 为带符号转速（单位转/秒）。两片叶片以 31 转/秒旋转时，叶片通过频率为 62 Hz，候选边带相对机身多普勒偏移 62 Hz 的整数倍。`orders: 20` 计算至第 20 阶谐波，`keep_pairs: 4` 保留最强的四对正负边带；主导边带会随观察方向变化。

**车轮微动**：`plane: xz` 按车身纵向速度与 `radius_m` 计算转速，`blades` 表示等间距轮辐数。增加边带数后，若录制帧中出现 `truncated: true`，可调高 `simulation.sionna_rt.max_paths_per_link` 以保留更多路径参与 IQ 合成。

## 读取录制文件中的散射结果

在仓库根目录激活 `build-rt/env` 后，可读取[录制与回放](/zh-cn/docs/simulation/sionna-rt/#3-录制与回放)生成的 `build-rt/crossing.h5`，提取最接近第 4 秒的一帧并对比同一车辆的两条链路（`rx=0` 为 UE，`rx=1` 为 BS 首阵元）：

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

在原始路口场景的第 4 秒，两个接收端均可见全部 14 个散射中心；UE 方向整车截面为 385.28 m²，BS 首阵元方向为 1607.46 m²。可见中心数相同，但因观察方向不同，整车散射截面存在差异。

`total_m2` 为该方向组合下的整车截面，`visible_m2` 为可见中心所分配的截面之和。查看 `tx_blocked` 和 `rx_blocked` 可判断被遮挡的链路，读取 `tx_az_deg`、`tx_el_deg`、`rx_az_deg` 和 `rx_el_deg` 可核对当时的收发角度。同一帧的 `paths` 中，目标路径还记录了部件名 `centre`、谐波阶数 `harmonic` 及该谱线的散射截面 `rcs_m2`。

如需复现[遮挡物实验](/zh-cn/docs/simulation/sionna-scenes/#3-在车辆与-ue-之间添加遮挡物)，在录制命令中以 `--bs build-rt/junction/BS.yaml` 替代 `--example urban_crossing` 并输出至新文件，随后替换上述脚本中的文件路径。此时第 4 秒的 UE 记录中，`total_m2` 为 15.27 m²，`visible_m2` 为 0 m²。由于遮挡物实验同时修改了车速，如需单独隔离遮挡物的影响，两次录制应使用相同的车速配置。
