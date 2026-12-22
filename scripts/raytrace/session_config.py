"""Load a scene and stage an isolated configuration for the SIM processes."""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from PyQt6.QtWidgets import (
    QCheckBox,
    QDialog,
    QDoubleSpinBox,
    QFileDialog,
    QGridLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QSpinBox,
)
import yaml

from scattering import load_targets

C = 299_792_458.0

CONFIG = Path(__file__).resolve().parents[2] / "config"


def mapping(path):
    result = yaml.safe_load(Path(path).read_text())
    if not isinstance(result, dict):
        raise ValueError(f"Expected a YAML mapping in {path}")
    return result


@dataclass
class Profile:
    bs_path: Path
    ue_path: Path
    bs: dict
    ue: dict

    @classmethod
    def load(cls, bs_path, ue_path):
        bs_path, ue_path = Path(bs_path).resolve(), Path(ue_path).resolve()
        bs, ue = mapping(bs_path), mapping(ue_path)
        opts = bs["simulation"]["sionna_rt"]
        for k in ("scene", "scenario"):
            opts[k] = str((bs_path.parent / opts[k]).resolve())
        return cls(bs_path, ue_path, bs, ue)

    @property
    def rt(self):
        return self.bs["simulation"]["sionna_rt"]

    @property
    def sensors(self):
        return self.bs["sensing"]["rx_channel_count"]

    @property
    def pitch(self):
        sim = self.bs["simulation"]
        pitch = sim.get("array_spacing_m", 0)
        if pitch > 0:
            return pitch
        return sim.get("array_spacing_lambda", 0.5) * C / self.bs["downlink"]["center_freq"]

    def configure(self, scene, scenario, count, pitch, synthetic):
        result = deepcopy(self)
        result.rt.update(
            scene=str(Path(scene).resolve()),
            scenario=str(Path(scenario).resolve()),
            synthetic_array=synthetic,
        )
        result.bs["simulation"]["array_spacing_m"] = pitch
        result.bs["sensing"]["rx_channel_count"] = count
        # The BS normalizer extends an undersized list from channel zero.
        # Remove excess entries so a saved configuration cannot restore old receivers.
        if "rx_channels" in result.bs["sensing"]:
            result.bs["sensing"]["rx_channels"] = result.bs["sensing"]["rx_channels"][:count]
        result.check()
        return result

    def check(self, geometry=True):
        if not 1 <= self.sensors <= 32 or not np.isfinite(self.pitch) or self.pitch <= 0:
            raise ValueError("需要 1 至 32 路单站接收和正阵元间距")
        for cfg in (self.bs, self.ue):
            if cfg["radio"]["radio_backend"] != "sim":
                raise ValueError("仅支持 SIM 配置")
            if (
                cfg["rf_sampling"]["sample_rate"] != self.bs["rf_sampling"]["sample_rate"]
                or cfg["downlink"]["center_freq"] != self.bs["downlink"]["center_freq"]
            ):
                raise ValueError("BS 和 UE 需使用相同的采样率和载频")
        if geometry:
            xml = ET.parse(self.rt["scene"])
            if xml.getroot().tag != "scene":
                raise ValueError("请选择 Sionna / Mitsuba XML 场景")
            motion = mapping(self.rt["scenario"])
            load_targets(motion, Path(self.rt["scenario"]).parent, self.bs["downlink"]["center_freq"])
            for value in (
                motion["bs"],
                motion["mono_rx"],
                motion["ue"]["position"],
                *[v["position"] for v in motion.get("objects", {}).values()],
            ):
                vec = np.asarray(value, dtype=float)
                if vec.shape != (3,) or not np.isfinite(vec).all():
                    raise ValueError("位置应为三个有限坐标")
            axis = np.asarray(motion.get("array_axis", [0, 1, 0]), dtype=float)
            if axis.shape != (3,) or not np.isclose(np.linalg.norm(axis), 1):
                raise ValueError("array_axis 应为三维单位向量")
            for name, limits in motion.get("shuttle_limits", {}).items():
                if len(limits) != 2 or not np.isfinite(limits).all() or limits[0] >= limits[1]:
                    raise ValueError(f"{name} 的往返范围无效")


class Setup(QDialog):
    def __init__(self, parent, profile):
        super().__init__(parent)
        self.setWindowTitle("加载场景与阵列配置")
        self.setMinimumWidth(660)
        self.result_profile = None
        g = QGridLayout(self)
        g.setContentsMargins(22, 20, 22, 20)
        g.setSpacing(12)
        self.paths = []
        for i, title in enumerate(("基站 YAML", "终端 YAML", "场景 XML", "运动 YAML")):
            g.addWidget(QLabel(title), i, 0)
            edit = QLineEdit()
            edit.setStyleSheet("background:#172438;border:1px solid #42516b;border-radius:4px;padding:7px")
            g.addWidget(edit, i, 1, 1, 4)
            self.paths.append(edit)
            b = QPushButton("选择…")
            b.clicked.connect(lambda checked, k=i: self.choose(k))
            g.addWidget(b, i, 5)
        self.count = QSpinBox()
        self.count.setRange(1, 32)
        self.count.setStyleSheet(self.paths[0].styleSheet())
        self.pitch = QDoubleSpinBox()
        self.pitch.setRange(0.001, 1e6)
        self.pitch.setDecimals(4)
        self.pitch.setSuffix(" mm")
        self.synthetic = QCheckBox("均匀平面波简化")
        self.synthetic.setToolTip(
            "勾选时以首个阵元为参考，共用路径增益、时延和多普勒，仅按来波方向补相位。\n取消勾选后逐阵元追踪。"
        )
        g.addWidget(QLabel("单站 RX 数"), 4, 0)
        g.addWidget(self.count, 4, 1)
        g.addWidget(QLabel("阵元间距"), 4, 2)
        g.addWidget(self.pitch, 4, 3)
        g.addWidget(self.synthetic, 4, 4, 1, 2)
        g.addWidget(
            QLabel("载频、采样率及感知参数由 BS / UE 提供。阵列方向、位置和运动来自运动 YAML。"), 5, 0, 1, 6
        )
        b = QPushButton("应用并重启仿真")
        b.setObjectName("primary")
        b.clicked.connect(self.apply)
        g.addWidget(b, 6, 4, 1, 2)
        self.populate(profile)

    def populate(self, profile):
        for field, path in zip(
            self.paths, (profile.bs_path, profile.ue_path, profile.rt["scene"], profile.rt["scenario"])
        ):
            field.setText(str(path))
            field.setReadOnly(field in self.paths[:2])
        self.count.setValue(profile.sensors)
        self.pitch.setValue(profile.pitch * 1000)
        self.synthetic.setChecked(profile.rt.get("synthetic_array", True))

    def choose(self, i):
        path, _ = QFileDialog.getOpenFileName(
            self, "加载文件", self.paths[i].text(), "XML (*.xml)" if i == 2 else "YAML (*.yaml *.yml)"
        )
        if not path:
            return
        if i == 0:
            try:
                self.populate(Profile.load(path, self.paths[1].text()))
            except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as e:
                QMessageBox.warning(self, "无法读取基站配置", str(e))
        else:
            self.paths[i].setText(path)

    def apply(self):
        bs, ue, scene, motion = [w.text() for w in self.paths]
        try:
            self.result_profile = Profile.load(bs, ue).configure(
                scene, motion, self.count.value(), self.pitch.value() / 1000, self.synthetic.isChecked()
            )
        except (OSError, ValueError, KeyError, TypeError, ET.ParseError, yaml.YAMLError) as e:
            QMessageBox.warning(self, "配置无效", str(e))
            return
        self.accept()
