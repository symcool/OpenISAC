#!/usr/bin/env python3
"""Sionna scene viewer and launcher for the OpenISAC fast sensing viewers."""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import tempfile

from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QIcon, QSurfaceFormat
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QVBoxLayout,
    QWidget,
)
import yaml

from presets import URBAN, select_example
from scene_feed import SceneFeed
from session_config import Profile, Setup, mapping
from timing import ClockWindow, MIN_REALTIME_RATIO, real_time
from viewers import close_viewer, enabled_viewers, launch_viewer
from viewport import BI, MONO, SceneView, font, location

ROOT = Path(__file__).resolve().parents[2]
STYLE = """
QMainWindow, QDialog, QWidget#base { background: #080f19; }
QWidget { color: #e6edf6; }
QFrame#card { background: #101a29; border: 1px solid #243249; border-radius: 12px; }
QFrame#top { background: #0e1725; border-bottom: 1px solid #202d40; }
QLabel#dim {color: #94a7c0;}
QPushButton, QComboBox, QDoubleSpinBox {
    background: #172438; border: 1px solid #2c3c53; border-radius: 6px;
    padding: 5px 11px; color: #c9d9eb; min-height: 18px;
}
QPushButton:hover, QComboBox:hover { background: #20354b; border-color: #48748b; }
QPushButton:pressed, QPushButton:checked { background: #143a45; border-color:#276572; color:#61e7e1; }
QPushButton#primary {background:#51e0c3; color:#09242e; border:1px solid #60e5d1; font-weight: bold; }
QPushButton#primary:hover{background:#83f4dc;}
QPushButton:disabled { color: #73879c; background:#142030; border-color:#273449;}
QComboBox { padding: 4px 8px; }
QComboBox QAbstractItemView {background:#142237; color:#e6edf6; selection-background-color:#2b485f; padding: 4px;}
QCheckBox {spacing:7px;}
QCheckBox::indicator {width: 12px; height:12px; border-radius:4px; border:1px solid #415573;}
QCheckBox::indicator:checked {background:#4ee4c4; border-color:#4ee4c4;}
QToolTip {color:#e1f2ff; background:#122032; border:1px solid #36506c; padding:4px;}
"""


def caption(text, size=13, dim=False, strong=False, number=False):
    widget = QLabel(text)
    widget.setFont(font(size, strong, number))
    if dim:
        widget.setObjectName("dim")
    return widget


def button(text, action, tip=None, check=False):
    b = QPushButton(text)
    b.setCursor(Qt.CursorShape.PointingHandCursor)
    b.setCheckable(check)
    b.clicked.connect(action)
    if tip:
        b.setToolTip(tip)
    return b


def row(layout, height=48):
    bar = QWidget()
    bar.setFixedHeight(height)
    h = QHBoxLayout(bar)
    h.setContentsMargins(16, 0, 16, 0)
    h.setSpacing(10)
    layout.addWidget(bar)
    return h


def card():
    frame = QFrame()
    frame.setObjectName("card")
    layout = QVBoxLayout(frame)
    layout.setSpacing(0)
    layout.setContentsMargins(1, 1, 1, 1)
    return frame, layout


def site_logo():
    """Use the site's dark-background logo, including on minimal Linux Qt builds."""
    path = ROOT / "site/public/images/logo_light.svg"
    pix = QIcon(str(path)).pixmap(360, 180)
    if pix.isNull() and shutil.which("rsvg-convert") and path.is_file():
        result = subprocess.run(["rsvg-convert", "-h", "180", str(path)], capture_output=True)
        pix.loadFromData(result.stdout)
    return pix


class Motion(QDialog):
    def __init__(self, owner):
        super().__init__(owner)
        self.setWindowTitle("运动控制  ·  OpenISAC")
        self.owner = owner
        self.setMinimumWidth(480)
        g = QGridLayout(self)
        g.setContentsMargins(22, 22, 22, 20)
        g.setSpacing(13)
        self.target = QComboBox()
        self.state = owner.scene.state
        for obj in dict.fromkeys([*self.state["objects"], *self.state["bounds"]]):
            self.target.addItem(
                {
                    "drone": "无人机   drone",
                    "car": "目标车辆   car",
                    "ue": "移动终端   ue",
                    "wall": "墙面   wall",
                }.get(obj, obj),
                obj,
            )
        g.addWidget(caption("控制对象", 15, strong=True), 0, 0)
        g.addWidget(self.target, 0, 1, 1, 3)
        self.values = []
        for i, axis in enumerate("XYZ"):
            g.addWidget(caption(axis, 13, True), 1, i + 1)
        self.set_pos = QCheckBox("位置  (m)")
        g.addWidget(self.set_pos, 2, 0)
        g.addWidget(caption("速度  (m/s)"), 3, 0)
        for i in range(6):
            spin = QDoubleSpinBox()
            spin.setRange(-10000 if i < 3 else -250, 10000 if i < 3 else 250)
            spin.setDecimals(2)
            spin.setSingleStep(1.0 if i < 3 else 0.1)
            if i < 3:
                self.set_pos.toggled.connect(spin.setEnabled)
                spin.setEnabled(False)
            self.values.append(spin)
            g.addWidget(spin, 2 + i // 3, i % 3 + 1)
        g.addWidget(caption("不勾选位置时，物体将从当前位置继续运动。", 12, True), 4, 0, 1, 4)
        g.addWidget(button("停止运动", lambda: self.submit(True)), 5, 0, 1, 2)
        ok = button("应用到场景", lambda: self.submit(False))
        ok.setObjectName("primary")
        g.addWidget(ok, 5, 2, 1, 2)
        self.target.currentIndexChanged.connect(self.load)
        self.load()

    def load(self):
        obj = self.target.currentData()
        pos = location(self.state, obj)
        vel = self.state["objects"].get(obj, {}).get("velocity", [0.0, 0.0, 0.0])
        for w, v in zip(self.values, [*pos, *vel]):
            w.setValue(v)
        self.set_pos.setChecked(False)

    def submit(self, stop):
        values = [s.value() for s in self.values]
        command = dict(name=self.target.currentData(), velocity=[0.0, 0.0, 0.0] if stop else values[3:])
        if self.set_pos.isChecked() and not stop:
            command["position"] = values[:3]
        self.owner.shuttle.setChecked(False)
        self.owner.send(command)
        self.accept()


def bistatic_readout(state):
    labels = []
    for entry in state.get("scattering", []):
        if entry["rx"]:
            continue
        db = 10 * math.log10(entry["total_m2"]) if entry["total_m2"] else -math.inf
        labels.append(
            f"{entry['target']}   {entry['bistatic_deg']:.1f}°   {db:+.1f} dBsm   {entry['visible']}/{entry['centres']}"
        )
    return "双站 RCS     " + "     ·     ".join(labels) if labels else ""


class Dashboard(QMainWindow):
    def __init__(self, profile, loop=False, replay=False, managed=False):
        super().__init__()
        self.profile = profile
        self.next_profile = None
        self.child = None
        bs = profile.bs
        motion = mapping(profile.rt["scenario"]) if not replay else {}
        self.limits = motion.get("shuttle_limits", {})
        self.rx = SceneFeed(profile.rt)
        self.auto_plots = False
        self.viewers = {}
        self.viewer_buttons = {}
        self.tmp = tempfile.TemporaryDirectory(prefix="oisac-plots-")
        self.frames = 0
        self.fs = bs["rf_sampling"]["sample_rate"]
        self.replay = replay
        self.setWindowTitle("OpenISAC · Sionna RT")
        self.setMinimumSize(980, 560)
        self.resize(1590, 940)
        self.speed = ClockWindow()
        self.ratio = None
        self.stats = time.monotonic()
        self.fps = 0
        self.last_state = None
        self.last_command = {}
        self.dialog = None
        self.status_until = 0.0
        self.next_metrics = 0.0
        base = QWidget()
        base.setObjectName("base")
        self.setCentralWidget(base)
        root = QVBoxLayout(base)
        root.setSpacing(0)
        root.setContentsMargins(0, 0, 0, 0)
        header = QFrame()
        header.setObjectName("top")
        root.addWidget(header)
        header.setFixedHeight(68)
        nav = QHBoxLayout(header)
        nav.setContentsMargins(20, 0, 22, 0)
        nav.setSpacing(14)
        logo = site_logo()
        brand = caption("OpenISAC", 22, strong=True)
        if not logo.isNull():
            self.setWindowIcon(QIcon(logo))
            thumb = logo.scaledToHeight(168, Qt.TransformationMode.SmoothTransformation)
            thumb.setDevicePixelRatio(3.0)
            brand.setPixmap(thumb)
        nav.addWidget(brand)
        for key, name in (("mono", "单站感知"), ("bi", "双站感知")):
            btn = button(name, lambda checked, k=key: self.start_viewer(k))
            btn.setEnabled(key in enabled_viewers(bs, profile.ue))
            self.viewer_buttons[key] = btn
            nav.addWidget(btn)
        nav.addStretch()
        self.badge = caption("连接中", 13, strong=True)
        self.badge.setMinimumWidth(100)
        self.clock = caption("00:00:00.0", 15, number=True)
        self.ratio_label = caption("— ×", 15, number=True)
        self.ratio_label.setToolTip(
            f"最近 5 秒的仿真时间 / 墙钟时间。达到 {MIN_REALTIME_RATIO:.2f}× 判为实时。"
        )
        nav.addWidget(self.badge)
        nav.addWidget(self.ratio_label)
        nav.addWidget(self.clock)
        nav.addWidget(caption("│", 17, True))
        nav.addWidget(caption(f"{self.fs / 1e6:g} MS/s", 15, strong=True))
        nav.addWidget(caption(f"{bs['downlink']['center_freq'] / 1e9:.2f} GHz", 15, strong=True))
        nav.addSpacing(4)
        self.pause = button("冻结画面", self.freeze, "只冻结显示，后台继续运行", True)
        nav.addWidget(self.pause)
        self.edit = button("运动控制", self.control)
        self.edit.setObjectName("primary")
        nav.addWidget(self.edit)
        columns = QVBoxLayout()
        columns.setContentsMargins(16, 14, 16, 0)
        root.addLayout(columns, 1)
        frame, area = card()
        columns.addWidget(frame)
        bar = row(area, 49)
        bar.addWidget(caption("Sionna RT", 17, strong=True))
        self.scene_name = caption(Path(profile.rt["scene"]).name[:22], 13, True)
        bar.addWidget(self.scene_name)
        if managed:
            bar.addWidget(button("场景与阵列", self.configure))
        bar.addStretch()
        self.scene = SceneView(motion.get("view") == "xy")
        self.path_count = caption("", 13, True)
        bar.addWidget(self.path_count)
        bar.addSpacing(3)
        bar.addWidget(button("俯视", lambda: self.scene.reset(True)))
        bar.addWidget(button("复位视角", lambda: self.scene.reset(False)))
        area.addWidget(self.scene, 1)
        self.scene.setToolTip("左键旋转，右键平移，滚轮缩放")
        foot = row(area, 41)
        for attr, text, color in (("bi", "下行 / 双站", BI), ("mono", "单站回波", MONO)):
            check = QCheckBox(text)
            check.setChecked(True)
            check.setStyleSheet(f"QCheckBox::indicator:checked {{background:{color};border-color:{color};}}")
            check.toggled.connect(lambda value, k=attr: self.layer(k, value))
            foot.addWidget(check)
        foot.addStretch()
        self.rcs = caption("", 13, strong=True)
        self.rcs.setToolTip("目标名  ·  双站夹角  ·  目标散射截面  ·  两段均可见的散射中心数 / 总数")
        foot.addWidget(self.rcs)
        foot.addStretch()
        self.shuttle = QCheckBox("自动往返")
        self.shuttle.setToolTip("按运动 YAML 的 shuttle_limits 沿原轨迹返回。手动控制会结束往返。")
        self.shuttle.setChecked((loop or motion.get("shuttle", False)) and bool(self.limits))
        self.shuttle.setVisible(bool(self.limits))
        foot.addWidget(self.shuttle)
        foot.addSpacing(5)
        self.camera_help = caption("左键旋转  ·  右键平移  ·  滚轮缩放", 12, True)
        foot.addWidget(self.camera_help)
        bottom = row(root, 35)
        self.notice = caption("等待仿真器发布场景…", 12, True)
        self.perf = caption("", 12, True)
        bottom.addWidget(self.notice)
        bottom.addStretch()
        bottom.addWidget(self.perf)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.timer.start(48)

    def start_viewer(self, key):
        if key in self.viewers and self.viewers[key].poll() is None:
            return
        mono = key == "mono"
        path = Path(self.tmp.name) / ("BS.yaml" if mono else "UE.yaml")
        path.write_text(yaml.safe_dump(self.profile.bs if mono else self.profile.ue, sort_keys=False))
        self.viewers[key] = launch_viewer(key, path)
        self.viewer_buttons[key].setEnabled(False)

    def configure(self):
        dialog = Setup(self, self.profile)
        if dialog.exec():
            self.next_profile = dialog.result_profile
            self.close()

    def layer(self, attr, value):
        setattr(self.scene, attr, value)
        self.scene.update()

    def freeze(self, checked):
        self.pause.setText("继续显示" if checked else "冻结画面")
        self.scene.frozen = checked
        self.shuttle.setEnabled(not checked and not self.replay)
        self.last_state = None

    def control(self):
        if self.scene.state:
            self.dialog = Motion(self)
            self.dialog.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
            self.dialog.open()

    def send(self, cmd):
        if self.rx.send(cmd):
            self.last_command[cmd["name"]] = time.monotonic()

    def loop_motion(self, state, now):
        for obj, (lower, upper) in self.limits.items():
            if obj not in state["objects"] or now - self.last_command.get(obj, -10) < 1.5:
                continue
            v = state["objects"][obj]
            x = v["position"][0]
            vx, vy, vz = v["velocity"]
            if (vx > 0 and x >= upper) or (vx < 0 and x <= lower):
                self.send(dict(name=obj, velocity=[-vx, -vy, -vz]))

    def tick(self):
        now = time.monotonic()
        if self.child is not None and self.child.poll() is not None:
            self.shuttle.setChecked(False)
            self.status_until = float("inf")
            self.notice.setText(
                "回放已结束"
                if self.replay and not self.child.returncode
                else "仿真器已退出，请检查启动日志或加载其他场景"
            )
            self.child = None
        for key, child in list(self.viewers.items()):
            if child.poll() is not None:
                self.viewer_buttons[key].setEnabled(True)
                del self.viewers[key]
                if child.returncode:
                    self.notice.setText("感知窗口已退出，请检查启动日志")
                    self.status_until = now + 5.0
        result = self.rx.poll(now)
        stamp, state = self.rx.truth
        online = now - stamp < 1.5
        paused = self.scene.frozen
        self.edit.setEnabled(bool(state) and online and not self.replay and not paused)
        if online and self.auto_plots:
            self.auto_plots = False
            for key in enabled_viewers(self.profile.bs, self.profile.ue):
                self.start_viewer(key)
        if online:
            self.ratio = self.speed.append(stamp, state["time"])
        if online and self.shuttle.isChecked():
            self.loop_motion(state, now)
        if result is not None:
            if "error" in result:
                self.shuttle.setChecked(False)
            self.notice.setText(
                result.get("error") or f"运动指令已接收   ·   生效样点 {result.get('effective_sample')}"
            )
            self.status_until = now + 2.0
        if not paused:
            if state and self.last_state is not state:
                self.last_state = state
                self.scene.state = state
                if self.rx.geometry is not None and self.scene.geometry is not self.rx.geometry:
                    self.scene.geometry = self.rx.geometry
                    if not self.rx.geometry and state["bounds"]:
                        self.scene_name.setText("包围盒回放")
                self.scene.last_draw = stamp
                self.frames += 1
                self.rcs.setText(bistatic_readout(state))
                self.path_count.setText(f"{len(state['paths'])} 条路径  ·  {len(state['mono'])} RX")
                t = state["time"]
                self.clock.setText(f"{int(t // 3600):02}:{int(t // 60) % 60:02}:{t % 60:04.1f}")
            if online:
                self.scene.update()
        if now - self.stats > 1.0:
            interval = now - self.stats
            self.stats = now
            hz = self.frames / interval
            self.frames = 0
            self.fps = self.scene.frames / interval
            self.scene.frames = 0
            self.perf.setText(
                f"{self.scene.renderer}     ·     {self.fps:.0f} FPS     ·     场景 {hz:.1f} Hz"
            )
            if now > self.status_until:
                model = "均匀平面波简化" if self.profile.rt.get("synthetic_array", True) else "逐阵元追踪"
                self.notice.setText(
                    f"{model}   ·   间距 {self.profile.pitch * 1000:.2f} mm"
                    if online
                    else "等待仿真器发布场景…"
                )
            if now >= self.next_metrics:
                self.next_metrics = now + 5
                print(f"fps={self.fps:.1f} scene_hz={hz:.1f} ratio={self.ratio}", flush=True)
        mode = "等待数据"
        good = online and self.ratio is not None and real_time(self.ratio)
        if online:
            mode = "实时" if good else "低于实时" if self.ratio is not None else "预热"
            if self.replay:
                mode = "回放 · " + mode
        if paused:
            mode = "冻结"
        self.ratio_label.setText(f"{self.ratio:.3f}×" if online and self.ratio is not None else "— ×")
        if self.badge.text() != "●  " + mode:
            self.badge.setText("●  " + mode)
            self.badge.setStyleSheet("color: #50e7bb;" if good and not paused else "color: #ffb258;")

    def closeEvent(self, event):
        self.timer.stop()
        self.rx.close()
        for proc in self.viewers.values():
            close_viewer(proc)
        self.tmp.cleanup()
        super().closeEvent(event)


def configure_display():
    # WSLg may otherwise choose a software EGL device. Explicit overrides remain possible.
    if sys.platform.startswith("linux") and Path("/dev/dxg").exists() and os.getenv("DISPLAY"):
        os.environ.setdefault("QT_QPA_PLATFORM", "xcb")
        if list(Path("/usr/lib").glob("*/dri/d3d12_dri.so")):
            os.environ.setdefault("MESA_LOADER_DRIVER_OVERRIDE", "d3d12")
            os.environ.setdefault("GALLIUM_DRIVER", "d3d12")
    fmt = QSurfaceFormat()
    fmt.setVersion(3, 3)
    fmt.setProfile(QSurfaceFormat.OpenGLContextProfile.CoreProfile)
    fmt.setDepthBufferSize(24)
    fmt.setSamples(2)
    QSurfaceFormat.setDefaultFormat(fmt)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--example", choices=URBAN)
    parser.add_argument("--bs", type=Path, default=ROOT / "config/BS_Sim_RT.yaml")
    parser.add_argument("--ue", type=Path, default=ROOT / "config/UE_Sim_RT.yaml")
    parser.add_argument("--no-plots", action="store_true", help="Start without sensing windows")
    parser.add_argument("--start", action="store_true", help="Start and own a new local simulation")
    parser.add_argument("--rt-python", default=sys.executable, help="Interpreter for the Sionna process")
    parser.add_argument("--build", type=Path, default=ROOT / "build-rt")
    parser.add_argument(
        "--shuttle", action="store_true", help="Reverse motion at the scenario shuttle limits"
    )
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--record", type=Path)
    group.add_argument("--replay", type=Path)
    args = parser.parse_args()
    if args.example and args.replay:
        parser.error("--example selects a live scene and cannot be combined with --replay")
    if not args.start and (args.record or args.replay or args.shuttle):
        parser.error("--record, --replay and --shuttle require --start")
    profile = Profile.load(args.bs, args.ue)
    if args.example:
        select_example(profile.rt, args.example)
        profile.bs["simulation"]["channel_model"] = "sionna_rt"
    configure_display()
    app = QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    app.setFont(font(13))
    app.setStyleSheet(STYLE)
    while profile is not None:
        replay = bool(
            args.replay or (not args.record and profile.bs["simulation"]["channel_model"] == "replay")
        )
        profile.check(geometry=args.start and not replay)
        with tempfile.TemporaryDirectory(prefix="oisac-view-") as tmp:
            widget = Dashboard(profile, args.shuttle, replay, args.start)
            screen = app.primaryScreen().availableGeometry()
            widget.resize(min(1200, screen.width() - 64), min(780, screen.height() - 96))
            widget.move(screen.center() - widget.rect().center())
            child = None
            signal.signal(signal.SIGTERM, lambda *_: QTimer.singleShot(0, app.quit))
            signal.signal(signal.SIGINT, lambda *_: QTimer.singleShot(0, app.quit))
            try:
                if args.start:
                    path = Path(tmp) / "BS.yaml"
                    path.write_text(yaml.safe_dump(profile.bs, sort_keys=False))
                    cmd = [
                        args.rt_python,
                        "-u",
                        str(Path(__file__).with_name("run.py")),
                        "--bs",
                        str(path),
                        "--ue",
                        str(profile.ue_path),
                        "--build",
                        str(args.build),
                        "--no-plots",
                    ]
                    if args.replay:
                        cmd += ["--replay", str(args.replay)]
                    if args.record:
                        cmd += ["--record", str(args.record)]
                    child = subprocess.Popen(cmd, start_new_session=True)
                    widget.child = child
                    widget.auto_plots = not args.no_plots
                widget.show()
                app.exec()
            finally:
                widget.close()
                if child and child.poll() is None:
                    child.terminate()
                    child.wait(timeout=25)
            profile = widget.next_profile
            widget.deleteLater()
            # A new scene always starts live and never overwrites a prior recording.
            args.replay = args.record = None
            args.shuttle = False
    return 0


if __name__ == "__main__":
    sys.exit(main())
