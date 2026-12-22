"""GPU-backed, rotatable physical path viewport. Display coordinates use -Y for depth."""

from __future__ import annotations

import ctypes
import itertools
import math
import time

import numpy as np
from OpenGL import GL as gl
from OpenGL.GL import shaders
from OpenGL.raw.GL.VERSION.GL_2_0 import glVertexAttribPointer
from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QColor, QFont, QMatrix4x4, QPainter, QPen, QVector3D, QVector4D
from PyQt6.QtOpenGLWidgets import QOpenGLWidget


MONO = "#ffb258"
BI = "#53e2ee"
MINT = "#50e7bb"
BLUE = "#6dadff"
LIGHT = "#ebf3ff"
MUTED = "#92a5be"
PANEL = "#101a29"


def font(size, bold=False, numeric=False):
    f = QFont()
    f.setFamilies(["DejaVu Sans Mono" if numeric else "Lato", "Noto Sans CJK SC", "sans-serif"])
    f.setPixelSize(size)
    if bold:
        f.setWeight(QFont.Weight.Bold)
    return f


def label(p, x, y, text, color=LIGHT, size=13, bold=False, numeric=False):
    p.setPen(QColor(color))
    p.setFont(font(size, bold, numeric))
    p.drawText(QPointF(x, y), str(text))


def center(bounds):
    return [(a + b) / 2 for a, b in zip(*bounds)]


def location(state, name):
    if name == "bs":
        return state["bs"]
    if name in state["objects"]:
        return state["objects"][name]["position"]
    return center(state["bounds"][name])


def xyz(q):
    return q[0], -q[1], q[2]


class SceneView(QOpenGLWidget):
    def __init__(self, overhead=False):
        super().__init__()
        self.setMinimumSize(350, 225)
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.reset(overhead)
        self.state = {}
        self.mono = self.bi = self.grid = True
        self.geometry = {}
        self.renderer = ""
        self.frames = 0
        self.focus = None
        self.frozen = False
        self.last_draw = 0.0
        self.last_advance = 0.0
        self.drag = None
        self.vbo = 0

    def reset(self, overhead=False):
        self.pitch = 90 if overhead else 32
        self.azimuth = 0 if overhead else -28
        self.zoom = 1.0
        self.pan = np.zeros(2)
        self.span = 10
        self.update()

    def initializeGL(self):
        self.renderer = gl.glGetString(gl.GL_RENDERER).decode()
        print("OpenGL", self.renderer, flush=True)
        vertex = """#version 330 core
        layout(location=0) in vec3 point;
        uniform mat4 vp;
        uniform vec3 offset;
        uniform float yaw;
        out vec3 world;
        void main(){
            float c=cos(yaw), s=sin(yaw);
            vec2 xy=mat2(c,s,-s,c)*point.xy;
            world=(vec3(xy,point.z)+offset)*vec3(1,-1,1);
            gl_Position=vp*vec4(world,1.);
        }"""
        fragment = """#version 330 core
        in vec3 world;
        uniform vec4 tint;
        out vec4 pixel;
        void main(){
            vec3 normal=normalize(cross(dFdx(world),dFdy(world)));
            float brightness=.54+.46*abs(dot(normal,normalize(vec3(.21,-.56,1.))));
            pixel=vec4(tint.rgb*brightness,tint.a);
        }"""
        self.program = shaders.compileProgram(
            shaders.compileShader(vertex, gl.GL_VERTEX_SHADER),
            shaders.compileShader(fragment, gl.GL_FRAGMENT_SHADER),
        )
        self.uniforms = {k: gl.glGetUniformLocation(self.program, k) for k in ("vp", "offset", "tint", "yaw")}
        self.vao = gl.glGenVertexArrays(1)
        self.vbo = gl.glGenBuffers(1)
        gl.glBindVertexArray(self.vao)
        gl.glBindBuffer(gl.GL_ARRAY_BUFFER, self.vbo)
        gl.glEnableVertexAttribArray(0)
        glVertexAttribPointer(0, 3, gl.GL_FLOAT, False, 12, ctypes.c_void_p(0))
        gl.glBindVertexArray(0)
        self.uploaded = None
        self.context().aboutToBeDestroyed.connect(self.release)

    def upload(self):
        """Static solver meshes are uploaded once. Motion only updates translations."""
        self.meshes = {}
        vertices = []
        count = 0
        for name, bounds in self.state["bounds"].items():
            if name in self.geometry:
                points, faces = self.geometry[name]
                mesh = points[faces.ravel()]
            else:
                # Older recordings saved object bounds only.
                lo, hi = bounds
                points = np.array(list(itertools.product(*zip(lo, hi)))) - center(bounds)
                quads = np.array(
                    [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]]
                )
                mesh = points[quads[:, [0, 1, 2, 0, 2, 3]].ravel()]
            vertices.append(mesh)
            self.meshes[name] = (count, len(mesh))
            count += len(mesh)
        if vertices:
            data = np.ascontiguousarray(np.vstack(vertices), dtype="f")
            gl.glBindBuffer(gl.GL_ARRAY_BUFFER, self.vbo)
            gl.glBufferData(gl.GL_ARRAY_BUFFER, data.nbytes, data, gl.GL_STATIC_DRAW)
        self.uploaded = self.geometry

    def release(self):
        if self.vbo:
            self.makeCurrent()
            gl.glDeleteBuffers(1, [self.vbo])
            gl.glDeleteVertexArrays(1, [self.vao])
            gl.glDeleteProgram(self.program)
            self.vbo = 0
            self.doneCurrent()

    def mousePressEvent(self, event):
        self.drag = event.position()
        self.setCursor(Qt.CursorShape.ClosedHandCursor)

    def mouseReleaseEvent(self, event):
        self.drag = None
        self.setCursor(Qt.CursorShape.OpenHandCursor)

    def mouseMoveEvent(self, event):
        if self.drag is None:
            return
        delta = event.position() - self.drag
        self.drag = event.position()
        if event.buttons() & Qt.MouseButton.RightButton:
            if self.pitch == 90:
                self.pan += np.array([delta.y(), delta.x()]) * 2 * self.span / self.height()
                self.update()
                return
            c, s = math.cos(math.radians(self.azimuth)), math.sin(math.radians(self.azimuth))
            self.pan += (
                np.array([-c * delta.x() - s * delta.y(), -s * delta.x() + c * delta.y()]) * 0.05 * self.zoom
            )
        else:
            self.azimuth -= delta.x() * 0.33
            self.pitch = float(np.clip(self.pitch + delta.y() * 0.25, 9, 89.8))
        self.update()

    def wheelEvent(self, event):
        self.zoom = float(np.clip(self.zoom * math.exp(-event.angleDelta().y() / 950), 0.22, 4))
        self.update()

    def project(self, position):
        v = self.vp * QVector4D(*xyz(position), 1.0)
        if v.w() < 0.15:
            return None
        return QPointF((v.x() / v.w() + 1) * self.width() * 0.5, (1 - v.y() / v.w()) * self.height() * 0.5)

    def camera(self):
        points = np.array(
            [
                xyz(self.state["bs"]),
                *[
                    xyz(v["position"])
                    for n, v in self.state["objects"].items()
                    if n not in self.state["bounds"] or self.compact(n)
                ],
            ]
        )
        aim = (points.min(axis=0) + points.max(axis=0)) / 2
        aim[:2] += self.pan
        aim[2] += 0.5
        a, e = math.radians(self.azimuth), math.radians(self.pitch)
        aspect = self.width() / max(1, self.height())
        dist = (
            max(31.0, (np.linalg.norm(np.ptp(points, axis=0)) + 14.0) * 1.55 / min(aspect, 2.3)) * self.zoom
        )
        if self.state.get("scattering") and self.pitch != 90:
            dist *= 1.6
        eye = aim + dist * np.array([math.sin(a) * math.cos(e), -math.cos(a) * math.cos(e), math.sin(e)])
        self.vp = QMatrix4x4()
        if self.pitch == 90:
            # Plan view shares the scope convention: +X forward, +Y to the right.
            span = (
                max(10, np.ptp(points[:, 0]) * 0.66 + 4, (np.ptp(points[:, 1]) * 0.66 + 4) / aspect)
                * self.zoom
            )
            self.span = span
            self.vp.ortho(-span * aspect, span * aspect, -span, span, -dist * 4, dist * 4)
            self.vp.lookAt(QVector3D(*eye), QVector3D(*aim), QVector3D(1, 0, 0))
        else:
            self.vp.perspective(39, aspect, 0.15, max(450, dist * 4))
            self.vp.lookAt(QVector3D(*eye), QVector3D(*aim), QVector3D(0, 0, 1))
        self.aim, self.distance = aim, dist

    def compact(self, name):
        lo, hi = self.state["bounds"][name]
        return np.linalg.norm(np.subtract(hi, lo)) < 50

    def paintGL(self):
        gl.glClearColor(0.047, 0.089, 0.15, 1)
        gl.glDepthMask(True)
        gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
        if not self.state:
            p = QPainter(self)
            label(p, 30, 55, "等待 Sionna RT 场景…", MUTED, 16)
            p.end()
            return
        self.camera()
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        if self.grid:
            self.draw_grid(p)
        p.beginNativePainting()
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glDisable(gl.GL_CULL_FACE)
        gl.glEnable(gl.GL_BLEND)
        gl.glBlendFuncSeparate(
            gl.GL_SRC_ALPHA, gl.GL_ONE_MINUS_SRC_ALPHA, gl.GL_ONE, gl.GL_ONE_MINUS_SRC_ALPHA
        )
        gl.glUseProgram(self.program)
        gl.glBindVertexArray(self.vao)
        if self.uploaded is not self.geometry:
            self.upload()
        gl.glUniformMatrix4fv(self.uniforms["vp"], 1, False, np.asarray(self.vp.data(), np.float32))
        for name, (start, count) in self.meshes.items():
            gl.glUniform3f(self.uniforms["offset"], *location(self.state, name))
            gl.glUniform1f(self.uniforms["yaw"], self.state["objects"].get(name, {}).get("yaw", 0.0))
            if name in self.state["objects"]:
                tint = (1.0, 0.62, 0.17, 1.0)
            elif name == "ground":
                tint = (0.11, 0.16, 0.22, 0.35)
            elif name.startswith(("pavement", "HVAC")):
                tint = (0.49, 0.62, 0.7, 0.48)
            elif name.startswith(("lamp", "signal", "shelter")):
                tint = (0.56, 0.78, 0.88, 0.95)
            elif name.startswith(("north", "south", "tower")):
                tint = (0.32, 0.52, 0.73, 0.38)
            else:
                tint = (0.39, 0.59, 0.8, 0.52)
            gl.glUniform4f(self.uniforms["tint"], *tint)
            gl.glDrawArrays(gl.GL_TRIANGLES, start, count)
        gl.glBindVertexArray(0)
        gl.glUseProgram(0)
        gl.glDisable(gl.GL_DEPTH_TEST)
        p.endNativePainting()
        if not self.frozen:
            self.last_advance = self.state["time"] + min(0.055, max(0.0, time.monotonic() - self.last_draw))
        self.paths(p)
        self.tags(p)
        self.array_inset(p)
        p.end()
        self.frames += 1

    def draw_grid(self, p):
        step = 10 ** math.floor(math.log10(self.distance / 15))
        if self.distance / step > 45:
            step *= 5
        x, y = self.aim[0], -self.aim[1]
        n = math.ceil(self.distance * 2 / step)
        for axis, base in enumerate((x, y)):
            for i in range(-n, n + 1):
                coord = (round(base / step) + i) * step
                points = []
                for sign in (-1, 1):
                    pt = [x + sign * n * step, y + sign * n * step, 0.0]
                    pt[axis] = coord
                    points.append(self.vp * QVector4D(*xyz(pt), 1.0))
                # Clip the segment to the near plane before the perspective divide.
                a, b = sorted(points, key=lambda v: v.w())
                if b.w() > 0.5:
                    if a.w() < 0.5:
                        a = a + (b - a) * ((0.5 - a.w()) / (b.w() - a.w()))
                    points = [
                        QPointF(
                            (v.x() / v.w() + 1) * self.width() / 2, (1 - v.y() / v.w()) * self.height() / 2
                        )
                        for v in (a, b)
                    ]
                    p.setPen(
                        QPen(
                            QColor(
                                "#427087"
                                if coord == 0
                                else "#253e55"
                                if round(coord / step) % 5 == 0
                                else "#192f45"
                            ),
                            1,
                        )
                    )
                    p.drawLine(*points)
        label(p, 16, self.height() - 14, f"网格  {step:g} m", MUTED, 12)

    def array_inset(self, p):
        elements = self.state["mono"]
        if not elements:
            return
        n = len(elements)
        pitch = np.linalg.norm(np.subtract(elements[1], elements[0])) if n > 1 else 0.0
        x, y = self.width() - 206, self.height() - 74
        p.setBrush(QColor("#df0a1321"))
        p.setPen(QPen(QColor("#355070"), 1))
        p.drawRoundedRect(QRectF(x, y, 194, 62), 7, 7)
        label(p, x + 12, y + 21, f"RX × {n}", MINT, 13, True)
        if pitch:
            label(p, x + 88, y + 21, f"d = {pitch * 1000:.2f} mm", MUTED, 12)
        p.drawLine(QPointF(x + 20, y + 42), QPointF(x + 174, y + 42))
        p.setBrush(QColor(MINT))
        radius = min(5, 57 / n)
        for i in range(n):
            cx = x + 20 + (154 * i / (n - 1) if n > 1 else 77)
            p.drawEllipse(QPointF(cx, y + 42), radius, radius)
        for element in elements:
            pt = self.project(element)
            if pt is not None:
                p.drawEllipse(pt, 2.2, 2.2)

    def paths(self, p):
        state = self.state
        paths = []
        centres = set()
        for path in sorted(state["paths"], key=lambda path: -path["gain_db"]):
            if not (self.mono if path["rx"] else self.bi):
                continue
            # Rotational sidebands share a geometric ray. Plot it once.
            if "centre" in path:
                key = (path["rx"], path["objects"][0], path["centre"])
                if key in centres:
                    continue
                centres.add(key)
            paths.append(path)
            if len(paths) == 32:
                break
        for index, path in reversed(list(enumerate(paths))):
            rx = path["rx"]
            dst = state["mono"][rx - 1] if rx else location(state, "ue")
            points = [self.project(v) for v in (state["bs"], *path["vertices"], dst)]
            if None in points:
                continue
            color = QColor(MONO if rx else BI)
            highlight = index == self.focus
            p.setOpacity(1.0 if self.focus is None or highlight else 0.16)
            for depth, (a, b) in enumerate(zip(points, points[1:])):
                glow = QColor(color)
                glow.setAlpha(55 if highlight else 33)
                p.setPen(QPen(glow, 11 if highlight else 7))
                p.drawLine(a, b)
                pen = QPen(color, 3.0 if highlight else 1.85)
                if rx:
                    pen.setDashPattern([5.0, 3.0])
                    pen.setDashOffset(-self.last_advance * 12.0)
                p.setPen(pen)
                p.drawLine(a, b)
                if depth:
                    p.setPen(QPen(color, 1.3))
                    p.setBrush(QColor(PANEL))
                    p.drawEllipse(a, 3.3, 3.3)
                t = (self.last_advance * 0.55 + index * 0.12 + depth * 0.32) % 1
                pt = a + (b - a) * t
                p.setPen(Qt.PenStyle.NoPen)
                p.setBrush(glow)
                p.drawEllipse(pt, 6.0, 6.0)
                p.setBrush(QColor("#ffffff"))
                p.drawEllipse(pt, 2.15, 2.15)
        p.setOpacity(1.0)

    def tags(self, p):
        drawn = []
        labels = [("bs", "BS · 基站", MINT, 72), ("ue", "UE · 终端", BLUE, 58)]
        labels.extend(
            (n, "无人机" if n == "drone" else n, MONO, 66) for n in self.state["objects"] if n != "ue"
        )
        for name, title, color, height in labels:
            point = self.project(location(self.state, name))
            if point is None or not self.rect().contains(point.toPoint()):
                continue
            x, y = point.x(), point.y()
            suffix = ""
            if name in self.state["objects"]:
                speed = np.linalg.norm(self.state["objects"][name]["velocity"])
                suffix = f"   {speed:.2f} m/s"
            text = title + suffix
            p.setFont(font(13, True))
            width = p.fontMetrics().horizontalAdvance(text) + 28
            box = QRectF(
                max(5, min(self.width() - width - 5, x - width / 2)), max(10, y - height - 27), width, 29
            )
            for other in drawn:
                if other.intersects(box):
                    box.moveTop(other.top() - 34 if other.top() > 45 else y + 25)
            drawn.append(box)
            p.setPen(QPen(QColor(color), 1.25))
            p.drawLine(point, QPointF(box.center().x(), box.bottom() if box.top() < y else box.top()))
            p.setBrush(QColor("#e30a1321"))
            p.drawRoundedRect(box, 6, 6)
            if name not in self.geometry:
                p.setBrush(QColor("#142632"))
                p.drawEllipse(point, 7, 7)
                p.setBrush(QColor(color))
                p.drawEllipse(point, 3, 3)
            p.setBrush(QColor(color))
            p.drawEllipse(QPointF(box.left() + 11, box.center().y()), 2.6, 2.6)
            label(p, box.left() + 19, box.top() + 19, text, color, 13, True)
