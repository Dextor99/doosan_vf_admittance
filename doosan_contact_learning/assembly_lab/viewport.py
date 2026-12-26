"""MuJoCo viewport with world-space manipulation and projected contact vectors."""
from math import exp, log10, floor
from itertools import product

import mujoco as mj
import numpy as np
from PyQt5.QtCore import Qt, QPointF, QRectF, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget

from .manipulation import PoseDrag

AXES = ("#ff817a", "#70dfb7", "#72b6ff")
WHITE = "#eff6ff"


def arrow(p, a, b, color, w=2):
    v = b-a
    n = np.hypot(v.x(), v.y())
    if n < 4:
        return
    v /= n
    ortho = QPointF(-v.y(), v.x())
    p.setPen(QPen(QColor(color), w))
    p.drawLine(a, b-6*v)
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(color))
    p.drawPolygon(QPolygonF([b, b-11*v-4.5*ortho, b-11*v+4.5*ortho]))
    p.setBrush(Qt.NoBrush)


def tag(p, center, text, color=WHITE, bg="#d5112236"):
    width = p.fontMetrics().horizontalAdvance(text)+18
    rect = QRectF(center.x()-width/2, center.y()-12, width, 24)
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(bg))
    p.drawRoundedRect(rect, 5, 5)
    p.setPen(QColor(color))
    p.drawText(rect, Qt.AlignCenter, text)
    p.setBrush(Qt.NoBrush)


def pairs(s):
    """Resultant force and force-weighted marker location for each other part."""
    for index in sorted({q.other for q in s.points}):
        pts = [q for q in s.points if q.other == index]
        f = np.array([q.load.force for q in pts])
        weights = np.linalg.norm(f, axis=1)
        if weights.sum() > 1e-9:
            yield index, np.average([q.pos for q in pts], axis=0, weights=weights), f.sum(0), sum(q.normal for q in pts)


class Viewport(QWidget):
    picked = pyqtSignal(int)
    transformed = pyqtSignal(object, object)
    preview_changed = pyqtSignal(object)

    def __init__(self, prepare_edit=None):
        super().__init__()
        self.setMinimumSize(350, 280)
        self.renderer = self.sim = self.drag = None
        self.prepare_edit = prepare_edit
        self.mode = "free"
        self.running = False
        self.contact_count = 0
        self.handles = []
        self.segments = []
        self.down = None
        self.setFocusPolicy(Qt.ClickFocus)
        self.options = mj.MjvOption()
        self.cam = mj.MjvCamera()
        self.show_grid = self.vectors = self.path = True
        self.ghost = self.colliders = False
        self.resize_timer = QTimer(self, interval=100, singleShot=True)
        self.resize_timer.timeout.connect(self.update)
        self.setCursor(Qt.OpenHandCursor)

    def bind(self, sim, fit):
        self.release()
        self.drag = self.down = None
        self.handles.clear()
        self.segments.clear()
        self.sim = sim
        m, d = sim.model, sim.data
        self.grid_z = 0.
        for i in range(m.ngeom):
            aabb = m.geom_aabb[i]
            zrow = d.geom_xmat[i].reshape(3, 3)[2]
            self.grid_z = min(self.grid_z, d.geom_xpos[i, 2] + zrow@aabb[:3] - np.abs(zrow)@aabb[3:])
        if fit:
            self.fit()
        self.update()

    def release(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def fit(self, key="iso"):
        self.cancel_drag()
        m = self.sim.model
        self.cam.azimuth, self.cam.elevation = {
            "iso": (120, -24), "top": (90, -89.99), "front": (90, 0), "side": (180, 0)
        }[key]
        d = self.sim.data
        corners = []
        for i in range(m.ngeom):
            aabb = m.geom_aabb[i]
            center = d.geom_xpos[i] + d.geom_xmat[i].reshape(3, 3) @ aabb[:3]
            half = np.abs(d.geom_xmat[i].reshape(3, 3)) @ aabb[3:]
            corners.extend([center-half, center+half])
            drive = self.sim.drives.get(self.sim.index[m.geom_bodyid[i]])
            if drive is not None:
                for delta in drive.offsets[1:]:
                    goal = drive.start + delta + center-d.xpos[m.geom_bodyid[i]]
                    corners.extend([goal-half, goal+half])
        if corners:
            lo, hi = np.min(corners, axis=0), np.max(corners, axis=0)
            self.cam.lookat[:] = (lo+hi)/2
            self.cam.distance = max(.005, np.linalg.norm(hi-lo)*1.24)
            if key == "iso":
                self.cam.lookat[2] -= .052*self.cam.distance
        else:
            self.cam.lookat[:] = 0
            self.cam.distance = .3
        self.update()

    def project(self, xyz):
        v = np.asarray(xyz)-self.eye
        z = self.forward @ v
        if z <= 1e-6:
            return None
        return QPointF(self.width()/2 + self.scale*(self.right@v)/z,
                       self.height()/2 - self.scale*(self.up@v)/z)

    def pick(self, point):
        aim = self.forward + (self.right*(point.x()-self.width()/2)
                              - self.up*(point.y()-self.height()/2))/self.scale
        gid = np.array([-1], np.int32)
        m = self.sim.model
        dist = mj.mj_ray(m, self.sim.data, self.eye.astype(float), aim.astype(float),
                         self.options.geomgroup, 1, -1, gid)
        if gid[0] < 0:
            return -1, 0.
        return self.sim.index[m.geom_bodyid[gid[0]]], dist

    def handle_at(self, point):
        for tip, axis, direction, factor in self.handles:
            if (tip-point).manhattanLength() < 19:
                return axis, direction, factor
        nearest, handle = 8., None
        for a, b, axis, units in self.segments:
            delta = b-a
            length = np.hypot(delta.x(), delta.y())
            if length < 1:
                continue
            tangent = delta/length
            along = np.clip(QPointF.dotProduct(point-a, tangent), 0, length)
            gap = point-(a+tangent*along)
            distance = np.hypot(gap.x(), gap.y())
            if distance < nearest:
                nearest, handle = distance, (axis, tangent, units/length)
        return handle

    def mousePressEvent(self, e):
        if not self.renderer or self.drag is not None:
            return
        self.last = self.down = e.pos()
        self.setCursor(Qt.ClosedHandCursor)
        if (self.mode == "camera" or self.running or self.sim.data.time != 0
                or e.button() not in (Qt.LeftButton, Qt.RightButton)):
            return
        shift = bool(e.modifiers() & Qt.ShiftModifier)
        handle = None
        if self.mode in ("move", "rotate") and e.button() == Qt.LeftButton:
            handle = self.handle_at(QPointF(e.pos()))
        if handle:
            index = self.sim.selected
            depth = (self.sim.origin-self.eye) @ self.forward
            operation = self.mode
        else:
            index, depth = self.pick(e.pos())
            if index < 0:
                return
            if self.mode == "rotate" or e.button() == Qt.RightButton:
                operation = "roll" if shift else "rotate"
            elif e.modifiers() & Qt.ControlModifier:
                operation = "horizontal"
            else:
                operation = "lift" if shift else "move"
        if self.prepare_edit and not self.prepare_edit():
            self.down = None
            self.setCursor(Qt.OpenHandCursor)
            return
        self.picked.emit(index)
        if self.sim.selected == index:
            # Applying any pending inspector edits can rebind the scene on press.
            self.last = self.down = e.pos()
            basis = (self.right.astype(float), self.up.astype(float), self.forward.astype(float), self.scale)
            self.drag = PoseDrag(self.sim, operation, depth, basis, handle)

    def drag_to(self, point):
        delta = point-self.down
        if not self.drag.moved and delta.manhattanLength() < 3:
            return
        self.drag.update(delta.x(), delta.y())
        self.preview_changed.emit(self.drag if self.drag.moved else None)
        self.update()

    def cancel_drag(self):
        if self.drag is None:
            return False
        self.drag = self.down = None
        self.setCursor(Qt.OpenHandCursor)
        self.preview_changed.emit(None)
        self.update()
        return True

    def mouseMoveEvent(self, e):
        if self.down is None or not e.buttons():
            return
        v = e.pos()-self.last
        self.last = e.pos()
        if self.drag is not None:
            self.drag_to(self.last)
        elif e.buttons() & Qt.LeftButton:
            self.cam.azimuth -= v.x()*.45
            self.cam.elevation = np.clip(self.cam.elevation-v.y()*.45, -89.99, 89.99)
        elif self.renderer and e.buttons() & (Qt.RightButton | Qt.MiddleButton):
            mj.mjv_moveCamera(self.sim.model, mj.mjtMouse.mjMOUSE_MOVE_V, v.x()/self.height(),
                              v.y()/self.height(), self.renderer.scene, self.cam)
        self.update()

    def mouseReleaseEvent(self, e):
        self.setCursor(Qt.OpenHandCursor)
        if self.down is None:
            return
        if self.drag is not None:
            self.drag_to(e.pos())
            gesture = self.drag
            self.drag = None
            self.preview_changed.emit(None)
            if gesture.moved:
                self.transformed.emit(gesture.pos, gesture.angles)
        elif self.renderer and e.button() == Qt.LeftButton and (e.pos()-self.down).manhattanLength() < 4:
            index, _ = self.pick(e.pos())
            if index >= 0:
                self.picked.emit(index)
        self.down = None
        self.update()

    def wheelEvent(self, e):
        if self.drag is None:
            self.cam.distance = np.clip(self.cam.distance * exp(-e.angleDelta().y()/1000), .001, 200.)
            self.update()

    @property
    def drawing(self):
        return self.drag.data if self.drag is not None and self.drag.moved else self.sim.data

    def lines(self):
        scene = self.renderer.scene
        def line(a, b, rgb):
            if scene.ngeom >= scene.maxgeom:
                return
            g = scene.geoms[scene.ngeom]
            kind = mj.mjtGeom.mjGEOM_LINE
            mj.mjv_initGeom(g, kind, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                            np.array([*rgb, 1], np.float32))
            mj.mjv_connector(g, kind, 1, np.asarray(a), np.asarray(b))
            scene.ngeom += 1

        if self.show_grid:
            pitch = 10**floor(log10(self.cam.distance/12))
            if self.cam.distance/pitch > 60:
                pitch *= 5
            self.pitch = pitch
            for i in range(-40, 41):
                rgb = [.19, .27, .35] if i % 5 == 0 else [.115, .18, .24]
                for a, b in [((i, -40, 0), (i, 40, 0)), ((-40, i, 0), (40, i, 0))]:
                    line(np.array(a)*pitch+[0, 0, self.grid_z], np.array(b)*pitch+[0, 0, self.grid_z], rgb)
        # Fine edges give box assemblies a visual outline at grazing angles.
        m, d = self.sim.model, self.drawing
        for i in np.flatnonzero(m.geom_type == mj.mjtGeom.mjGEOM_BOX):
            corners = np.array(list(product((-1, 1), repeat=3))) * m.geom_size[i]
            v = corners @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i]
            selected = not self.running and d.time == 0 and self.sim.index[m.geom_bodyid[i]] == self.sim.selected
            for j in range(8):
                for mask in (1, 2, 4):
                    if not j & mask:
                        line(v[j], v[j+mask], [1., .89, .63] if selected else [.28, .38, .45])

    def handles_at(self, p, origin, base):
        rotate = self.mode == "rotate"
        for i, axis in enumerate(np.eye(3)):
            color = AXES[i]
            if rotate:
                basis = np.eye(3)[[(i+1)%3, (i+2)%3]]
                t = np.linspace(0, np.pi*2, 80)
                ring = [self.project(origin + .22*self.cam.distance*(np.array([np.cos(a), np.sin(a)])@basis))
                        for a in t]
                if None in ring:
                    continue
                p.setPen(QPen(QColor(color), 1.7))
                p.drawPolyline(QPolygonF(ring))
                self.segments.extend((a, b, axis, 360./79) for a, b in zip(ring, ring[1:]))
                idx = 10
                tip = ring[idx]
                direction = ring[idx+1] - ring[idx-1]
                mag = np.hypot(direction.x(), direction.y())
                if mag < .5:
                    continue
                factor = 720./79/mag
            else:
                tip = self.project(origin+.225*self.cam.distance*axis)
                if tip is None:
                    continue
                direction = tip-base
                mag = np.hypot(direction.x(), direction.y())
                if mag < 25:
                    continue
                factor = 225*self.cam.distance/mag
                arrow(p, base, tip, color, 3)
                self.segments.append((base, tip, axis, 225*self.cam.distance))
            self.handles.append((tip, axis, direction/mag, factor))
            p.setBrush(QColor(color))
            p.setPen(Qt.NoPen)
            p.drawEllipse(tip, 11, 11)
            p.setPen(QColor("#0d2232"))
            p.drawText(QRectF(tip.x()-10, tip.y()-10, 20, 20), Qt.AlignCenter, "XYZ"[i])
            p.setBrush(Qt.NoBrush)

    def overlay(self, p):
        s = self.sim
        self.handles.clear()
        self.segments.clear()
        p.setFont(QFont("Noto Sans CJK SC", 10, QFont.DemiBold))
        anchor = QPointF(63, self.height()-58)
        for i, col in enumerate(AXES):
            u = QPointF(self.right[i], -self.up[i])
            arrow(p, anchor, anchor+33*u, col)
            p.setPen(QColor(col))
            p.drawText(anchor+45*u+QPointF(-4, 5), "XYZ"[i])
        if self.show_grid:
            p.setPen(QColor("#a4bdd4"))
            p.drawText(QRectF(0, self.height()-39, self.width()-18, 24), Qt.AlignRight, f"网格  {self.pitch*1000:g} mm")
        if s.selected < 0:
            tag(p, QPointF(self.width()/2, self.height()/2), "从左上角添加零件或导入模型")
            return
        preview = self.drag if self.drag is not None and self.drag.moved else None
        origin = preview.pos*.001 if preview else s.origin
        if self.path:
            for i, drive in s.drives.items():
                start = origin if preview and i == s.selected else drive.start
                pts = [self.project(start+delta) for delta in drive.offsets]
                if None not in pts:
                    p.setPen(QPen(QColor("#bcf9ea"), 1.6, Qt.DashLine))
                    p.drawPolyline(QPolygonF(pts))
                    p.drawEllipse(pts[-1], 3, 3)
        base = self.project(origin)
        editing = not self.running and s.data.time == 0
        if editing and self.mode in ("move", "rotate") and base is not None:
            self.handles_at(p, origin, base)
        if self.vectors and not preview:
            for q in s.points:
                u = self.project(q.pos)
                if u is not None:
                    p.setPen(QPen(QColor("#fff6cc"), 1))
                    p.setBrush(QColor("#f86446"))
                    p.drawEllipse(u, 3.5, 3.5)
                    p.setBrush(Qt.NoBrush)
            for _, position, force, _ in pairs(s):
                norm = np.linalg.norm(force)
                if norm < 1e-7:
                    continue
                start = self.project(position)
                end = self.project(position + force/norm*self.cam.distance*.083)
                if start is not None and end is not None:
                    arrow(p, start, end, "#77491d", 6)
                    arrow(p, start, end, "#fffc9e", 3.5)
                    tag(p, start+QPointF(-45 if start.x() < self.width()/2 else 45, -28),
                        f"{norm:.2f} N", "#ffed94")
        if editing and base is not None:
            p.setPen(QPen(QColor("#fff4d2"), 1.5))
            p.drawEllipse(base, 5, 5)
        phase = "摆放中" if preview else "初始姿态" if editing else "仿真中" if self.running else "已暂停"
        if s.selected in s.released:
            phase += " · 已释放"
        title = phase+"   /   "+s.design.parts[s.selected].name[:14]
        tag(p, QPointF(24+p.fontMetrics().horizontalAdvance(title)/2, 28), title, "#b0f2eb", "#dd264055")
        if preview:
            tag(p, self.last+QPointF(0, -28), preview.caption)
            hint = "松开确认    ·    Esc 取消"
        else:
            if not s.model.nv:
                info, color, bg = "全部固定    请在「运动」中设置动件", "#fff1ae", "#67481c"
            elif s.points:
                info = f"接触 {len(s.points)} 点    {s.norm:.3f} N"
                color, bg = "#fff1ae", "#ee67481c"
                depth = max(q.depth for q in s.points)
                if editing and depth > .01:
                    info = f"初始压入 {depth:.3f} mm    {s.norm:.3f} N"
                    color, bg = "#ffefda", "#90392b"
            elif self.contact_count:
                info, color, bg = f"本件无接触    全场 {self.contact_count} 点", "#c3d7e7", "#dd264055"
            else:
                info, color, bg = "无接触", "#c3d7e7", "#dd264055"
            tag(p, QPointF(self.width()-24-p.fontMetrics().horizontalAdvance(info)/2, 28), info, color, bg)
            hint = {"free": "左拖移动    右拖旋转    Ctrl + 左拖水平    Shift + 左拖升降",
                    "move": "拖动工件或彩色轴平移",
                    "rotate": "拖动工件或彩色圆环旋转"}.get(self.mode, "") if editing else ""
        if hint:
            tag(p, QPointF(self.width()/2, self.height()-29), hint, "#d6ecf5")

    def resizeEvent(self, e):
        self.resize_timer.start()
        super().resizeEvent(e)

    def paintEvent(self, e):
        if self.sim is None:
            return
        s = self.sim
        w, h = self.width(), self.height()
        factor = min(1.2, 1600/w, 1200/h)
        size = round(w*factor), round(h*factor)
        if self.renderer is None or (size != self.size_gl and not self.resize_timer.isActive()):
            self.release()
            self.renderer = mj.Renderer(s.model, height=size[1], width=size[0], max_geom=max(1000, s.model.ngeom*15+200))
            self.size_gl = size
        self.options.geomgroup[1] = not self.colliders
        self.options.geomgroup[3] = self.colliders
        self.renderer.update_scene(self.drawing, camera=self.cam, scene_option=self.options)
        scene = self.renderer.scene
        if self.ghost:
            for g in scene.geoms[:scene.ngeom]:
                if g.objid >= 0 and s.model.geom_bodyid[g.objid] != s.ids[s.selected]:
                    g.rgba[3] = .32
        self.lines()
        cam = scene.camera[0]
        self.eye = cam.pos.copy()
        self.forward, self.up = cam.forward.copy(), cam.up.copy()
        self.right = np.cross(self.forward, self.up)
        self.scale = h*cam.frustum_near / (cam.frustum_top-cam.frustum_bottom)
        rgb = self.renderer.render()
        w, h = self.size_gl
        image = QImage(rgb.data, w, h, rgb.strides[0], QImage.Format_RGB888)
        painter = QPainter(self)
        painter.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
        painter.drawImage(self.rect(), image)
        self.overlay(painter)
        painter.end()
