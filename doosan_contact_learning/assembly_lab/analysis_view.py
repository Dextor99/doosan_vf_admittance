"""Time-aligned study plots. Geometry is reconstructed, loads are always recorded values."""
from types import SimpleNamespace
import mujoco as mj
import numpy as np
from PyQt5.QtCore import Qt, QPointF, QRectF, pyqtSignal
from PyQt5.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget
from .design import Design
from .geometry import compile_design
from .sweep import variant
from .viewport import Viewport, arrow, tag

TEAL, AMBER, BLUE, INK = "#058579", "#d27814", "#546bd1", "#17334d"


def model_for(path, spec, model):
    if model["kind"] == "sixd":
        return compile_design(Design.load(path/"scene.json"))
    if model["kind"] == "scene":
        design = Design.load(path/"scene.json")
        d = variant(design, spec["varied"], spec["params"]["variable"], model["value"])
        return compile_design(d)
    v2 = model["kind"] == "v2"
    if v2:
        from contact_sim.v70_fixture import build
        m = build()
    else:
        from contact_sim.paired_v54 import build
        m = build(model["spec"], model["case"], .001)[0]
    m.vis.global_.offwidth, m.vis.global_.offheight, m.vis.global_.ipd = 1600, 1200, 0
    m.vis.map.znear = .002
    m.geom_rgba[:] = [.36, .54, .69, 1.]
    if v2:
        moving = m.geom_bodyid == m.body("part").id
        m.geom_rgba[moving] = [.98, .64, .19, 1.]
        m.geom_rgba[0] = [.42, .82, .78, 1.]
        # Exclude the redundant solid outer collision proxy from the display.
        m.geom_group[moving & (m.geom_contype == 1)] = 3
    else:
        m.geom_rgba[m.geom("tool").id] = [.98, .64, .19, 1.]
    m.vis.headlight.ambient[:] = .52
    return m


class Replay(Viewport):
    def __init__(self):
        super().__init__()
        self.mode, self.running = "camera", True
        self.setMinimumSize(260, 190)

    def load(self, model, trace):
        self.trace = trace
        data = mj.MjData(model)
        if trace["qpos"].shape != (len(trace["time_s"]), model.nq):
            raise ValueError("模型与轨迹自由度不匹配")
        data.qpos[:] = trace["qpos"][0]
        mj.mj_forward(model, data)
        self.bind(SimpleNamespace(model=model, data=data, index=list(range(model.nbody)),
                                  selected=-1, drives={}), True)
        self.seek(0)

    def seek(self, k):
        s = self.sim
        s.data.time = self.trace["time_s"][k]
        s.data.qpos[:] = self.trace["qpos"][k]
        mj.mj_fwdPosition(s.model, s.data)
        self.point = np.array([self.trace[x+"_mm"][k] for x in "xyz"])*.001
        self.force = np.array([self.trace["F"+x+"_N"][k] for x in "xyz"])
        self.update()

    def overlay(self, p):
        a = self.project(self.point)
        f = np.linalg.norm(self.force)
        tag(p, QPointF(76, 23), f"合力   {f:.3f} N", "#8aebdc")
        if a is not None:
            if f > 1e-6:
                b = self.project(self.point+self.force/f*self.cam.distance*.18)
                if b is not None:
                    arrow(p, a, b, "#ffcf63", 3)
            p.setPen(QPen(QColor("#ffe097"), 1.5))
            p.drawEllipse(a, 4, 4)
        p.setPen(QColor("#acd1eb"))
        p.drawText(14, self.height()-13, "世界轴    ·    箭头仅示方向    ·    拖动旋转视角")


class Chart(QWidget):
    picked = pyqtSignal(float)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(270, 155)
        self.series, self.t, self.markers = [], 0., []
        self.setCursor(Qt.CrossCursor)
        self.end = 1.
        self.zoom = 1.
        self.setToolTip("点击或拖动定位，滚轮放大局部时间，双击显示全程")

    def set_series(self, series, markers):
        self.series, self.markers = series, markers
        self.end = max(1e-8, max(x[-1] for x, y, name, col in series))
        self.update()

    def interval(self):
        span = self.end/self.zoom
        lo = np.clip(self.t-span/2, 0., self.end-span)
        return lo, span

    def mousePressEvent(self, event):
        self.drag_window = self.interval()
        self.mouseMoveEvent(event)

    def mouseMoveEvent(self, event):
        start, span = self.drag_window
        self.picked.emit(start+span*np.clip((event.x()-62)/(self.width()-86), 0., 1.))

    def wheelEvent(self, event):
        if self.series:
            if self.zoom == 1. and event.angleDelta().y() > 0:
                self.mousePressEvent(event)
            maximum = max(1, min(1000, len(self.series[0][0])/12))
            self.zoom = np.clip(self.zoom*2**(event.angleDelta().y()/120), 1., maximum)
            self.update()

    def mouseDoubleClickEvent(self, event):
        self.zoom = 1.
        self.update()

    def paintEvent(self, event):
        if not self.series:
            return
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        rect = QRectF(62, 32, self.width()-86, self.height()-57)
        start, span = self.interval()
        series = []
        for t, y, name, color in self.series:
            a, b = t.searchsorted(start), t.searchsorted(start+span, side="right")
            series.append((t[a:b], y[a:b], name, color))
        low, high = 0., 0.
        for _, y, _, _ in series:
            valid = y[np.isfinite(y)]
            if len(valid):
                low, high = min(low, min(valid)), max(high, max(valid))
        if high-low < 1e-10:
            high = low+1
        p.fillRect(rect, QColor("#f5f9fc"))
        for j in range(5):
            x, y = rect.left()+rect.width()*j/4, rect.bottom()-rect.height()*j/4
            p.setPen(QPen(QColor("#dbe7ef")))
            p.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))
            p.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))
            p.setPen(QColor("#526d85"))
            p.drawText(QRectF(0, y-10, 55, 20), Qt.AlignRight | Qt.AlignVCenter, f"{low+(high-low)*j/4:.3g}")
            p.drawText(QRectF(x-28, rect.bottom()+2, 56, 20), Qt.AlignCenter, f"{start+span*j/4:.4g} s")
        for t in self.markers:
            if not start <= t <= start+span:
                continue
            x = rect.left()+rect.width()*(t-start)/span
            p.setPen(QPen(QColor("#c6a578"), 1, Qt.DashLine))
            p.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))
        pos = 60
        for t, y, name, color in series:
            xp = rect.left()+rect.width()*(t-start)/span
            yp = rect.bottom()-rect.height()*(y-low)/(high-low)
            # Retain min and max per time bin so narrow impacts remain visible.
            ids = np.arange(len(t))
            if len(ids) > 4*self.width():
                count = int(np.ceil(len(t)/self.width()))
                bins = np.minimum(np.arange(0, len(t), count)[:, None]+np.arange(count), len(t)-1)
                ys = np.nan_to_num(yp[bins], nan=np.inf)
                ids = np.unique(np.concatenate((bins[:, 0], bins.min(axis=1)+ys.argmin(axis=1),
                                                bins.min(axis=1)+ys.argmax(axis=1), [len(t)-1])))
                ids = ids[ids < len(t)]
            line, previous = QPainterPath(), False
            for i in ids:
                if np.isfinite(yp[i]):
                    (line.lineTo if previous else line.moveTo)(xp[i], yp[i])
                previous = np.isfinite(yp[i])
            p.setPen(QPen(QColor(color), 1.65))
            p.drawPath(line)
            j = t.searchsorted(self.t, side="right")-1
            value = f"{y[j]:.5g}" if 0 <= j and self.t <= t[-1] and np.isfinite(y[j]) else "—"
            legend = f"{name}   {value}"
            p.drawText(pos, 19, legend)
            pos += p.fontMetrics().horizontalAdvance(legend)+22
        x = rect.left()+rect.width()*(self.t-start)/span
        p.setPen(QPen(QColor(INK), 1.5))
        p.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))
        p.end()


class Section(QWidget):
    """Exact half-plane offset slot, original profile and a tight uncertainty witness."""
    def __init__(self):
        super().__init__()
        self.setMinimumSize(280, 220)
        self.shapes = []

    def load(self, extra, i):
        p = np.array(extra["points"])
        row = extra["angles"][i]
        active = row["active"][0]
        dx, dy, _ = extra["states"][active["state"]]
        theta = np.radians(active["yaw_deg"]+row["angle_deg"])
        rot = np.array([[np.cos(theta), np.sin(theta)], [-np.sin(theta), np.cos(theta)]])
        q = p@rot + [dx+row["dx_mm"], dy+row["dy_mm"]] + extra["radius_mm"]*np.array(active["normal"])
        edge = np.roll(p, -1, axis=0)-p
        normals = np.column_stack((edge[:, 1], -edge[:, 0]))/np.linalg.norm(edge, axis=1)[:, None]
        prior = np.roll(normals, 1, axis=0)
        slot = p+extra["gap_mm"]*(normals+prior)/(1+(normals*prior).sum(axis=1))[:, None]
        self.shapes = [(slot, "#70d5c5"), (p, "#92a1b6"), (q, "#ffbd58")]
        self.circles = []
        if extra.get("bore"):
            self.circles = [(np.zeros(2), extra["bore"][1], "#70d5c5"),
                            (q[0]-(p@rot)[0], extra["bore"][0], "#ffbd58")]
        self.caption = f'约束状态 {active["state"]+1}    ·    偏航 {active["yaw_deg"]:.4g}°'
        self.update()

    def paintEvent(self, event):
        if not self.shapes:
            return
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#12293f"))
        pts = np.vstack([xy for xy, _ in self.shapes])
        center = (pts.min(axis=0)+pts.max(axis=0))/2
        scale = min(np.array([self.width()-80, self.height()-90])/np.ptp(pts, axis=0))
        for i, (xy, color) in enumerate(self.shapes):
            poly = (xy-center)*[scale, -scale]+[self.width()/2, self.height()/2]
            p.setPen(QPen(QColor(color), 1.8, Qt.DashLine if i == 1 else Qt.SolidLine))
            p.drawPolygon(QPolygonF([QPointF(*v) for v in poly]))
            p.drawText(14+i*94, 23, ["匹配槽", "名义工件", "最差姿态之一"][i])
        for c, radius, color in self.circles:
            pos = (c-center)*[scale, -scale]+[self.width()/2, self.height()/2]
            p.setPen(QPen(QColor(color), 1.8))
            p.drawEllipse(QPointF(*pos), radius*scale, radius*scale)
        tag(p, QPointF(self.width()/2, self.height()-20), self.caption)
        p.end()
