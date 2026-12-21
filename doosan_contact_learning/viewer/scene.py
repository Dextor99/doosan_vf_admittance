"""MuJoCo rendering and screen-space annotations for the peg apparatus."""
from math import exp
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from PyQt5.QtCore import Qt, QPointF, QRectF, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF, QPainterPath
from PyQt5.QtWidgets import QWidget

from contact_sim.frames import insertion_frame
from contact_sim.geometry import BORE_RADIUS, PLATE_HALF_THICKNESS_M


def display_model(xml):
    # Lights, surface colours and camera settings are local to the viewer.
    root = ET.fromstring(xml)
    ET.SubElement(ET.SubElement(root, "asset"), "texture", type="skybox", builtin="gradient",
                  rgb1=".045 .09 .145", rgb2=".09 .15 .22", width="256", height="1536")
    world = root.find("worldbody")
    for direction, diffuse, specular in [
        ("0.6 0.5 -0.9", ".65 .75 .86", ".6 .7 .75"),
        ("-0.7 -0.6 -0.1", ".32 .45 .5", ".55 .6 .6"),
    ]:
        ET.SubElement(world, "light", directional="true", dir=direction,
                      diffuse=diffuse, specular=specular, castshadow="false")
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    model.geom_rgba[:] = [.54, .62, .74, 1]
    model.geom("peg").rgba[:] = [.12, .68, .69, 1]
    model.vis.global_.offwidth = 1600
    model.vis.global_.offheight = 1200
    model.vis.quality.offsamples = 4
    model.vis.quality.numslices = 96
    model.vis.headlight.ambient[:] = .33
    model.vis.headlight.diffuse[:] = .40
    model.vis.headlight.specular[:] = .48
    model.vis.map.znear = .008
    model.vis.global_.ipd = 0
    return model


def draw_arrow(painter, a, b, color, label=""):
    line = b - a
    length = np.hypot(line.x(), line.y())
    if length < 4:
        return
    u = line / length
    v = QPointF(-u.y(), u.x())
    painter.setPen(QPen(QColor(color), 2.2))
    painter.drawLine(a, b - u * 5)
    painter.setPen(Qt.NoPen)
    painter.setBrush(QColor(color))
    painter.drawPolygon(QPolygonF([b, b - u*10 + v*4, b - u*10 - v*4]))
    painter.setBrush(Qt.NoBrush)
    if label:
        p = b + u*14
        painter.setPen(QColor(color))
        painter.drawText(QRectF(p.x()-16, p.y()-10, 32, 20), Qt.AlignCenter, label)


def forces_on_peg(model, data):
    """Force on the peg in W. MuJoCo reports the force on the second geom."""
    peg = model.geom("peg").id
    for i, contact in enumerate(data.contact):
        if peg not in contact.geom:
            continue
        wrench = np.zeros(6)
        mj.mj_contactForce(model, data, i, wrench)
        force = contact.frame.reshape(3, 3).T @ wrench[:3]
        yield contact.pos, -force if contact.geom[0] == peg else force


class Scene(QWidget):

    def __init__(self):
        super().__init__()
        self.setMinimumSize(440, 340)
        self.setCursor(Qt.OpenHandCursor)
        self.renderer = None
        self.cam = mj.MjvCamera()
        self.reset_camera()
        self.overlays = dict(world=True, task=False, path=True, contact=True)
        self.points = []
        self.resize_timer = QTimer(self, interval=100, singleShot=True)
        self.resize_timer.timeout.connect(self.update)
        task = insertion_frame()
        self.task_origin = task.point_to_world(np.zeros(3))
        self.task_axes = [task.vector_to_world(axis) for axis in np.eye(3)]
        self.probe = False
        self.render_size = None

    def load(self, xml, probe=False):
        model = display_model(xml)
        self.release()
        self.model = model
        self.data = mj.MjData(model)
        self.probe = probe
        self.bore = not probe and model.ngeom > 1
        if self.bore:
            model.geom_rgba[:model.geom("peg").id, 3] = .44
        self.reset_camera()
        if model.nmesh:
            self.cam.elevation = -38
            self.cam.lookat[2] = .009
            self.cam.distance = .052
        self.update()

    def release(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def reset_camera(self, view="iso"):
        self.cam.lookat[:] = (0, 0, .010 if getattr(self, "probe", False) else .0135)
        self.cam.distance = .060 if getattr(self, "probe", False) else .064
        self.cam.azimuth, self.cam.elevation = {
            "iso": (125, -23), "front": (90, 0), "top": (90, -89.99)
        }[view]
        self.update()

    def mousePressEvent(self, event):
        self.anchor = event.pos()
        self.setCursor(Qt.ClosedHandCursor)

    def mouseReleaseEvent(self, event):
        self.setCursor(Qt.OpenHandCursor)

    def mouseMoveEvent(self, event):
        delta = event.pos() - self.anchor
        self.anchor = event.pos()
        if event.buttons() & Qt.LeftButton:
            self.cam.azimuth -= delta.x() * .4
            self.cam.elevation = np.clip(self.cam.elevation - delta.y()*.4, -89.99, 89.99)
        elif event.buttons() & Qt.RightButton and self.renderer:
            mj.mjv_moveCamera(self.model, mj.mjtMouse.mjMOUSE_MOVE_V,
                              delta.x()/self.height(), delta.y()/self.height(),
                              self.renderer.scene, self.cam)
        self.update()

    def wheelEvent(self, event):
        self.cam.distance = np.clip(self.cam.distance * exp(-event.angleDelta().y()/1000), .012, .18)
        self.update()

    def project(self, p):
        delta = np.asarray(p) - self.eye
        d = delta @ self.forward
        if d <= 1e-6:
            return None
        return QPointF(self.width()/2 + self.scale*(delta @ self.right)/d,
                       self.height()/2 - self.scale*(delta @ self.up)/d)

    def _overlay(self, painter):
        # World and task triads are projected from their true origins (metres).
        for key, origin, axes, name, length in [
            ("world", np.zeros(3), np.eye(3), "W", .013),
            ("task", self.task_origin, self.task_axes, "T", .009),
        ]:
            if not self.overlays[key]:
                continue
            base = self.project(origin)
            if base is None:
                continue
            for axis, text, color in zip(axes, "XYZ", ["#ff827b", "#96e691", "#75bcff"]):
                end = self.project(origin + length * axis)
                if end is not None:
                    draw_arrow(painter, base, end, color, text + " " + name)
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor("#eefaff"))
            painter.drawEllipse(base, 3, 3)
            painter.setBrush(Qt.NoBrush)

        if self.overlays["path"] and not self.probe:
            # The bore entrance is a virtual reference in free space.
            painter.setPen(QPen(QColor("#ffc26d"), 1.6, Qt.DashLine))
            ring = [self.project((BORE_RADIUS*np.cos(t), BORE_RADIUS*np.sin(t),
                                  PLATE_HALF_THICKNESS_M)) for t in np.linspace(0, 2*np.pi, 97)]
            if not self.bore and None not in ring:
                painter.drawPolyline(QPolygonF(ring))
            path = QPainterPath()
            first = True
            for xyz in self.points:
                screen = self.project(xyz)
                if screen is not None:
                    if first:
                        path.moveTo(screen)
                        first = False
                    else:
                        path.lineTo(screen)
            painter.setPen(QPen(QColor("#f6fbff"), 2.3, Qt.DotLine))
            painter.drawPath(path)
            tip = self.project(self.data.qpos - [0, 0, self.model.geom("peg").size[1]])
            if tip is not None:
                painter.setBrush(QColor("#fcbb63"))
                painter.setPen(QPen(QColor("#2a3849"), 1))
                painter.drawEllipse(tip, 4.5, 4.5)
                painter.setBrush(Qt.NoBrush)

        if self.overlays["contact"] and self.probe:
            # Arrows show direction only. The numeric force comes from the contact solve.
            for pos, force in forces_on_peg(self.model, self.data):
                norm = np.linalg.norm(force)
                point = self.project(pos)
                if point is None:
                    continue
                if norm > 1e-12:
                    end = self.project(pos + force * (.006 / norm))
                    if end is not None:
                        draw_arrow(painter, point, end, "#ffb547")
                painter.setPen(QPen(QColor("#fff3d1"), 1))
                painter.setBrush(QColor("#ff6649"))
                painter.drawEllipse(point, 4, 4)
                painter.setBrush(Qt.NoBrush)

    def _grid(self):
        scene = self.renderer.scene
        line = mj.mjtGeom.mjGEOM_LINE
        z = -PLATE_HALF_THICKNESS_M/.002 - .01 if self.probe or self.bore else 0
        for i in range(-15, 16):
            rgb = [.21, .32, .42] if i % 5 == 0 else [.115, .19, .27]
            for a, b in [((i, -15, z), (i, 15, z)), ((-15, i, z), (15, i, z))]:
                g = scene.geoms[scene.ngeom]
                mj.mjv_initGeom(g, line, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                                np.array([*rgb, 1], dtype=np.float32))
                mj.mjv_connector(g, line, 1, np.array(a)*.002, np.array(b)*.002)
                scene.ngeom += 1

    def resizeEvent(self, event):
        self.resize_timer.start()
        super().resizeEvent(event)

    def paintEvent(self, event):
        if not hasattr(self, "data"):
            return
        w, h = self.width(), self.height()
        # Avoid reallocating GL buffers while a window is being dragged.
        factor = min(1.2, 1600/w, 1200/h)
        size = (round(w*factor), round(h*factor))
        if self.renderer is None or (self.render_size != size and not self.resize_timer.isActive()):
            self.release()
            self.renderer = mj.Renderer(self.model, height=size[1], width=size[0])
            self.render_size = size
        self.renderer.update_scene(self.data, camera=self.cam)
        self._grid()
        cam = self.renderer.scene.camera[0]
        self.eye = cam.pos.copy()
        self.forward, self.up = cam.forward.copy(), cam.up.copy()
        self.right = np.cross(self.forward, self.up)
        self.scale = h * cam.frustum_near / (cam.frustum_top - cam.frustum_bottom)
        rgb = self.renderer.render()
        size = self.render_size
        image = QImage(rgb.data, size[0], size[1], rgb.strides[0], QImage.Format_RGB888)
        painter = QPainter(self)
        painter.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
        painter.drawImage(self.rect(), image)
        self._overlay(painter)
        painter.end()
