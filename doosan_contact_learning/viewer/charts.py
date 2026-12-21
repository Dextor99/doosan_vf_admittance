"""Small multiples synchronized to the playback cursor."""
import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget


class Charts(QWidget):
    seek = pyqtSignal(int)

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(275)
        self.setCursor(Qt.CrossCursor)
        self.setToolTip("点击或拖动曲线定位到对应的物理步")

    def bind(self, run):
        self.run = run
        self.index = 0
        self.series = [
            ("中心高度 Z", "mm", run.positions[:, 2]*1000, (run.free_z if run.bore else run.references[:, 2])*1000),
            ("轴向速度 Vz", "mm/s", run.velocities[:, 2]*1000, (run.free_vz if run.bore else run.ref_velocities[:, 2])*1000),
            ("跟踪误差", "mm", run.errors*1000, None),
        ]
        self.cache = None
        self.update()

    def mousePressEvent(self, event):
        fraction = (event.x() - 45) / (self.width() - 57)
        self.seek.emit(self.run.index_at(fraction * self.run.times[-1]))

    mouseMoveEvent = mousePressEvent

    def paintEvent(self, event):
        if not hasattr(self, "run"):
            return
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        width = self.width() - 57
        height = (self.height() - 19) / 3
        left = 45
        if self.cache != (width, height):
            self.cache = (width, height)
            self.paths = []
            for i, (_, _, actual, ref) in enumerate(self.series):
                low, high = min(actual), max(actual)
                if ref is not None:
                    low, high = min(low, min(ref)), max(high, max(ref))
                if high - low < 1e-8:
                    low, high = low - .001, high + .001
                def path(values):
                    x = left + width * self.run.times / self.run.times[-1]
                    y = i*height + 32 + (height-45)*(high-values)/(high-low)
                    return QPolygonF([QPointF(a, b) for a, b in zip(x, y)])
                self.paths.append((low, high, path(actual), None if ref is None else path(ref)))
        cursor = left + width*self.run.times[self.index]/self.run.times[-1]
        font = p.font()
        for i, (title, unit, actual, _) in enumerate(self.series):
            y = i*height
            low, high, series, reference = self.paths[i]
            font.setPixelSize(13)
            font.setBold(True)
            p.setFont(font)
            p.setPen(QColor("#20405a"))
            p.drawText(QRectF(0, y, 130, 23), Qt.AlignVCenter, title)
            p.setPen(QColor("#007f78"))
            p.drawText(QRectF(120, y, self.width()-126, 23), Qt.AlignVCenter | Qt.AlignRight,
                       f"{actual[self.index]:.4f}  {unit}")
            font.setBold(False)
            font.setPixelSize(11)
            p.setFont(font)
            for level, val in ((0, high), (1, low)):
                line_y = y + 32 + level*(height-45)
                p.setPen(QColor("#7e91a4"))
                p.drawText(QRectF(-1, line_y-8, 41, 16), Qt.AlignVCenter | Qt.AlignRight, f"{val:.2f}")
                p.setPen(QColor("#dce5ec"))
                p.drawLine(QPointF(left, line_y), QPointF(left+width, line_y))
            p.setPen(QPen(QColor("#038a84"), (2.8 if self.run.bore else 1.7) if i != 2 else 1.05))
            p.drawPolyline(series)
            if reference is not None:
                p.setPen(QPen(QColor("#d98e35"), 1.5, Qt.DashLine))
                p.drawPolyline(reference)
            p.setPen(QPen(QColor("#55778d"), 1, Qt.DotLine))
            p.drawLine(QPointF(cursor, y+27), QPointF(cursor, y+height-9))
            p.setPen(QPen(Qt.white, 1.5))
            p.setBrush(QColor("#007f78"))
            p.drawEllipse(series[self.index], 4.4, 4.4)
            p.setBrush(Qt.NoBrush)
        p.setPen(QColor("#718799"))
        for fraction in (0, .25, .5, .75, 1):
            x = left + fraction*width
            p.drawText(QRectF(x-19, self.height()-20, 38, 16), Qt.AlignCenter,
                       f"{self.run.times[-1]*fraction:g}")
        p.drawText(5, self.height()-7, "t / s")
        p.end()


class OffsetPad(QWidget):
    """Top view of peg centre offsets, with the nominal clearance circle."""
    moved = pyqtSignal(int, int)

    def __init__(self, clearance_mm):
        super().__init__()
        self.setFixedSize(148, 148)
        self.setCursor(Qt.CrossCursor)
        self.setToolTip("拖动圆点改变世界系 X 和 Y 偏移，虚线圈表示名义径向间隙")
        self.clearance = clearance_mm
        self.x_mm = self.y_mm = 0.
        self.hit = False

    def set_offset(self, x, y, hit):
        self.x_mm, self.y_mm, self.hit = x, y, hit
        self.update()

    def mousePressEvent(self, event):
        self.moved.emit(round((event.x()-74)*100/56), round((74-event.y())*100/56))

    mouseMoveEvent = mousePressEvent

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(18, 18, 112, 112, QColor("#f1f6fa"))
        p.setPen(QPen(QColor("#a4bacb"), 1))
        p.drawLine(18, 74, 130, 74)
        p.drawLine(74, 18, 74, 130)
        origin = QPointF(74, 74)
        marker = origin + QPointF(self.x_mm*56, -self.y_mm*56)
        p.setPen(QPen(QColor("#16877d"), 1.4, Qt.DashLine))
        p.drawEllipse(origin, self.clearance*56, self.clearance*56)
        p.setPen(QPen(QColor("#405f7b"), 1.5))
        p.drawLine(origin, marker)
        p.drawText(134, 79, "X")
        p.drawText(70, 13, "Y")
        p.setPen(QPen(Qt.white, 1.5))
        p.setBrush(QColor("#eb6038" if self.hit else "#007e77"))
        p.drawEllipse(marker, 6, 6)
        p.end()
