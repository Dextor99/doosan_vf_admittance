"""Local XY sketch editor. Vertex coordinates are never implicitly re-centered."""
from PyQt5.QtCore import Qt, QPointF, pyqtSignal
from PyQt5.QtGui import QPainter, QPen, QColor, QPolygonF
from PyQt5.QtWidgets import (
    QComboBox, QDialog, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget,
)
import numpy as np

from .meshes import sketch_pieces
from .numeric_list import NumericList


class Canvas(QWidget):
    append = pyqtSignal(float, float)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(460, 440)
        self.setMouseTracking(True)
        self.setCursor(Qt.CrossCursor)
        self.points = []
        self.pitch = 5.
        self.cursor_xy = None

    def point(self, x, y):
        return QPointF(self.width()/2 + self.spacing*x/self.pitch, self.height()/2-self.spacing*y/self.pitch)

    def xy(self, event):
        x = round((event.x()-self.width()/2)/self.spacing)
        y = round((self.height()/2-event.y())/self.spacing)
        return x*self.pitch, y*self.pitch

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.append.emit(*self.xy(event))

    def mouseMoveEvent(self, event):
        self.cursor_xy = self.xy(event)
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        self.spacing = min(self.width(), self.height()) / 24
        p.fillRect(self.rect(), QColor("#13283e"))
        p.setRenderHint(QPainter.Antialiasing)
        for i in range(-24, 25):
            p.setPen(QPen(QColor("#526d86" if i == 0 else "#233e57"), 1))
            u = i*self.pitch
            p.drawLine(self.point(-24*self.pitch, u), self.point(24*self.pitch, u))
            p.drawLine(self.point(u, -24*self.pitch), self.point(u, 24*self.pitch))
        polygon = QPolygonF([self.point(*v) for v in self.points])
        p.setPen(QPen(QColor("#63dcc4"), 2))
        p.setBrush(QColor("#4531bba5"))
        p.drawPolygon(polygon)
        for i, q in enumerate(polygon):
            p.setBrush(QColor("#ffcb6d"))
            p.drawEllipse(q, 3.5, 3.5)
            p.drawText(q+QPointF(6, -7), str(i+1))
        p.setPen(QColor("white"))
        p.drawText(14, 24, "+Y ↑     +X →")
        if self.cursor_xy is not None:
            x, y = self.cursor_xy
            p.drawText(15, self.height()-14, f"X {x:g}    Y {y:g} mm")


class Sketch(QDialog):
    def __init__(self, parent, outline):
        super().__init__(parent)
        self.setWindowTitle("截面草图  ·  局部 XY 平面")
        self.resize(795, 540)
        body = QHBoxLayout(self)
        self.canvas = Canvas()
        body.addWidget(self.canvas, 1)
        side = QVBoxLayout()
        body.addLayout(side)
        side.addWidget(QLabel("单击网格加点，按顺序自动闭合"))
        pitch = QComboBox()
        pitch.addItems(["0.1", "0.5", "1", "2", "5", "10", "20", "50", "100"])
        pitch.setCurrentIndex(4)
        pitch.currentTextChanged.connect(self.zoom)
        side.addWidget(QLabel("每格  / mm"))
        side.addWidget(pitch)
        side.addWidget(QLabel("顶点  X, Y  / mm    每行一个"))
        editor = NumericList(multiline=True)
        editor.input.setMaximumHeight(16777215)
        editor.input.setMinimumHeight(72)
        editor.setFixedWidth(248)
        self.text = editor.input
        self.text.textChanged.connect(self.preview)
        self.canvas.append.connect(self.append)
        side.addWidget(editor, 1)
        self.warning = QLabel()
        self.warning.setWordWrap(True)
        self.warning.setFixedWidth(240)
        side.addWidget(self.warning)
        for title, slot in [("退回一点", self.pop), ("清空画布", self.text.clear), ("完成草图", self.confirm)]:
            b = QPushButton(title)
            b.clicked.connect(slot)
            b.setAutoDefault(False)
            side.addWidget(b)
        self.text.setPlainText("\n".join(f"{x:g}, {y:g}" for x, y in outline))
        extent = max(abs(v) for xy in outline for v in xy)
        for i in range(pitch.count()):
            if 10*float(pitch.itemText(i)) >= extent:
                pitch.setCurrentIndex(i)
                break

    def append(self, x, y):
        self.text.appendPlainText(f"{x:g}, {y:g}")

    def pop(self):
        self.text.setPlainText("\n".join(self.text.toPlainText().strip().splitlines()[:-1]))

    def zoom(self, value):
        self.canvas.pitch = float(value)
        self.canvas.update()

    def preview(self):
        self.warning.clear()
        try:
            values = []
            for line in self.text.toPlainText().splitlines():
                if line.strip():
                    x, y = map(float, line.replace("，", " ").replace(",", " ").split())
                    if not np.isfinite([x, y]).all() or max(abs(x), abs(y)) > 1.e7:
                        raise ValueError
                    values.append((x, y))
            self.canvas.points = values
            self.canvas.update()
        except ValueError:
            self.warning.setText("检查坐标，每行输入一对数。")

    def confirm(self):
        self.preview()
        if self.warning.text():
            return
        try:
            sketch_pieces(self.canvas.points, 1.)
        except ValueError as exc:
            self.warning.setText(str(exc))
            return
        self.accept()
