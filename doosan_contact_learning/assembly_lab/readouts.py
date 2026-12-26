"""Readouts for the selected body. Peak tracking runs at physics rate."""
from itertools import islice

import numpy as np
from PyQt5.QtCore import Qt, QPointF, QRectF
from PyQt5.QtGui import QPainter, QPen, QColor, QPolygonF
from PyQt5.QtWidgets import (
    QAbstractItemView, QDialog, QFrame, QGridLayout, QLabel, QPushButton, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget,
)

from .inspector import caption, row
from .viewport import pairs

PENS = ("#e5685a", "#069780", "#3986d0", "#193856")


def fmt(x):
    return f"{0 if abs(x) < 5e-4 else x:.3f}"


class LoadPanel(QFrame):
    def __init__(self, detail):
        super().__init__()
        self.setObjectName("panel")
        root = QVBoxLayout(self)
        root.setContentsMargins(15, 10, 15, 14)
        root.setSpacing(6)
        self.count = caption("", "tag")
        root.addLayout(row(caption("接触合力", "heading"), self.count))
        self.norm = caption("", "metric")
        self.peak = caption("")
        root.addWidget(self.norm)
        root.addWidget(self.peak)
        axes = QGridLayout()
        root.addLayout(axes)
        axes.addWidget(caption("轴"), 0, 0)
        axes.addWidget(caption("力  / N"), 0, 1)
        axes.addWidget(caption("矩  / N·m"), 0, 2)
        self.fields = []
        for i, name in enumerate("XYZ"):
            axes.addWidget(caption(name, name), i+1, 0)
            for k in range(2):
                value = QLabel()
                value.setObjectName("number")
                axes.addWidget(value, i+1, k+1)
                self.fields.append(value)
        self.others = caption("", "pair")
        root.addWidget(self.others)
        more = QPushButton("接触点明细")
        more.clicked.connect(detail)
        root.addWidget(more)

    def preview(self):
        self.norm.setText("— N")
        self.count.setText("摆放中")
        self.peak.setText("松开后更新初始接触")
        self.others.setText("尚未开始仿真")
        for field in self.fields:
            field.setText("—")

    def refresh(self, sim):
        self.norm.setText(fmt(sim.norm)+" N")
        self.count.setText(str(len(sim.points))+" 点")
        self.peak.setText(f"峰值  {fmt(sim.peak)} N    ·    世界系")
        for label, v in zip(self.fields, np.stack([sim.load.force, sim.load.moment], axis=1).flat):
            label.setText(fmt(v))
        contacts = [f"{sim.design.parts[i].name[:8]}    {np.linalg.norm(f):.2f} N"
                    for i, _, f, _ in pairs(sim)]
        lines = contacts[:3]
        if len(contacts) > 3:
            lines.append(f"另有 {len(contacts)-3} 件")
        self.others.setText("\n".join(lines) or "当前无接触载荷")


class ContactTable(QDialog):
    def __init__(self, parent, sim):
        super().__init__(parent)
        self.setWindowTitle("接触点明细")
        self.resize(1010, 490)
        layout = QVBoxLayout(self)
        layout.addWidget(caption(f"{sim.design.parts[sim.selected].name}   ·   {sim.data.time:.5f} s    ·    世界系，力指向选中件所受方向", "heading"))
        columns = ["接触对象", "X mm", "Y mm", "Z mm", "Fx N", "Fy N", "Fz N", "|F| N",
                   "法向 N", "切向 N", "压入 mm"]
        table = QTableWidget(len(sim.points), len(columns))
        table.setHorizontalHeaderLabels(columns)
        table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        table.setSelectionBehavior(QAbstractItemView.SelectRows)
        table.setAlternatingRowColors(True)
        for i, q in enumerate(sim.points):
            force = q.load.force
            norm = np.linalg.norm(force)
            shear = np.sqrt(max(0, norm**2-q.normal**2))
            values = [*q.pos*1000, *force, norm, q.normal, shear, q.depth]
            table.setItem(i, 0, QTableWidgetItem(sim.design.parts[q.other].name))
            for j, value in enumerate(values):
                table.setItem(i, j+1, QTableWidgetItem(f"{value:.5f}"))
        table.resizeColumnsToContents()
        layout.addWidget(table)
        if not sim.points:
            layout.addWidget(caption("选中件此刻无接触。可运行到接触时暂停，再打开明细。"))


class Plot(QWidget):
    def __init__(self):
        super().__init__()
        self.sim = None
        self.setMinimumHeight(85)

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        sim = self.sim
        if sim is None or not sim.history:
            return
        recent = list(islice(reversed(sim.history), int(2/sim.dt)+1))
        data = np.array([(r[0], *r[10:14]) for r in recent])
        start = max(0, data[0, 0]-2.)
        x, y = 60, 10
        w, h = self.width()-x-12, self.height()-y-23
        upper = max(.01, np.max(data[:, 1:]))*1.05
        lower = min(0., np.min(data[:, 1:]))*1.05
        if abs(lower) < upper*1e-3:
            lower = 0.
        for v in (lower, upper, 0. if lower < 0 else upper*.5):
            py = y + (upper-v)/(upper-lower)*h
            if v == 0. and lower != 0. and (py > y+h-14 or py < y+14):
                continue
            p.setPen(QPen(QColor("#dae4ec"), 1))
            p.drawLine(QPointF(x, py), QPointF(x+w, py))
            p.setPen(QColor("#60768b"))
            p.drawText(QRectF(0, py-11, x-7, 22), Qt.AlignRight | Qt.AlignVCenter, f"{v:.3g}")
        for i in range(5):
            p.setPen(QColor("#70869b"))
            p.drawText(QRectF(x-36+(w-16)*i/4, y+h+2, 70, 20), Qt.AlignCenter, f"{start+i*.5:.2f}")
        if len(data) < 2:
            return
        px = x+(data[:, 0]-start)*w/2
        # Preserve high and low samples of every bucket, even for sub-frame impacts.
        stride = max(1, len(px)//max(1, w))
        for i in (3, 0, 1, 2):
            v = data[:, i+1]
            if stride > 1:
                blocks = v[:len(v)//stride*stride].reshape(-1, stride)
                first = np.arange(len(blocks))*stride
                ids = np.sort(np.r_[first+blocks.argmin(axis=1), first+blocks.argmax(axis=1), len(px)-1])
            else:
                ids = slice(None)
            py = y + (upper-v[ids])/(upper-lower)*h
            p.setPen(QPen(QColor(PENS[i]), 2.8 if i == 3 else 1.6))
            p.drawPolyline(QPolygonF([QPointF(a, b) for a, b in zip(px[ids], py)]))
