"""Standalone mechanical editor with offline study and playback tools."""
from copy import deepcopy
from datetime import datetime
from pathlib import Path
from time import perf_counter

import numpy as np
from PyQt5.QtCore import Qt, QSize, QTimer, QPointF
from PyQt5.QtGui import QColor, QIcon, QPainter, QPixmap, QPolygonF, QKeySequence
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QFileDialog, QFrame, QHBoxLayout, QLabel,
    QListWidget, QListWidgetItem, QMenu, QMessageBox, QPushButton, QShortcut,
    QSizePolicy, QVBoxLayout, QWidget, QInputDialog,
)
from scipy.spatial.transform import Rotation

from viewer.manual import Handbook
from .design import ROOT, COLORS, MODES, DEMOS, SHAPES, Design, Part, demo
from .inspector import Choose, Inspector, Number, row
from .geometry import rotation
from .meshes import imported, inspect_mesh
from .physics import Simulation, angles
from .readouts import ContactTable, LoadPanel, Plot, PENS
from .style import STYLE
from .viewport import Viewport

OUT = ROOT/"outputs/assembly"


def button(text, slot=None, name=""):
    b = QPushButton(text)
    b.setObjectName(name)
    b.setCursor(Qt.PointingHandCursor)
    b.setAutoDefault(False)
    if slot:
        b.clicked.connect(lambda: slot())
    return b


def label(text, kind=""):
    w = QLabel(text)
    w.setObjectName(kind)
    return w


def panel(parent, orientation=QHBoxLayout, margin=10, name="panel", stretch=0):
    f = QFrame()
    f.setObjectName(name)
    layout = orientation(f)
    layout.setContentsMargins(margin, margin, margin, margin)
    layout.setSpacing(7)
    parent.addWidget(f, stretch)
    return layout


def menu_button(name, options, kind=""):
    b = button(name+"  ▾", name=kind)
    menu = QMenu(b)
    for title, handler in options:
        if handler:
            menu.addAction(title, handler)
        else:
            menu.addSeparator()
    b.setMenu(menu)
    return b


def cube(color):
    pix = QPixmap(48, 48)
    pix.fill(Qt.transparent)
    p = QPainter(pix)
    p.setRenderHint(QPainter.Antialiasing)
    points = [(24, 2), (44, 12), (24, 22), (4, 12), (4, 35), (24, 46), (44, 35)]
    p.setPen(Qt.NoPen)
    for face, shade in (("0123", QColor(color).lighter(117)), ("3254", QColor(color)),
                        ("2165", QColor(color).darker(128))):
        p.setBrush(shade)
        p.drawPolygon(QPolygonF([QPointF(*points[int(i)]) for i in face]))
    p.end()
    return QIcon(pix)


class Workbench(QWidget):
    def __init__(self, design=None, name="双爪夹取与抬升", path=None):
        super().__init__()
        self.setObjectName("app")
        self.setStyleSheet(STYLE)
        self.setWindowIcon(cube("#16b5a5"))
        screen = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1480, screen.width()-24), min(910, screen.height()-60))
        self.timer = QTimer(self, interval=20)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.undo, self.redo = [], []
        self.path, self.title, self.modified = path, name, False
        self.sim = None
        self.root = QVBoxLayout(self)
        self.root.setContentsMargins(0, 0, 0, 0)
        self.root.setSpacing(0)
        self.top()
        body = QHBoxLayout()
        body.setContentsMargins(10, 10, 10, 0)
        body.setSpacing(10)
        self.root.addLayout(body, 1)
        left = QWidget()
        left.setFixedWidth(247)
        body.addWidget(left)
        stack = QVBoxLayout(left)
        stack.setSpacing(9)
        stack.setContentsMargins(0, 0, 0, 0)
        self.navigator(stack)
        center = QVBoxLayout()
        center.setSpacing(8)
        body.addLayout(center, 1)
        self.middle(center)
        self.inspector = Inspector()
        self.inspector.setFixedWidth(308)
        self.inspector.apply_requested.connect(self.apply)
        self.inspector.dirty_changed.connect(self.history_buttons)
        body.addWidget(self.inspector)
        self.status = label("", "muted")
        self.status.setContentsMargins(16, 4, 14, 6)
        self.root.addWidget(self.status)
        self.handbook = Handbook(self)
        for key, action in [("F1", self.help), ("Space", self.play_pause), ("Home", self.reset),
                            ("R", self.view.fit), ("Esc", self.view.cancel_drag), ("Ctrl+Z", self.backward), ("Ctrl+Y", self.forward),
                            ("Ctrl+S", self.save), ("Ctrl+O", self.open), ("Ctrl+D", self.duplicate),
                            ("Ctrl+N", lambda: self.example("empty"))]:
            QShortcut(QKeySequence(key), self, activated=action)
        self.install(Simulation(design if design is not None else demo()), True)
        self.message("直接拖动工件摆放    ·    左拖空白处旋转视角    中键平移    滚轮缩放    ·    Ctrl+Z 撤销    空格开始仿真    F1 手册")

    def top(self):
        bar = panel(self.root, margin=12, name="bar")
        logo = QLabel()
        logo.setPixmap(cube("#1bc1af").pixmap(29, 29))
        bar.addWidget(logo)
        bar.addWidget(label("装配力学", "brand"))
        bar.addWidget(label("   MuJoCo    ", "engine"))
        bar.addWidget(menu_button("文件", [
            ("新建空白装配     Ctrl+N", lambda: self.example("empty")),
            ("打开装配           Ctrl+O", self.open), ("保存装配           Ctrl+S", self.save),
            ("另存为…", lambda: self.save(True)), ("", None),
            ("导入 STL / OBJ / STEP…", self.import_file),
            ("保存截图", self.capture), ("导出载荷 CSV…", self.export),
            ("", None), ("早期课题 T06 – T09…", self.legacy)], "light"))
        bar.addWidget(menu_button("示例", [(v, lambda checked=False, k=k: self.example(k))
                                            for k, v in DEMOS.items()], "light"))
        bar.addWidget(button("保存", self.save, "light"))
        bar.addWidget(button("实验中心", self.study, "main"))
        bar.addStretch()
        self.title_label = label("", "engine")
        bar.addWidget(self.title_label)
        bar.addStretch()
        self.undo_button = button("撤销", self.backward, "light")
        self.redo_button = button("重做", self.forward, "light")
        self.undo_button.setToolTip("撤销上一步编辑    Ctrl+Z")
        self.redo_button.setToolTip("重做    Ctrl+Y")
        bar.addWidget(self.undo_button)
        bar.addWidget(self.redo_button)
        for name, slot in [("截图", self.capture), ("导出 CSV", self.export), ("手册  F1", self.help)]:
            bar.addWidget(button(name, slot, "light"))

    def navigator(self, stack):
        box = panel(stack, QVBoxLayout, 11, stretch=1)
        self.count = label("", "muted")
        top = row(label("装配树", "heading"))
        top.addStretch()
        top.addWidget(self.count)
        box.addLayout(top)
        add = menu_button("＋ 添加零件", [(v[0], lambda checked=False, k=k: self.add(k))
                                         for k, v in SHAPES.items() if k != "mesh"], "main")
        box.addLayout(row(add, button("导入模型", self.import_file)))
        self.tree = QListWidget()
        self.tree.setIconSize(QSize(22, 22))
        self.tree.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.tree.setMinimumHeight(80)
        self.tree.currentRowChanged.connect(self.select)
        box.addWidget(self.tree, 1)
        box.addLayout(row(button("复制", self.duplicate), button("删除", self.remove)))
        self.loads = LoadPanel(self.details)
        stack.addWidget(self.loads)

    def middle(self, center):
        run = panel(center, margin=8)
        self.play = button("▶  开始仿真", self.play_pause, "main")
        self.play.setMinimumWidth(116)
        self.play.setToolTip("从设置好的初始姿态开始，暂停后可继续    空格")
        self.speed = Choose()
        self.speed.addItems(["0.1×", "0.25×", "0.5×", "1×", "2×"])
        self.speed.setCurrentIndex(2)
        self.step = button("单步", self.single)
        for w in (self.play, self.step, button("复位", self.reset), self.speed):
            run.addWidget(w)
        run.addStretch()
        self.stop = QCheckBox("合力暂停")
        self.limit = Number(5., .1, 3)
        self.limit.setRange(.001, 1e6)
        self.limit.setFixedWidth(76)
        self.clock = label("0.000 s", "clock")
        run.addWidget(self.stop)
        run.addWidget(self.limit)
        run.addWidget(label("N   "))
        run.addWidget(self.clock)
        viewbox = panel(center, QVBoxLayout, 0, stretch=1)
        viewbox.setSpacing(0)
        tools = QHBoxLayout()
        tools.setContentsMargins(8, 7, 8, 7)
        tools.setSpacing(4)
        viewbox.addLayout(tools)
        self.view = Viewport(self.apply)
        self.view.preview_changed.connect(self.preview_pose)
        self.view.picked.connect(self.select)
        self.view.transformed.connect(self.transform)
        self.mode_group = QButtonGroup(self)
        self.tools = {}
        for i, (title, key) in enumerate((("自由摆放", "free"), ("平移", "move"),
                                          ("旋转", "rotate"), ("观察", "camera"))):
            b = button(title, lambda mode=key: self.mode(mode))
            b.setCheckable(True)
            b.setChecked(i == 0)
            self.tools[key] = b
            b.setToolTip({"free": "左拖移动，右拖旋转。Ctrl + 左拖保持高度，Shift + 左拖升降，Shift + 右拖绕视线转动。",
                          "move": "拖动彩色箭头沿世界轴移动",
                          "rotate": "拖动彩色圆环绕世界轴旋转",
                          "camera": "左拖旋转视角，右拖平移视野"}[key])
            self.mode_group.addButton(b, i)
            tools.addWidget(b)
        tools.addWidget(menu_button("视角", [(v, lambda checked=False, k=k: self.view.fit(k)) for k, v in
                                              [("iso", "全景  R"), ("top", "俯视"), ("front", "正视"), ("side", "侧视")]]))
        tools.addStretch()
        for name, key in (("力箭头", "vectors"), ("路径", "path"), ("半透明", "ghost"),
                          ("碰撞体", "colliders"), ("网格", "show_grid")):
            b = button(name)
            b.setCheckable(True)
            b.setChecked(getattr(self.view, key))
            b.toggled.connect(lambda on, attr=key: self.overlay(attr, on))
            tools.addWidget(b)
        viewbox.addWidget(self.view, 1)
        self.pose = label("", "muted")
        self.pose.setAlignment(Qt.AlignCenter)
        self.pose.setContentsMargins(0, 6, 0, 6)
        viewbox.addWidget(self.pose)
        chart = panel(center, QVBoxLayout, 9)
        self.plot = Plot()
        self.plot.setFixedHeight(110)
        titles = row(label("接触力  / N", "heading"))
        titles.addStretch()
        for i, name in enumerate(("Fx", "Fy", "Fz", "合力")):
            titles.addWidget(QLabel(f'<b style="color:{PENS[i]}">━ {name}　</b>'))
        titles.addWidget(label("近 2 s", "muted"))
        chart.addLayout(titles)
        chart.addWidget(self.plot)

    def overlay(self, key, on):
        setattr(self.view, key, on)
        self.view.update()

    def message(self, text):
        self.status.setText(text.replace("\n", " ")[:130])

    def error(self, exc):
        self.pause()
        QMessageBox.warning(self, "无法完成操作", str(exc)[:750])

    def update_title(self):
        title = self.title + ("  *" if self.modified else "")
        self.title_label.setText(title[:25])
        self.setWindowTitle(f"{title}  —  装配力学  /  MuJoCo")

    def history_buttons(self):
        self.undo_button.setEnabled(bool(self.undo) or self.inspector.dirty)
        self.redo_button.setEnabled(bool(self.redo) and not self.inspector.dirty)

    def set_pose_label(self, pos, rot):
        xyz = "    ".join(f"{0 if abs(v) < .005 else v:.2f}" for v in pos)
        rxyz = "    ".join(f"{0 if abs(v) < .005 else v:.2f}" for v in rot)
        self.pose.setText(f"XYZ   {xyz}  mm      ·      Rxyz   {rxyz} °")

    def preview_pose(self, gesture):
        if gesture is None:
            p = self.sim.design.parts[self.sim.selected]
            self.inspector.preview_pose(p.pos, p.angles)
            self.refresh()
        else:
            self.inspector.preview_pose(gesture.pos, gesture.angles)
            self.set_pose_label(gesture.pos, gesture.angles)
            self.loads.preview()
            self.tree_contacts(set())

    def mark_contacts(self):
        s = self.sim
        contacts = s.data.contact
        ids = contacts.geom[contacts.efc_address >= 0]
        self.view.contact_count = len(ids)
        touching = {s.index[b] for b in s.model.geom_bodyid[ids].flat}
        self.tree_contacts(touching)

    def tree_contacts(self, touching):
        for i in touching ^ self.touching:
            self.tree.item(i).setText(("●  " if i in touching else "")+self.tree_titles[i])
        self.touching = touching

    def refresh(self):
        s = self.sim
        self.view.running = self.timer.isActive()
        if not self.view.running:
            self.play.setText("▶  继续仿真" if s.data.time else "▶  开始仿真")
        if s.data.time and self.view.mode != "camera":
            self.set_tool("camera")
        self.clock.setText(f"{s.data.time:.4f} s")
        self.mark_contacts()
        self.loads.refresh(s)
        if s.selected < 0:
            self.pose.setText("请选择或添加零件")
        else:
            r = Rotation.from_matrix(s.data.xmat[s.ids[s.selected]].reshape(3, 3))
            self.set_pose_label(s.origin*1000, angles(r))
        self.view.update()
        self.plot.update()

    def install(self, sim, fit=False):
        self.pause()
        if self.sim is not None and self.sim.data.time:
            self.set_tool("free")
        self.sim = self.plot.sim = sim
        self.play.setEnabled(bool(sim.ids))
        self.step.setEnabled(bool(sim.ids))
        self.view.bind(sim, fit)
        self.tree.blockSignals(True)
        self.tree.clear()
        self.tree_titles = []
        self.touching = set()
        self.count.setText(f"{len(sim.ids)} 件")
        for i, p in enumerate(sim.design.parts):
            title = ("   ↳  " if p.mode == "child" else "") + p.name
            item = QListWidgetItem(cube(COLORS[p.color]), f"{title}   ·   {MODES[p.mode]}")
            self.tree_titles.append(item.text())
            item.setToolTip(p.name+("  →  "+sim.design.parts[p.parent].name if p.mode == "child" else ""))
            item.setSizeHint(QSize(180, 36))
            self.tree.addItem(item)
        self.tree.setCurrentRow(sim.selected)
        self.tree.blockSignals(False)
        self.inspector.bind(sim)
        self.update_title()
        self.refresh()

    def commit(self, design, selected, fit=False):
        self.pause()
        if selected >= 0 and len(design.parts) == len(self.sim.ids):
            before = self.sim.design.parts[selected]
            after = design.parts[selected]
            if tuple(before.pos) != tuple(after.pos) or tuple(before.angles) != tuple(after.angles):
                change = rotation(after.angles) * rotation(before.angles).inv()
                # Preserve rigid offsets in the design as well as during integration.
                design = deepcopy(design)
                for child in design.parts:
                    if child.mode == "child" and child.parent == selected:
                        pos = change.apply(np.array(child.pos)-before.pos)+after.pos
                        child.pos = tuple(map(float, pos))
                        child.angles = tuple(map(float, angles(change*rotation(child.angles))))
        try:
            new = Simulation(design, selected)
        except Exception as exc:
            self.error(exc)
            return False
        self.undo = (self.undo+[(self.sim.design, self.sim.selected)])[-40:]
        self.redo.clear()
        self.modified = True
        self.install(new, fit)
        self.message("已更新装配并回到初始时刻。可按 Ctrl+Z 撤销，Ctrl+S 保存。")
        return True

    def apply(self):
        return not self.inspector.dirty or self.commit(self.inspector.draft, self.sim.selected)

    def travel_history(self, src, dest):
        if self.view.cancel_drag():
            return
        if self.inspector.dirty:
            self.inspector.bind(self.sim)
        elif src:
            design, index = src.pop()
            dest.append((self.sim.design, self.sim.selected))
            self.modified = True
            self.install(Simulation(design, index))
            self.message("已撤销上一步编辑    ·    Ctrl+Y 重做" if src is self.undo else "已重做编辑    ·    Ctrl+Z 撤销")

    def backward(self):
        self.travel_history(self.undo, self.redo)

    def forward(self):
        self.travel_history(self.redo, self.undo)

    def select(self, index):
        if index < 0 or index == self.sim.selected:
            return
        if not self.apply():
            self.tree.setCurrentRow(self.sim.selected)
            return
        self.view.cancel_drag()
        self.view.handles.clear()
        self.view.segments.clear()
        self.sim.select(index)
        self.tree.setCurrentRow(index)
        self.inspector.bind(self.sim)
        self.refresh()
        self.message("已切换选中件。曲线及峰值从当前物理步重新记录，力矩参考点为该零件原点。")

    def set_tool(self, mode):
        self.tools[mode].setChecked(True)
        self.view.mode = mode
        self.view.handles.clear()
        self.view.segments.clear()
        self.view.update()

    def mode(self, mode):
        self.view.cancel_drag()
        if mode != "camera":
            if not self.apply():
                self.set_tool(self.view.mode)
                return
            if self.sim.data.time or self.timer.isActive():
                self.reset()
            self.message("直接拖动工件或彩色手柄    ·    Shift + 右拖绕视线转动    ·    Esc 取消    Ctrl+Z 撤销    空格开始仿真")
        else:
            self.message("观察模式    ·    左键旋转视角    右键平移    滚轮缩放    单击选择测力对象")
        self.set_tool(mode)

    def transform(self, pos, rot):
        if not self.apply():
            return
        d = deepcopy(self.sim.design)
        i = self.sim.selected
        d.parts[i].pos, d.parts[i].angles = tuple(map(float, pos)), tuple(map(float, rot))
        self.commit(d, i)

    def insert(self, p):
        d = deepcopy(self.sim.design)
        if d.parts:
            m = self.sim.model
            z = max(m.geom_rbound[g]+d.parts[self.sim.index[b]].pos[2]*.001
                    for g, b in enumerate(m.geom_bodyid))
            depth = (inspect_mesh(p.mesh)[2][2]*p.size[0] if p.mesh else max(p.size))
            p.pos = (0., 0., float(1000*z + .5*depth+5))
        d.parts.append(p)
        self.commit(d, len(d.parts)-1, True)
        self.inspector.tabs.setCurrentIndex(0)

    def add(self, shape):
        if self.apply():
            name, _, size = SHAPES[shape]
            self.insert(Part(f"{name} {len(self.sim.ids)+1}", shape, size, color="青绿"))

    def duplicate(self):
        if self.sim.selected < 0 or not self.apply():
            return
        d = deepcopy(self.sim.design)
        p = deepcopy(d.parts[self.sim.selected])
        p.name = p.name[:76]+" 副本"
        p.pos = (p.pos[0]+40, *p.pos[1:])
        d.parts.append(p)
        self.commit(d, len(d.parts)-1, True)

    def remove(self):
        if self.sim.selected < 0 or not self.apply():
            return
        d, i = deepcopy(self.sim.design), self.sim.selected
        d.remove(i)
        self.commit(d, min(i, len(d.parts)-1))

    def pause(self):
        if self.timer.isActive():
            self.message("仿真已暂停    ·    装配树 ● 表示接触件    ·    选择零件可以查看对应的接触力")
        self.timer.stop()
        self.view.running = False
        self.play.setText("▶  继续仿真" if self.sim and self.sim.data.time else "▶  开始仿真")
        self.step.setEnabled(bool(self.sim and self.sim.ids))
        self.view.update()

    def play_pause(self):
        if self.view.drag is not None:
            return
        if self.timer.isActive():
            self.pause()
        elif self.apply() and self.sim.ids:
            self.set_tool("camera")
            self.view.running = True
            self.play.setText("Ⅱ  暂停仿真")
            self.step.setEnabled(False)
            self.previous = perf_counter()
            self.credit = 0.
            self.timer.start()
            self.message("仿真中    ·    装配树 ● 表示接触件    ·    选中件的红点为接触点，黄箭头为受力方向，箭长不表示大小。")

    def tick(self):
        now = perf_counter()
        speed = float(self.speed.currentText()[:-1])
        self.credit += min(.08, now-self.previous)*speed
        self.previous = now
        n = int(self.credit/self.sim.dt)
        self.credit -= n*self.sim.dt
        try:
            # Do not freeze the UI when many contacts make the requested rate unattainable.
            while n > 0:
                batch = min(4, n)
                if self.sim.advance(batch, self.limit.value() if self.stop.isChecked() else None):
                    self.pause()
                    self.message("选中件的接触合力已达阈值。取消勾选或提高阈值后继续。")
                    break
                n -= batch
                if perf_counter()-now > .022:
                    break
            self.refresh()
        except ArithmeticError as exc:
            self.error(exc)

    def single(self):
        if self.view.drag is None and self.apply():
            self.set_tool("camera")
            try:
                self.sim.advance()
                self.refresh()
            except ArithmeticError as exc:
                self.error(exc)

    def reset(self):
        self.view.cancel_drag()
        self.pause()
        self.set_tool("free")
        self.sim.reset()
        self.refresh()
        self.message("仿真已复位，保留当前装配和相机。")

    def details(self):
        self.pause()
        if self.sim.selected >= 0:
            ContactTable(self, self.sim).exec_()

    def legacy(self):
        self.pause()
        from viewer.replay import Replay
        from viewer.window import Workbench as HistoricalViewer
        if not getattr(self, "historical", None) or not self.historical.isVisible():
            self.historical = HistoricalViewer(Replay.load())
            self.historical.show()
        self.historical.raise_()
        self.historical.activateWindow()

    def study(self, folder=None):
        from .center import Center
        self.pause()
        if not self.apply():
            return
        if hasattr(self, "center"):
            self.center.deleteLater()
        self.center = Center(self)
        self.center.show()
        if folder:
            self.center.load(Path(folder))
        return self.center

    def help(self):
        self.pause()
        self.handbook.show_mode("装配力学 · 快速上手")

    def leave(self):
        self.pause()
        if not self.modified and not self.inspector.dirty:
            return True
        reply = QMessageBox.question(self, "装配有未保存更改", "保存当前装配？",
                                     QMessageBox.Save | QMessageBox.Discard | QMessageBox.Cancel,
                                     QMessageBox.Save)
        return reply == QMessageBox.Discard or (reply == QMessageBox.Save and self.save())

    def new_document(self, design, title, path=None):
        sim = Simulation(design)
        self.path, self.title, self.modified = path, title, False
        self.undo.clear()
        self.redo.clear()
        self.set_tool("free")
        self.install(sim, True)
        self.inspector.tabs.setCurrentIndex(0 if sim.ids else 2)
        self.message("已加载 "+title+"    ·    文件保存初始设计与运动参数，导出 CSV 保存载荷历史。")

    def example(self, key):
        if self.leave():
            try:
                self.new_document(demo(key), DEMOS[key])
            except Exception as exc:
                self.error(exc)

    def open(self):
        if not self.leave():
            return
        filename, _ = QFileDialog.getOpenFileName(self, "打开装配", str(OUT), "装配 (*.json)")
        if filename:
            try:
                path = Path(filename)
                self.new_document(Design.load(path), path.stem, path)
            except Exception as exc:
                self.error(exc)

    def save(self, ask=False):
        self.pause()
        if not self.apply():
            return False
        try:
            path = self.path
            if path is None or ask:
                OUT.mkdir(parents=True, exist_ok=True)
                filename, _ = QFileDialog.getSaveFileName(self, "保存装配", str(OUT/(self.title+".json")), "装配 (*.json)")
                if not filename:
                    return False
                path = Path(filename)
                if not path.suffix:
                    path = path.with_suffix(".json")
            self.sim.design.save(path)
            self.path, self.title, self.modified = path, path.stem, False
            self.update_title()
            self.message("已保存设计及嵌入模型    "+str(path))
            return True
        except Exception as exc:
            self.error(exc)
            return False

    def import_file(self):
        self.pause()
        if not self.apply():
            return
        filename, _ = QFileDialog.getOpenFileName(self, "导入零件", str(ROOT/"model"),
                                                   "三维模型 (*.stl *.STL *.obj *.OBJ *.step *.STEP *.stp *.STP)")
        if not filename:
            return
        try:
            QApplication.setOverrideCursor(Qt.WaitCursor)
            try:
                p = imported(filename)
                _, _, span, _ = inspect_mesh(p.mesh)
            finally:
                QApplication.restoreOverrideCursor()
            desc = "包围盒居中    "+" × ".join("%.3g" % v for v in span)
            if Path(filename).suffix.lower() not in (".step", ".stp"):
                unit, ok = QInputDialog.getItem(self, "源模型单位", desc, ["mm", "cm", "m", "inch"], 0, False)
                if not ok:
                    return
                p.size = ({"mm": 1, "cm": 10, "m": 1000, "inch": 25.4}[unit],)
            method, ok = QInputDialog.getItem(self, "选择碰撞形状", desc+"\n凸包会封孔。沿 Z 拉伸忽略侧孔与变截面。",
                                              ["凸包", "沿 Z 拉伸顶面"], 0, False)
            if ok:
                p.collision = "cap" if method.startswith("沿") else "hull"
                self.insert(p)
        except Exception as exc:
            self.error(exc)

    def capture(self):
        try:
            OUT.mkdir(parents=True, exist_ok=True)
            path = OUT/datetime.now().strftime("assembly_%Y%m%d_%H%M%S_%f.png")
            if not self.grab().save(str(path)):
                raise OSError("截图无法写入")
            self.message("截图已保存    "+str(path))
        except OSError as exc:
            self.error(exc)

    def export(self):
        self.pause()
        if not self.sim.history:
            self.message("先选择需要记录的零件。")
            return
        try:
            OUT.mkdir(parents=True, exist_ok=True)
            path = OUT/datetime.now().strftime("contact_%Y%m%d_%H%M%S.csv")
            filename, _ = QFileDialog.getSaveFileName(self, "导出选中件载荷", str(path), "CSV (*.csv)")
            if filename:
                self.sim.export(filename)
                self.message(f"已导出最近 {len(self.sim.history)} 个物理步样本    {filename}")
        except OSError as exc:
            self.error(exc)

    def closeEvent(self, e):
        if not self.leave():
            e.ignore()
            return
        self.view.release()
        self.handbook.close()
        e.accept()
