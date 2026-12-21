"""Local-only playback and static contact inspection. No hardware hooks."""
from datetime import datetime, timezone
from pathlib import Path
import time

import mujoco as mj
import numpy as np
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QKeySequence
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QFileDialog, QFrame, QGridLayout, QHBoxLayout, QLabel,
    QMessageBox, QPushButton, QShortcut, QSlider, QStackedWidget, QVBoxLayout, QWidget,
)

from contact_sim.frames import measure_insertion
from contact_sim.wrench import peg_loads
from contact_sim.fixture import ChamferBore, StraightBore
from experiments.records import OUTPUTS
from .charts import Charts, OffsetPad
from .replay import Replay
from .scene import Scene
from .manual import Handbook


STYLE = """
QWidget {font-size:14px;color:#1d394e;}
QWidget#app {background:#edf2f6;}
QFrame#card {background:white;border:1px solid #d9e3eb;border-radius:10px;}
QLabel#title {font-weight:700;font-size:20px;color:#102e46;}
QLabel#section {font-size:16px;font-weight:700;}
QLabel#tag {color:#007f78;font-weight:700;background:#def3ef;border-radius:5px;padding:5px 10px;}
QLabel#muted {font-size:12px;color:#5e7588;}
QLabel#value {font-size:19px;font-weight:700;color:#173b55;}
QLabel#note {color:#bacdde;font-size:12px;}
QWidget#bar {background:#101d2d;}
QPushButton,QComboBox {background:#fff;border:1px solid #cfdce5;padding:6px 12px;border-radius:6px;}
QPushButton:hover,QComboBox:hover {border-color:#008d85;background:#eef9f8;}
QPushButton:pressed {background:#d4edec;}
QPushButton:checked,QPushButton#primary {background:#007e77;color:white;border:1px solid #007e77;}
QPushButton#primary:hover {background:#006a64;}
QPushButton:disabled,QComboBox:disabled {color:#94a2b1;}
QComboBox QAbstractItemView {background:white;selection-background-color:#daefee;selection-color:#1d394e;}
QToolTip {background:#102e46;color:white;border:1px solid #68869b;}
QSlider::groove:horizontal {height:5px;background:#d8e4eb;border-radius:2px;}
QSlider::sub-page:horizontal {background:#0b948c;border-radius:2px;}
QSlider::handle:horizontal {width:14px;margin:-5px 0;background:#007e77;border-radius:7px;}
QCheckBox {spacing:6px;padding-right:6px;}
"""


def label(text, name=""):
    w = QLabel(text)
    w.setObjectName(name)
    return w


def button(text, slot, name=""):
    w = QPushButton(text)
    w.setObjectName(name)
    w.setCursor(Qt.PointingHandCursor)
    w.clicked.connect(slot)
    w.setAutoDefault(False)
    return w


def panel(parent_layout, kind=QHBoxLayout, name="card", margin=14):
    frame = QFrame()
    frame.setObjectName(name)
    layout = kind(frame)
    layout.setContentsMargins(margin, margin, margin, margin)
    layout.setSpacing(10)
    parent_layout.addWidget(frame)
    return layout


class SeekSlider(QSlider):
    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.mouseMoveEvent(event)
        else:
            super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        fraction = (event.x()-7)/max(1, self.width()-14)
        self.setValue(round(self.minimum() + fraction*(self.maximum()-self.minimum())))


class Workbench(QWidget):
    def __init__(self, replay):
        super().__init__()
        self.setObjectName("app")
        self.setWindowTitle("接触仿真工作台   ·   MuJoCo")
        self.setStyleSheet(STYLE)
        self.resize(1380, 860)
        self.timeline = replay
        self.runs = {replay.bore: replay}
        self.index = 0
        self.timer = QTimer(self, interval=16)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(16, 14, 16, 14)
        outer.setSpacing(12)
        title = panel(outer, margin=11)
        title.addWidget(label("  接触仿真工作台", "title"))
        title.addWidget(label("MuJoCo  /  离线", "tag"))
        title.addSpacing(15)
        self.mode = QComboBox()
        self.mode.addItems(["T06    空场位置跟随", "T07    直孔接触检查", "T08    同轴动态插入", "T09    倒角接触检查"])
        title.addWidget(self.mode)
        title.addStretch()
        self.source = label("", "muted")
        title.addWidget(self.source)
        title.addWidget(button("手册 F1", self.open_manual))
        title.addWidget(button("打开运行记录", self.open_run))
        title.addWidget(button("保存截图", self.capture_clicked, "primary"))
        middle = QHBoxLayout()
        middle.setSpacing(12)
        outer.addLayout(middle, 1)
        left = panel(middle, QVBoxLayout, margin=0)
        left.setSpacing(0)
        middle.setStretch(0, 1)
        tools = QHBoxLayout()
        tools.setContentsMargins(14, 10, 14, 10)
        tools.setSpacing(14)
        self.scene = Scene()
        self.layers = {}
        for key, text in [("world","世界系 W"), ("task","任务系 T"), ("path","轨迹与孔口"), ("contact","接触力")]:
            option = QCheckBox(text)
            option.setChecked(self.scene.overlays[key])
            option.toggled.connect(lambda on, k=key: self.layer(k, on))
            self.layers[key] = option
            tools.addWidget(option)
        tools.addStretch()
        for view, name in [("front","正视"), ("top","俯视"), ("iso","复位")]:
            tools.addWidget(button(name, lambda _, v=view: self.scene.reset_camera(v)))
        left.addLayout(tools)
        left.addWidget(self.scene, 1)
        hint = panel(left, name="bar", margin=10)
        self.legend = label("", "note")
        hint.addWidget(self.legend)
        hint.addStretch()
        hint.addWidget(label("左键旋转   ·   右键平移   ·   滚轮缩放", "note"))
        self.detail = QStackedWidget()
        self.detail.setFixedWidth(375)
        middle.addWidget(self.detail)
        self._make_replay_panel()
        self._make_probe_panel()
        self._make_controls(outer)
        self.mode.setCurrentIndex(2 if replay.bore else 0)
        self.mode.currentIndexChanged.connect(self.switch_mode)
        self.switch_mode(self.mode.currentIndex())
        for key, func in [("F1", self.open_manual), ("Space", self.play_pause), ("Left", lambda: self.step(-1)),
                          ("Right", lambda: self.step(1)), ("Home", lambda: self.seek(0)),
                          ("R", self.scene.reset_camera)]:
            QShortcut(QKeySequence(key), self, activated=func)

    def _make_replay_panel(self):
        page = QWidget()
        self.detail.addWidget(page)
        base = QVBoxLayout(page)
        base.setContentsMargins(0, 0, 0, 0)
        metrics = panel(base, QGridLayout)
        self.phase = label("", "tag")
        self.model_label = label("", "section")
        metrics.addWidget(self.model_label, 0, 0)
        metrics.addWidget(self.phase, 0, 1, Qt.AlignRight)
        self.metrics = []
        for i, text in enumerate(["销尖深度  /  mm", "接触点数", "Z 指令  /  mm", "Z 伺服力  /  N"]):
            metrics.addWidget(label(text, "muted"), 1+i//2*2, i%2)
            value = label("", "value")
            metrics.addWidget(value, 2+i//2*2, i%2)
            self.metrics.append(value)
        graph = panel(base, QVBoxLayout)
        base.setStretch(1, 1)
        row = QHBoxLayout()
        row.addWidget(label("同步曲线", "section"))
        row.addStretch()
        self.series_key = label("", "muted")
        row.addWidget(self.series_key)
        graph.addLayout(row)
        self.charts = Charts()
        graph.addWidget(self.charts, 1)
        self.charts.seek.connect(self.seek)
        graph.addWidget(label("跟踪误差为三轴指令与实际位置之差的模长", "muted"))

    def _make_probe_panel(self):
        page = QWidget()
        self.detail.addWidget(page)
        base = QVBoxLayout(page)
        base.setContentsMargins(0, 0, 0, 0)
        probe = panel(base, QVBoxLayout)
        probe.addWidget(label("静态检查  ·  三轴位置", "section"))
        self.fixture = QComboBox()
        for n in (32, 64):
            for angle, mode in [(0., "面中心"), (np.pi/n, "分段接缝")]:
                self.fixture.addItem(f"孔壁  {n} 段    ·    +X 对准{mode}",
                                     StraightBore(segments=n, rotation_rad=angle))
        self.fixture.currentIndexChanged.connect(self.change_fixture)
        probe.addWidget(self.fixture)
        spec = self.fixture.currentData()
        self.dimensions = label(f"圆销 Ø{spec.peg_radius_m*2000:g} mm    /    直孔 Ø{spec.bore_radius_m*2000:g} mm"
                              f"    /    径向间隙 {spec.clearance_m*1000:g} mm", "muted")
        self.straight_text = self.dimensions.text()
        probe.addWidget(self.dimensions)
        self.probes = []
        for text, lo, hi in [("X 偏移", -100, 100), ("Y 偏移", -100, 100), ("销尖深度", -500, 1000)]:
            row = QHBoxLayout()
            row.addWidget(label(text))
            row.addStretch()
            value = label("", "value")
            row.addWidget(value)
            probe.addLayout(row)
            slider = SeekSlider(Qt.Horizontal)
            slider.setRange(lo, hi)
            slider.valueChanged.connect(self.update_probe)
            probe.addWidget(slider)
            self.probes.append((slider, value))
        presets = QHBoxLayout()
        for name, mm in [("同轴", 0), ("−0.6 mm", -60), ("+0.6 mm", 60)]:
            presets.addWidget(button(name, lambda _, x=mm: self.set_probe(x, 0, 95 if self.chamfer else 500)))
        probe.addLayout(presets)
        self.depth_presets = QWidget()
        depths = QHBoxLayout(self.depth_presets)
        depths.setContentsMargins(0, 0, 0, 0)
        for text, depth in [("入口 0 mm", 0), ("斜面 0.95 mm", 95), ("直壁 1.2 mm", 120)]:
            depths.addWidget(button(text, lambda _, v=depth: self.probes[2][0].setValue(v)))
        probe.addWidget(self.depth_presets)
        report = panel(base, QVBoxLayout)
        self.probe_state = label("", "section")
        self.probe_info = label("")
        report.addWidget(self.probe_state)
        row = QHBoxLayout()
        self.pad = OffsetPad(spec.clearance_m*1000)
        self.pad.moved.connect(lambda x, y: self.set_probe(x, y, self.probes[2][0].value()))
        row.addWidget(self.pad)
        row.addWidget(self.probe_info, 1)
        report.addLayout(row)
        report.addWidget(label("拖动左图调整偏移，虚线圈表示名义径向间隙。", "muted"))
        note = label("调节滑块后按指定位置求解接触。箭头只表示各接触点对圆销的施力方向。静态穿入值不用于估计真实工件载荷。", "muted")
        note.setWordWrap(True)
        report.addWidget(note)
        self.loads = label("", "muted")
        report.addWidget(self.loads)
        base.addStretch()

    def _make_controls(self, layout):
        ctl = panel(layout, margin=12)
        self.controls = ctl.parentWidget()
        ctl.addWidget(button("上一步", lambda: self.step(-1)))
        self.play = button("播放", self.play_pause, "primary")
        self.play.setFixedWidth(72)
        ctl.addWidget(self.play)
        ctl.addWidget(button("下一步", lambda: self.step(1)))
        self.clock = label("")
        self.clock.setFixedWidth(135)
        ctl.addWidget(self.clock)
        self.slider = SeekSlider(Qt.Horizontal)
        self.slider.valueChanged.connect(self.seek)
        ctl.addWidget(self.slider, 1)
        self.step_text = label("", "muted")
        self.step_text.setMinimumWidth(115)
        ctl.addWidget(self.step_text)
        self.rate = QComboBox()
        for rate in (.1, .25, .5, 1, 2):
            self.rate.addItem(f"{rate:g} ×", rate)
        self.rate.setCurrentIndex(1)
        self.rate.currentIndexChanged.connect(self.anchor_time)
        ctl.addWidget(self.rate)
        self.loop = QCheckBox("循环")
        ctl.addWidget(self.loop)

    def switch_mode(self, mode):
        self.pause()
        bore = mode == 2
        self.chamfer = mode == 3
        mode = mode in (1, 3)
        self.detail.setCurrentIndex(int(mode))
        self.controls.setVisible(not mode)
        self.layers["path"].setVisible(not mode)
        self.layers["contact"].setVisible(bool(mode))
        if mode:
            self.depth_presets.setVisible(self.chamfer)
            self.dimensions.setText("孔口 Ø13 mm    /    直孔 Ø11 mm    /    倒角 1 × 1 mm"
                                    if self.chamfer else self.straight_text)
            self.scene.load(self.probe_spec().xml(), probe=True)
            self.source.setToolTip("")
            self.source.setText("静态正向计算")
            self.legend.setText("红点  接触点    /    橙色箭头  受力方向")
            self.set_probe(60, 0, 95 if self.chamfer else 500)
        else:
            if bore not in self.runs:
                self.runs[bore] = Replay.load(bore=bore)
            self.timeline = run = self.runs[bore]
            self.model_label.setText("三轴圆销  ·  直孔" if bore else "三轴圆销  ·  无孔壁")
            self.layers["path"].setText("销尖轨迹" if bore else "轨迹与孔口")
            actual, ref = ("直孔", "空场") if bore else ("实际", "连续参考")
            self.series_key.setText(f'<font color="#007e77">━ {actual}</font>　<font color="#c27b26">┄ {ref}</font>')
            source = "默认仿真" if run.source.endswith(".json") else "记录 " + run.source[-8:]
            self.source.setText(f'{source}    ·    积分 {1000*run.cfg["physics_dt_s"]:g} ms    ·    指令 {1000*run.cfg["control_dt_s"]:g} ms')
            self.source.setToolTip(run.source)
            self.legend.setText("半透明孔壁    /    金色点  销尖" if bore else "虚线环  虚拟孔口    /    金色点  销尖")
            self.scene.load(run.xml)
            self.charts.bind(run)
            self.slider.setRange(0, len(run.times)-1)
            self.seek(0)

    def layer(self, key, enabled):
        self.scene.overlays[key] = enabled
        self.scene.update()

    def probe_spec(self):
        spec = self.fixture.currentData()
        return ChamferBore(segments=spec.segments, rotation_rad=spec.rotation_rad) if self.chamfer else spec

    def change_fixture(self):
        if self.scene.probe:
            view = self.scene.cam
            saved = view.lookat.copy(), view.distance, view.azimuth, view.elevation
            self.scene.load(self.probe_spec().xml(), probe=True)
            view.lookat[:], view.distance, view.azimuth, view.elevation = saved
            self.update_probe()

    def set_probe(self, x, y, depth):
        for (slider, _), value in zip(self.probes, [x, y, depth]):
            slider.blockSignals(True)
            slider.setValue(value)
            slider.blockSignals(False)
        self.update_probe()

    def update_probe(self):
        if not self.scene.probe:
            return
        m, d = self.scene.model, self.scene.data
        for slider, text in self.probes:
            text.setText(f"{slider.value()/100:.2f} mm")
        x, y, depth = [slider.value()*1e-5 for slider, _ in self.probes]
        d.qpos[:] = x, y, self.probe_spec().center_z(depth)
        d.qacc_warmstart[:] = 0
        mj.mj_forward(m, d)
        _, _, _, wrist, tip = peg_loads(m, d)
        def components(v):
            return "   ".join(f"{x:+.4f}" for x in v)
        self.loads.setText("世界系 W    ·    X / Y / Z    ·    静态等效载荷\n"
                           f"力  mN           {components(wrist.force*1e3)}\n"
                           f"上端 μN·m    {components(wrist.moment*1e6)}\n"
                           f"销尖 μN·m    {components(tip.moment*1e6)}")
        self.pad.set_offset(x*1000, y*1000, d.ncon > 0)
        overlap = max([0.] + [-c.dist for c in d.contact])
        self.probe_state.setText(f"接触点    {d.ncon}" if d.ncon else "无接触")
        self.probe_state.setStyleSheet("color:#b94d25;" if d.ncon else "color:#007e77;")
        self.probe_info.setText(f"径向偏移     {np.hypot(x,y)*1000:.3f} mm\n"
                                f"最大穿入     {overlap*1000:.3f} mm\n"
                                f"侧向合力     {np.linalg.norm(d.qfrc_constraint[:2])*1000:.4f} mN")
        self.scene.update()

    def pause(self):
        self.timer.stop()
        self.play.setText("播放")

    def anchor_time(self):
        self.wall = time.perf_counter()
        self.sim = self.timeline.times[self.index]

    def play_pause(self):
        if self.scene.probe:
            return
        if self.timer.isActive():
            self.pause()
        else:
            if self.index == self.slider.maximum():
                self.seek(0)
            self.anchor_time()
            self.timer.start()
            self.play.setText("暂停")

    def tick(self):
        t = self.sim + (time.perf_counter()-self.wall)*self.rate.currentData()
        end = self.timeline.times[-1]
        if t >= end:
            if self.loop.isChecked():
                t %= end
                self.wall, self.sim = time.perf_counter(), t
            else:
                self.pause()
                t = end
        self.show_index(self.timeline.index_at(t))

    def step(self, delta):
        self.seek(self.index + delta)

    def seek(self, index):
        if not self.scene.probe:
            self.pause()
            self.show_index(min(max(index, 0), self.slider.maximum()))

    def show_index(self, index):
        self.index = index
        run = self.timeline
        d = self.scene.data
        run.apply(self.scene.model, d, index)
        self.slider.blockSignals(True)
        self.slider.setValue(index)
        self.slider.blockSignals(False)
        digits = 4 if run.cfg["physics_dt_s"] < .001 else 3
        self.clock.setText(f"{d.time:.{digits}f}  /  {run.times[-1]:.3f} s")
        self.step_text.setText(f"步  {index} / {self.slider.maximum()}")
        depth = measure_insertion(d.qpos).depth_m
        phase = ("孔内" if depth >= 0 else "接近") if run.bore else "运动"
        self.phase.setText("保持" if d.time >= run.cfg["move_duration_s"] else phase)
        for metric, value in zip(self.metrics, [f"{depth*1000:+.4f}", str(d.ncon),
                                               f"{d.ctrl[2]*1000:.4f}", f"{d.qfrc_actuator[2]:+.5f}"]):
            metric.setText(value)
        self.charts.index = index
        self.charts.update()
        self.scene.points = run.positions[index::-max(1,index//100)][::-1] - [0, 0, self.scene.model.geom("peg").size[1]]
        self.scene.update()

    def open_manual(self):
        if not hasattr(self, "handbook"):
            self.handbook = Handbook(self)
        try:
            self.handbook.show_mode(self.mode.currentText().split()[0])
        except OSError as exc:
            QMessageBox.warning(self, "无法读取操作手册", str(exc))

    def open_run(self):
        self.pause()
        path = QFileDialog.getExistingDirectory(self, "选择 T06 或 T08 运行目录", str(OUTPUTS))
        if not path:
            return
        try:
            replay = Replay.load(path)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            QMessageBox.warning(self, "打开失败", str(exc))
            return
        self.runs[replay.bore] = replay
        index = 2 if replay.bore else 0
        if self.mode.currentIndex() == index:
            self.switch_mode(index)
        else:
            self.mode.setCurrentIndex(index)

    def capture_clicked(self):
        try:
            self.save_capture()
        except OSError as exc:
            QMessageBox.warning(self, "截图保存失败", str(exc))

    def save_capture(self):
        out = OUTPUTS / "viewer"
        out.mkdir(parents=True, exist_ok=True)
        stem = "probe" if self.scene.probe else f"approach_{self.index}"
        if self.chamfer:
            stem = "chamfer"
        if not self.scene.probe and self.timeline.bore:
            stem = f"bore_{self.index}"
        path = out / f"{stem}_{datetime.now(timezone.utc):%Y%m%dT%H%M%S_%fZ}.png"
        if not self.grab().save(str(path)):
            raise OSError(f"无法写入 {path}")
        self.setWindowTitle(f"已保存   {path}")
        return path

    def closeEvent(self, event):
        self.pause()
        self.scene.release()
        super().closeEvent(event)
