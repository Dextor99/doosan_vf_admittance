"""Offline experiments with an isolated worker, comparable runs and synchronized review."""
from pathlib import Path
import sys
from time import monotonic
import zipfile

import numpy as np
from PyQt5.QtCore import Qt, QProcess, QTimer, QUrl
from PyQt5.QtGui import QColor, QDesktopServices
from PyQt5.QtWidgets import (
    QAbstractItemView, QApplication, QDialog, QFileDialog, QFormLayout, QFrame,
    QHBoxLayout, QHeaderView, QScrollArea,
    QShortcut, QSlider, QStackedWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from viewer.manual import Handbook
from .analysis_view import Chart, Replay, Section, model_for, TEAL, BLUE, AMBER
from .design import ROOT, Design, demo
from .inspector import Choose, Number, caption, row
from .numeric_list import NumericList
from .protocols import FIELDS, STORE, choices, settings
from .studies import prepare, load_report, read
from .window import button, label, panel, menu_button

COLUMNS = {
    "height": "reason dx dy turn worst peak_n peak_nm ms",
    "joint": "reason dx dy turn worst penalty peak_n peak_nm ms",
    "sixd": "reason dx dy loaded peak_n peak_nm final_z_mm ms",
    "p0": "reason ms peak_n peak_nm goal worst margin slip first_delta_ms tolerance_1um longest_contact_ms loaded_at_fork",
    "scene": "reason peak_n peak_nm impulse_ns peak_normal_n final_z_mm rmse_n",
    "recovery": "reason time_ms peak_n peak_nm impulse_ns hold_decisions release_start_ms stable",
    "fasttrack": "reason elapsed_ms peak_n peak_nm impulse_ns A B C",
    "paired": "reason time_s peak_n peak_nm impulse_ns final_error_mm held stable",
    "surface": "reason time_s peak_n impulse_ns rmse_n coverage loss_s",
    "geometry": "reason margin_mm dx_mm dy_mm wall_mm bore_mm active_count",
    "predict": "phase channel count rmse bias abs_p99",
}
TITLES = dict(turn="转角 °", penalty="代价增量", dx="修正 X mm", dy="修正 Y mm", loaded="有载帧", longest_contact_ms="最长有载 ms", loaded_at_fork="分支前有载", wall_mm="外槽 mm", bore_mm="孔柱 mm", first_delta_ms="偏离 A / ms", tolerance_1um="放宽 1 μm", ms="耗时 ms", goal="动作编号", worst="预测最差 mm", slip="滑移 mm", margin="末段裕量 mm",
              reason="结果", peak_n="峰值 N", peak_nm="峰值 Nm", impulse_ns="冲量 N·s",
              time_s="时长 s", elapsed_ms="耗时 ms", time_ms="耗时 ms", peak_normal_n="法向和峰值 N",
              final_z_mm="末位 Z mm", rmse_n="RMSE N", hold_decisions="暂停帧数", release_start_ms="释放 ms",
              final_error_mm="终偏 mm", stable="释放稳定", held="保持", coverage="覆盖率", loss_s="失接 s",
              phase="阶段", channel="通道", count="样本", abs_p99="绝对误差 P99", margin_mm="最差裕量 mm",
              dx_mm="修正 X mm", dy_mm="修正 Y mm", active_count="紧约束数", rmse="RMSE", bias="偏差")
LABELS = dict(lateral_excess_N="横向力超额 N", post_normal_N="柱法向力之和 N", rim_normal_N="槽法向力之和 N", gate_min_N="释放测力块最小值 N", floor_N="底板支承 N", power_W="接触功率 W", section_mm="截面裕量 mm", norm_N="接触合力 N", norm_Nm="合力矩 Nm", normal_sum_N="法向力之和 N", penetration_mm="穿入 mm",
              x_mm="X 位置 mm", y_mm="Y 位置 mm", z_mm="Z 位置 mm", yaw_deg="偏航 °",
              trim_mm="修正 mm", hold="暂停保持", released="释放", target_N="目标力 N", contacts="接触数")
CSS = """
QComboBox:disabled, QDoubleSpinBox:disabled, QLineEdit:disabled, QPlainTextEdit:disabled {
 background:#f3f6f9;color:#8c9eb0;}
QTableWidget { border:0;alternate-background-color:#f5f9fb;selection-background-color:#d8f3ef;
 selection-color:#00635f;outline:none;gridline-color:#e3edf5;}
QHeaderView::section {background:#eef4f9;color:#45607b;font-weight:600;padding:6px;border:0;}
QPlainTextEdit {border:1px solid #cfdae5;border-radius:4px;}
QSlider::groove:horizontal {height:6px;background:#dbe7ef;border-radius:3px;}
QSlider::sub-page:horizontal {background:#068677;border-radius:3px;}
QSlider::handle:horizontal {background:#068677;width:14px;border-radius:7px;margin:-4px 0;}
"""


def combo(items=()):
    box = Choose()
    box.setSizeAdjustPolicy(Choose.AdjustToMinimumContentsLengthWithIcon)
    box.setMinimumContentsLength(4)
    box.addItems(items)
    return box


def display(value):
    if value is None or value == "":
        return "—"
    if isinstance(value, bool):
        return "是" if value else "否"
    if isinstance(value, float):
        return f"{value:.6g}"
    return str(value)


class Center(QDialog):
    def __init__(self, parent):
        super().__init__(parent)
        self.setWindowTitle("装配力学  /  实验中心")
        self.setWindowModality(Qt.WindowModal)
        self.setWindowFlag(Qt.WindowMaximizeButtonHint, True)
        self.setObjectName("app")
        self.setStyleSheet(CSS)
        area = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1480, area.width()-26), min(900, area.height()-64))
        self.setMinimumSize(1050, 660)
        self.original = self.design = parent.sim.design
        self.timer = QTimer(self, interval=25)
        self.timer.timeout.connect(self.tick)
        self.worker = QProcess(self)
        self.worker.setWorkingDirectory(str(ROOT))
        self.worker.readyReadStandardOutput.connect(self.progress)
        self.worker.finished.connect(self.finished)
        self.worker.errorOccurred.connect(self.process_error)
        self.report = self.trace = self.path = None
        self.handbook = Handbook(self)
        QShortcut("F1", self, activated=self.help)
        QShortcut("Space", self, activated=self.play)
        QShortcut("R", self, activated=self.fit)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        top = panel(layout, margin=12, name="bar")
        top.addWidget(label("  实验中心", "brand"))
        top.addWidget(label("   离线开发    /    MuJoCo & 数值分析", "engine"))
        top.addStretch()
        self.presets = menu_button("示例参数", [
            ("V7 边界 · 母场景 9 / 偏差 1", lambda: self.preset("p0", "p0_edge", "d")),
            ("V2 孔柱 · 双向偏航 ±5.4°", lambda: self.preset("geometry", "v2_section", "d")),
            ("偏载压合 · 三档刚度与 8 N 力控", lambda: self.preset("scene", "press_feedback", "press"))
        ], "light")
        top.addWidget(self.presets)
        self.open_btn = button("打开记录", self.choose_file, "light")
        self.zip_btn = button("导出 ZIP", self.export, "light")
        self.folder_btn = button("结果目录", self.open_dir, "light")
        self.zip_btn.setEnabled(False)
        self.folder_btn.setEnabled(False)
        for b in (self.open_btn, self.folder_btn, self.zip_btn, button("手册  F1", self.help, "light"),
                  button("返回装配", self.close, "light")):
            top.addWidget(b)
        body = QHBoxLayout()
        body.setContentsMargins(10, 5, 10, 0)
        body.setSpacing(10)
        layout.addLayout(body, 1)
        left = panel(body, QVBoxLayout, 12)
        left.parentWidget().setFixedWidth(310)
        left.addWidget(label("实验方案", "heading"))
        self.protocol = combo()
        for key, (title, _, _) in FIELDS.items():
            self.protocol.addItem(title, key)
        left.addWidget(self.protocol)
        self.note = caption("", "pair")
        left.addWidget(self.note)
        self.area = QScrollArea()
        self.area.setFrameShape(QFrame.NoFrame)
        self.area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.area.setWidgetResizable(True)
        left.addWidget(self.area, 1)
        self.source = caption("使用编辑器中的初始装配")
        left.addWidget(self.source)
        self.reset_btn = button("恢复当前装配和默认参数", self.reset)
        left.addWidget(self.reset_btn)
        self.launch = button("运行实验", self.run, "main")
        self.cancel = button("终止", self.stop)
        self.cancel.hide()
        left.addLayout(row(self.launch, self.cancel))
        self.pages = QStackedWidget()
        body.addWidget(self.pages, 1)
        self.welcome()
        self.results()
        self.status = label("选择方案后点「运行实验」。运行期间编辑器暂停，结果按批次独立保存。", "muted")
        self.status.setContentsMargins(14, 3, 10, 8)
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.protocol.currentIndexChanged.connect(self.form)
        self.reset()

    def welcome(self):
        page = QWidget()
        self.pages.addWidget(page)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        self.headline = label("", "heading")
        info = panel(layout, QVBoxLayout, 18)
        info.addWidget(self.headline)
        info.addWidget(caption("从当前装配做机械试验，或选下方课题复现实验。每次运行保留输入、测量、指标和校验信息。"))
        grid = panel(layout, QVBoxLayout, 18, stretch=1)
        for key, (title, note, _) in FIELDS.items():
            b = button(title, lambda k=key: self.protocol.setCurrentIndex(self.protocol.findData(k)))
            b.setFixedWidth(245)
            line = row(b, caption(note, "field"))
            line.setSpacing(18)
            grid.addLayout(line)
            grid.addStretch()
        grid.addWidget(caption("论文方案使用各自的原始模型和验收规则。自建装配与 S0 轮廓可使用编辑器内的工件。", "section"))

    def results(self):
        page = QWidget()
        self.pages.addWidget(page)
        root = QVBoxLayout(page)
        root.setContentsMargins(0, 0, 0, 0)
        table_area = panel(root, QVBoxLayout, stretch=2)
        self.title = label("", "heading")
        self.count = label("", "tag")
        self.table = QTableWidget()
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setAlternatingRowColors(True)
        self.table.setShowGrid(False)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(30)
        self.table.setMinimumHeight(90)
        self.table.currentCellChanged.connect(self.select)
        line = row(self.title)
        line.addStretch()
        line.addWidget(self.count)
        table_area.addLayout(line)
        table_area.addWidget(self.table)
        self.footnote = caption("")
        self.footnote.setMinimumHeight(18)
        table_area.addWidget(self.footnote)
        self.bottom = QFrame()
        self.bottom.setObjectName("panel")
        self.bottom.setMinimumHeight(328)
        root.addWidget(self.bottom, 3)
        layout = QVBoxLayout(self.bottom)
        self.transport = QWidget()
        tools = QHBoxLayout(self.transport)
        tools.setContentsMargins(0, 0, 0, 0)
        self.channel, self.compare = combo(), combo()
        self.clock = label("", "clock")
        self.event = combo()
        for widget, stretch in [(self.clock, 0), (self.channel, 2), (label("对比"), 0), (self.compare, 2),
                                (self.event, 2), (button("取景 R", self.fit), 0)]:
            tools.addWidget(widget, stretch)
        self.event.activated.connect(self.jump)
        self.channel.currentIndexChanged.connect(self.plot)
        self.compare.currentIndexChanged.connect(self.plot)
        layout.addWidget(self.transport)
        content = QHBoxLayout()
        layout.addLayout(content, 1)
        self.view, self.chart, self.section = Replay(), Chart(), Section()
        self.view.setMinimumHeight(156)
        self.section.setMinimumHeight(160)
        self.chart.picked.connect(self.seek_time)
        content.addWidget(self.view, 4)
        content.addWidget(self.chart, 5)
        content.addWidget(self.section, 5)
        self.explain = caption("", "pair")
        content.addWidget(self.explain, 3)
        self.controls = QWidget()
        controls = QHBoxLayout(self.controls)
        controls.setContentsMargins(0, 0, 0, 0)
        self.play_btn = button("播放", self.play, "main")
        self.speed = combo(["0.1×", "0.25×", "0.5×", "1×", "2×"])
        self.speed.setCurrentIndex(1)
        self.speed.activated.connect(self.pause)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.sliderPressed.connect(self.pause)
        self.slider.valueChanged.connect(self.scrub)
        self.first = button("首触", lambda: self.locate("first_ms"))
        self.peak = button("峰值", lambda: self.locate("peak_ms"))
        for widget in (self.play_btn, self.speed, self.slider, self.first, self.peak):
            controls.addWidget(widget)
        layout.addWidget(self.controls)
        self.reading = label("", "pair")
        self.reading.setWordWrap(True)
        layout.addWidget(self.reading)

    def preset(self, key, name, scene):
        self.pause()
        try:
            params = settings(key, read(ROOT/"configs"/("assembly_"+name+".json")))
            self.design = demo(scene)
            i = len(self.design.parts)-1
            self.protocol.setCurrentIndex(self.protocol.findData(key))
            self.form(saved=dict(params=params, selected=i, varied=i))
            self.source.setText("示例装配     ·     "+self.design.parts[i].name)
            self.status.setText("已载入示例参数，点「运行实验」开始。编辑器中的设计保持原样。")
        except Exception as exc:
            self.error(exc)

    def reset(self):
        self.design = self.original
        self.source.setText("使用编辑器中的初始装配")
        self.form()

    def form(self, *args, saved=None):
        self.fields = {}
        key = self.protocol.currentData()
        title, note, rows = FIELDS[key]
        self.headline.setText("已选    /    "+title)
        self.note.setText(note)
        content = QWidget()
        form = QFormLayout(content)
        form.setContentsMargins(1, 3, 8, 3)
        form.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        form.setVerticalSpacing(7)
        if key in ("scene", "geometry"):
            names = [f"{i+1}   {p.name}" for i, p in enumerate(self.design.parts)]
            self.selected, self.varied = combo(names), combo(names)
            for field, name in ((self.selected, "selected"), (self.varied, "varied")):
                idx = saved[name] if saved else self.parent().sim.selected
                field.setCurrentIndex(min(idx, len(names)-1))
            form.addRow("测量件", self.selected)
            if key == "scene":
                form.addRow("扫描对象", self.varied)
        for item in rows:
            name, title, default = item[:3]
            v = saved["params"][name] if saved else default
            if key == "scene" and name in ("offset", "axis"):
                form.addRow(label("虚拟六维传感器" if name == "offset" else "力反馈  ·  测量伺服件", "section"))
            if len(item) > 3:
                w = combo(choices(item))
                w.setCurrentText(v)
            elif isinstance(default, str):
                w = NumericList(v, 1. if name in ("angles", "gap", "vision", "wrench") else .1,
                                name in ("polygon", "states"))
            else:
                step = {"noise": .01, "moment_noise": .001, "delay": 1., "sampling": 1., "gain": .1,
                        "gap_mm": .1, "moment_limit": .01}.get(name, .1 if type(default) is float else 1.)
                w = Number(v, step, 6 if type(default) is float else 0)
            w.setObjectName(name)
            self.fields[name] = w
            form.addRow(title, w)
        if key == "height":
            feed, height = self.fields["feed"], self.fields["height"]

            def enable_feed():
                if height.currentText()!="20":
                    feed.setCurrentIndex(0)
                feed.setEnabled(height.currentText()=="20")
            height.currentTextChanged.connect(enable_feed)
            enable_feed()
        if key in ("p0", "recovery", "geometry"):
            selector, requirements = {
                "p0": ("experiment", {"parent": "配对", "edge_id": "边界", "bias_id": "边界",
                                   "sensitive": "敏感性", "tau": "敏感性", "mu": "敏感性", "rep": "敏感性"}),
                "recovery": ("scenario", {"vision": "自定区间", "wrench": "自定区间"}),
                "geometry": ("profile", {"polygon": "自定顶点"}),
            }[key]
            fields = self.fields

            def enable_fields():
                for name, required in requirements.items():
                    fields[name].setEnabled(fields[selector].currentText() == required)
                if key == "geometry":
                    for name in ("inner_radius", "post_radius"):
                        fields[name].setEnabled(fields["bore"].currentText() == "启用")
            fields[selector].currentTextChanged.connect(enable_fields)
            if key == "geometry":
                fields["bore"].currentTextChanged.connect(enable_fields)
            enable_fields()
        if key == "predict":
            form.addRow(caption("三组预测方法\n\n持续值基线、冻结模型与在线模型。按全部、持续接触、无接触、接触转换分层。力为 N，力矩为 N·m。", "field"))
        self.area.setWidget(content)
        self.source.setVisible(key in ("scene", "geometry"))

    def params(self):
        values = {}
        for name, w in self.fields.items():
            if isinstance(w, Choose):
                value = w.currentText()
            elif isinstance(w, Number):
                value = w.value()
            else:
                value = w.text()
            values[name] = value
        return values

    def busy(self, active):
        for widget in (self.protocol, self.launch, self.area, self.reset_btn, self.open_btn, self.presets):
            widget.setEnabled(not active)
        self.cancel.setVisible(active)
        self.launch.setText("运行中…" if active else "运行实验")

    def run(self):
        self.pause()
        key = self.protocol.currentData()
        selected = self.selected.currentIndex() if key in ("scene", "geometry") else len(self.design.parts)-1
        varied = self.varied.currentIndex() if key == "scene" else selected
        try:
            self.pending = prepare(key, self.design, selected, self.params(), varied)
        except Exception as exc:
            self.error(exc)
            return
        self.busy(True)
        self.cancelled = False
        self.status.setText("正在启动独立计算进程…")
        self.worker.start(sys.executable, ["-B", "-m", "assembly_lab.studies", str(self.pending)])

    def progress(self):
        lines = bytes(self.worker.readAllStandardOutput()).decode("utf8", "replace").strip().splitlines()
        if lines:
            self.status.setText("正在运行    "+lines[-1])

    def stop(self):
        self.cancelled = True
        self.worker.terminate()

    def process_error(self, code):
        if code == QProcess.FailedToStart:
            self.busy(False)
            self.error(self.worker.errorString())

    def finished(self, code, status):
        self.busy(False)
        error = bytes(self.worker.readAllStandardError()).decode("utf8", "replace")
        if self.cancelled:
            self.status.setText("已终止。未完成的批次不参与比较。")
        elif code or status != QProcess.NormalExit:
            (self.pending/"error.log").write_text(error, encoding="utf8")
            self.error(error.strip().splitlines()[-1] if error else "计算进程意外终止")
        else:
            self.load(self.pending)

    def error(self, text):
        self.status.setText("请检查    "+str(text)[:220])

    def choose_file(self):
        self.pause()
        STORE.mkdir(exist_ok=True, parents=True)
        path = QFileDialog.getOpenFileName(self, "选择已完成实验中的 report.json", str(STORE), "实验报告 (report.json)")[0]
        if path:
            self.load(Path(path).parent)

    def open_dir(self):
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.path)))

    def export(self):
        self.pause()
        path = QFileDialog.getSaveFileName(self, "打包完整实验", self.path.name+".zip", "ZIP (*.zip)")[0]
        if path:
            try:
                files = [self.path/name for name in [*self.report["files"], "report.json"]]
                if Path(path).resolve() in [p.resolve() for p in files]:
                    raise ValueError("请另选文件名，避免覆盖实验输入")
                with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
                    for file in files:
                        z.write(file, self.path.name+"/"+file.name)
                self.status.setText("已导出    "+path)
            except Exception as exc:
                self.error(exc)

    def load(self, path):
        self.pause()
        try:
            data = load_report(path)
            spec = data["study"]
            key = spec["key"]
            if key == "sixd":
                spec["params"].setdefault("gate", "10 ms")
            spec["params"] = settings(key, spec["params"])
            design = Design.load(path/"scene.json")
            columns = COLUMNS[key].split()
            rows = data["rows"]
            self.design = design
            self.protocol.blockSignals(True)
            self.protocol.setCurrentIndex(self.protocol.findData(key))
            self.protocol.blockSignals(False)
            self.form(saved=spec)
            self.source.setText("使用所载记录的初始装配  ·  "+str(len(design.parts))+" 件")
            self.path, self.report = path, data
            self.status.setText("结果已保存    "+str(path.relative_to(ROOT) if path.is_relative_to(ROOT) else path))
            subtitle = {"height": "parent", "joint": "parent", "p0": "experiment", "paired": "task", "predict": "dataset",
                        "fasttrack": "parent", "surface": "disturbance"}.get(key)
            self.title.setText(FIELDS[key][0]+("    /    "+spec["params"][subtitle] if subtitle else ""))
            self.count.setText(f"{len(rows)} 组    ·    已完成计算")
            self.table.blockSignals(True)
            self.table.clear()
            self.table.setColumnCount(len(columns)+1)
            self.table.setRowCount(len(rows))
            self.table.setHorizontalHeaderLabels(["方案"]+[TITLES.get(k, k) for k in columns])
            header = self.table.horizontalHeader()
            header.setSectionResizeMode(QHeaderView.ResizeToContents)
            header.setStretchLastSection(True)
            for i, r in enumerate(rows):
                for j, v in enumerate([r["title"]]+[r["metrics"].get(k) for k in columns]):
                    cell = QTableWidgetItem("  "+display(v)+"  ")
                    cell.setTextAlignment(Qt.AlignVCenter | (Qt.AlignLeft if j == 0 else Qt.AlignCenter))
                    cell.setToolTip(str(v))
                    if j == 1 and columns[0] == "reason":
                        cell.setForeground(QColor(TEAL if v in ("ok", "完成", "可行") else "#bb5728"))
                    self.table.setItem(i, j, cell)
            self.chart.zoom = 1.
            self.table.setCurrentCell(0, 0)
            self.table.blockSignals(False)
            self.table.scrollToTop()
            self.bottom.setVisible(key != "predict")
            text = {
                "height": "柱高 "+spec["params"].get("height","")+" mm。槽、柱法向力仅用于事后核验。离散最差余量不覆盖连续误差。",
                "joint": "开发诊断。最差余量只覆盖离散相容组。无候选计失败。",
                "sixd": "10 ms 控制，观测延迟 1 ms。仅柱端有载时启用横向反馈。释放前后各检查 150 ms。",
                "p0": "保持、释放各 150 ms。有载按真值 > 0.2 N 计。观测由同种子重建。放宽列仅供诊断。",
                "surface": "法向力单通道，图中为真值与带延迟观测。覆盖根据原协议的 ±1 N 和横向容差判定。",
                "scene": "峰值、冲量和保护判断使用真值。法向和可揭示相互抵消的夹紧力。测点使用世界轴。",
                "paired": "各分支共用初始快照。P 无释放验收。阶段、传感器采样与到达时刻可在曲线中切换。",
                "fasttrack": "共用前 1400 ms。A / B / C 分别显示高位、接触后与复看后的决策。每条均已交叉验收。",
                "recovery": "暂停帧数按 10 ms 决策周期计。落座保持与释放后的稳定性分别判定。仅限理想输入。",
                "geometry": "按最差裕量降序。正值代表有余量，负值代表至少一个误差状态存在干涉。",
                "predict": "持续值、冻结和在线模型的单步预测误差。通道后缀 n 表示 N，nm 表示 N·m。仅限历史开发仿真。",
            }[key]
            if key == "joint":
                from .v7_joint import CASES
                i = int(spec["params"]["parent"])
                angle,radius,yaw = CASES[i//2]
                profile = "噪声与漂移" if i%2 else "干净"
                text = (f"{angle}° / {radius} mm    视觉偏航 {yaw}°    {profile}    "
                        f"相容数 {data['extra'].get('states','—')}    "+text)
            if key == "p0":
                o = data["extra"]["origin"]
                text = f'母场景 {data["extra"]["parent"]}    x {o[0]:.2f} mm    y {o[1]:.2f} mm    偏航 {np.degrees(o[3]):g}°    ·    '+text
            if key == "predict":
                results = [r["title"]+"  "+display(r["metrics"]["rmse"]) for r in rows
                           if r["metrics"]["phase"] in ("continuous_contact", "contact") and r["metrics"]["channel"] == "fz_n"]
                text += "\n持续接触 Fz RMSE / N     "+"     ·     ".join(results)
            self.footnote.setText(text)
            self.pages.setCurrentIndex(1)
            self.folder_btn.setEnabled(True)
            self.zip_btn.setEnabled(True)
            self.select(0)
        except Exception as exc:
            self.table.blockSignals(False)
            self.error(exc)

    def select(self, index, *_):
        if index < 0 or not self.report:
            return
        self.pause()
        self.trace = None
        self.view.release()
        self.view.sim = None
        self.current = self.report["rows"][index]
        key = self.report["study"]["key"]
        if key == "predict":
            return
        geo = key == "geometry"
        for widget in (self.transport, self.controls, self.chart):
            widget.setVisible(not geo)
        self.section.setVisible(geo)
        self.explain.setVisible(geo)
        self.view.setVisible(bool(self.current.get("model")))
        try:
            if geo:
                extra = self.report["extra"]
                self.section.load(extra, index)
                active = extra["angles"][index]["active"]
                self.explain.setText(f'最佳候选裕量     {extra["grid_lower_mm"]:.6f} mm\n'
                                     f'候选角区间上界  {extra["grid_upper_mm"]:.6f} mm\n\n'
                                     "紧约束    /    状态、边、误差偏航\n"+
                                     "\n".join(f'{a["state"]+1}    ·    {a["edge"]+1}    ·    {a["yaw_deg"]:.4f}°'
                                               for a in active[:6]))
                self.reading.setText("图示一处最差姿态。外形用凸包，边 0 表示理想同心孔柱。未检验倒角、路径和受力。")
                return
            with np.load(self.path/(self.current["tag"]+".npz"), allow_pickle=False) as archive:
                self.trace = {k: archive[k] for k in archive.files if k != "raw"}
            if self.current["model"]:
                self.view.load(model_for(self.path, self.report["study"], self.current["model"]), self.trace)
            previous = self.channel.currentData()
            self.channel.blockSignals(True)
            self.channel.clear()
            for name in self.current["channels"]:
                self.channel.addItem(LABELS.get(name, name), name)
            self.channel.setCurrentIndex(max(0, self.channel.findData(previous)))
            self.channel.blockSignals(False)
            old = self.compare.currentData() if self.compare.count() else None
            self.compare.blockSignals(True)
            self.compare.clear()
            self.compare.addItem("观测 / 目标", -1)
            self.compare.addItem("仅此组", -2)
            for i, r in enumerate(self.report["rows"]):
                if i != index:
                    self.compare.addItem(r["title"], i)
            self.compare.setCurrentIndex(max(0, self.compare.findData(old)))
            self.compare.blockSignals(False)
            self.event.clear()
            self.event.addItem("跳转事件", None)
            for ms, text in sorted(self.current["events"]):
                self.event.addItem(f"{ms:g} ms  {text}", ms)
            self.slider.setRange(0, len(self.trace["time_s"])-1)
            self.first.setEnabled(self.current["metrics"]["first_ms"] is not None)
            self.plot()
            self.locate("peak_ms")
        except Exception as exc:
            self.trace = None
            self.error(exc)

    def plot(self):
        if not self.trace:
            return
        name = self.channel.currentData()
        t = self.trace["time_s"]
        series = [(t, self.trace[name], "当前", TEAL)]
        i = self.compare.currentData()
        if i == -1:
            reference = "cmd_"+name
            if "obs_"+name in self.trace:
                series.append((t, self.trace["obs_"+name], "观测", AMBER))
            if reference in self.trace:
                series.append((t, self.trace[reference], "指令", BLUE))
            config = self.report["study"]
            if "target_N" in self.trace and (config["key"] == "surface" and name == "norm_N" or
                    name == "F"+config["params"].get("axis", "Z").lower()+"_N"):
                series.append((t, self.trace["target_N"], "目标", BLUE))
        elif i >= 0:
            with np.load(self.path/(self.report["rows"][i]["tag"]+".npz"), allow_pickle=False) as ref:
                if name in ref:
                    series.append((ref["time_s"], ref[name], "对比", BLUE))
        markers = [ms/1000 for ms, _ in self.current["events"] if 0 <= ms <= 1000*t[-1]]
        self.chart.set_series(series, markers)
        self.scrub(self.slider.value())

    def scrub(self, k):
        if not self.trace:
            return
        tr = self.trace
        self.chart.t = tr["time_s"][k]
        self.chart.update()
        self.clock.setText(f"{self.chart.t:7.4f} s")
        if self.current["model"]:
            self.view.seek(k)
            local = "local_" in (self.channel.currentData() or "")
            prefix = "local_" if local else ""
            f = "  ".join(f'{tr[prefix+"F"+x+"_N"][k]:.3f}' for x in "xyz")
            m = "  ".join(f'{tr[prefix+"M"+x+"_Nm"][k]:.4f}' for x in "xyz")
            text = ("局部" if local else "世界")+f"轴    F [ {f} ] N     M [ {m} ] Nm"
        else:
            text = f'弧长  {tr["arc_mm"][k]:.2f} mm     法向力  {tr["norm_N"][k]:.3f} N'
        self.reading.setText(f'{self.current["title"]}     ·     {text}     ·     Z  {tr["z_mm"][k]:.3f} mm')

    def seek_time(self, when, pause=True):
        if pause:
            self.pause()
        t = self.trace["time_s"]
        k = min(int(t.searchsorted(when)), len(t)-1)
        if k and abs(t[k-1]-when) < abs(t[k]-when):
            k -= 1
        if self.slider.value() == k:
            self.scrub(k)
        else:
            self.slider.setValue(k)

    def jump(self, index):
        ms = self.event.itemData(index)
        if ms is not None:
            self.seek_time(ms*.001)

    def locate(self, key):
        if self.trace:
            self.seek_time(self.current["metrics"][key]*.001)

    def fit(self):
        if self.view.sim:
            self.view.fit()

    def pause(self):
        self.timer.stop()
        self.play_btn.setText("播放")

    def play(self):
        if not self.trace:
            return
        if self.timer.isActive():
            self.pause()
            return
        if self.slider.value() == self.slider.maximum():
            self.slider.setValue(0)
        self.started = monotonic()
        self.initial = self.chart.t
        self.play_btn.setText("暂停")
        self.timer.start()

    def tick(self):
        target = self.initial+(monotonic()-self.started)*float(self.speed.currentText()[:-1])
        self.seek_time(target, False)
        if self.slider.value() == self.slider.maximum():
            self.pause()

    def help(self):
        self.pause()
        self.handbook.show_mode({"height":"实验中心 · 柱高与连续误差",
                                 "joint":"实验中心 · 斜向联合筛选",
                                 "sixd":"实验中心 · 六自由度探触纠偏"}.get(
                                     self.protocol.currentData(),"实验中心 · 运行与回放"))

    def done(self, result):
        if self.worker.state() != QProcess.NotRunning:
            self.status.setText("正在计算，请先点「终止」或等待完成再关闭。")
            return
        self.pause()
        self.view.release()
        self.handbook.close()
        super().done(result)
