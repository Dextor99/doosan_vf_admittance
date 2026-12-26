"""Inspector edits a draft. One Apply creates one undoable mechanical change."""
from copy import deepcopy

from PyQt5.QtCore import Qt, QSignalBlocker, pyqtSignal, QSize, QPointF
from PyQt5.QtGui import QPainter, QPen, QColor, QPolygonF
from PyQt5.QtWidgets import (
    QAbstractSpinBox, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QFrame, QHBoxLayout,
    QLabel, QLineEdit, QPushButton, QScrollArea, QTabWidget, QVBoxLayout, QWidget,
    QStyle, QStyleOptionSpinBox, QSizePolicy,
)

from .design import COLORS, SHAPES, MODES, MATERIALS, COLLISIONS
from .meshes import inspect_mesh
from .sketch import Sketch


class Number(QDoubleSpinBox):
    def __init__(self, value, step=1., digits=4):
        super().__init__()
        self.setDecimals(digits)
        self.setRange(-1.e7, 1.e7)
        self.setSingleStep(step)
        self.setButtonSymbols(QAbstractSpinBox.UpDownArrows)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.setAccelerated(True)
        self.setToolTip(f"直接输入，或点上下箭头增减 {step:g}。长按连续调整，Ctrl 加速")
        self.setValue(value)
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumWidth(0)
        self.setKeyboardTracking(True)

    def minimumSizeHint(self):
        return QSize(48, super().minimumSizeHint().height())

    def sizeHint(self):
        return QSize(90, super().sizeHint().height())

    def arrow_rect(self, up):
        option = QStyleOptionSpinBox()
        self.initStyleOption(option)
        part = QStyle.SC_SpinBoxUp if up else QStyle.SC_SpinBoxDown
        return self.style().subControlRect(QStyle.CC_SpinBox, option, part, self)

    def paintEvent(self, event):
        super().paintEvent(event)
        # Draw into Qt's actual click targets. This also works on themes
        # where applying the panel style hides native spin box indicators.
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        for up in (True, False):
            r = self.arrow_rect(up)
            enabled = self.isEnabled() and (self.value() < self.maximum() if up else self.value() > self.minimum())
            painter.setPen(QPen(QColor("#116f70" if enabled else "#aab8c7"), 1.7, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            center = QPointF(r.center())
            sign = 1 if up else -1
            painter.drawPolyline(QPolygonF([center+QPointF(-3.5, 1.6*sign), center+QPointF(0, -1.6*sign),
                                             center+QPointF(3.5, 1.6*sign)]))
        painter.end()

    def textFromValue(self, value):
        text = super().textFromValue(value)
        return text.rstrip("0").rstrip(self.locale().decimalPoint()) if self.decimals() else text

    def wheelEvent(self, e):
        if self.hasFocus():
            super().wheelEvent(e)
        else:
            e.ignore()


class Choose(QComboBox):
    def wheelEvent(self, e):
        e.ignore()


def caption(text, kind="muted"):
    label = QLabel(text)
    label.setObjectName(kind)
    label.setWordWrap(True)
    return label


def row(*items):
    box = QHBoxLayout()
    box.setSpacing(6)
    for item in items:
        if isinstance(item, str):
            item = QLabel(item)
        box.addWidget(item)
    return box


class Inspector(QFrame):
    apply_requested = pyqtSignal()
    dirty_changed = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setObjectName("panel")
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 11)
        self.tabs = QTabWidget()
        root.addWidget(self.tabs)
        self.pages = {}
        for key, title in (("part", "零件"), ("motion", "运动"), ("env", "环境")):
            area = QScrollArea()
            area.setWidgetResizable(True)
            area.setFrameShape(QFrame.NoFrame)
            area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
            self.pages[key] = area
            self.tabs.addTab(area, title)
        self.apply = QPushButton("应用并复位")
        self.apply.setObjectName("main")
        self.apply.clicked.connect(self.apply_requested)
        self.cancel = QPushButton("撤销编辑")
        self.cancel.clicked.connect(lambda: self.bind(self.sim))
        line = row(self.cancel, self.apply)
        line.setContentsMargins(12, 0, 12, 0)
        root.addLayout(line)
        self.dirty = False

    def bind(self, sim):
        self.sim = sim
        self.draft = deepcopy(sim.design)
        self.p = self.draft.parts[sim.selected] if sim.selected >= 0 else None
        self.tabs.setTabEnabled(0, self.p is not None)
        self.tabs.setTabEnabled(1, self.p is not None)
        if self.p and self.tabs.currentIndex() == 2 and not getattr(self, "had_part", True):
            self.tabs.setCurrentIndex(0)
        self.had_part = self.p is not None
        if self.p:
            self.part_form()
            self.motion_form()
        self.env_form()
        self.mark(False)

    def mark(self, value=True):
        self.dirty = value
        self.apply.setEnabled(value)
        self.cancel.setEnabled(value)
        self.dirty_changed.emit()

    def preview_pose(self, pos, angles):
        # The input widgets mirror the gesture without creating six edits.
        for key, vector in (("pos", pos), ("angles", angles)):
            for i, value in enumerate(vector):
                field = self.content_part.findChild(Number, key+str(i))
                with QSignalBlocker(field):
                    field.setValue(value)

    def form(self, key):
        self.area = self.pages[key]
        self.content = QWidget()
        self.layout = QFormLayout(self.content)
        self.layout.setContentsMargins(14, 8, 14, 16)
        self.layout.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        self.layout.setVerticalSpacing(8)
        self.layout.setHorizontalSpacing(7)
        self.layout.setLabelAlignment(Qt.AlignVCenter | Qt.AlignLeft)
        self.layout.setRowWrapPolicy(QFormLayout.DontWrapRows)

    def finish(self):
        old = self.area.takeWidget()
        if old:
            old.deleteLater()
        self.area.setWidget(self.content)

    def header(self, text):
        self.layout.addRow(caption(text, "section"))

    def note(self, text):
        self.layout.addRow(caption(text))

    def choice(self, title, key, options, callback=None):
        combo = Choose()
        combo.setObjectName(key)
        for k, v in options.items():
            combo.addItem(v, k)
        combo.setCurrentIndex(combo.findData(getattr(self.p, key)))
        def change():
            setattr(self.p, key, combo.currentData())
            self.mark()
            if callback:
                callback()
        combo.currentIndexChanged.connect(change)
        self.layout.addRow(title, combo)

    def field(self, title, key, step=1., target=None, index=None):
        obj = target if target is not None else self.p
        val = getattr(obj, key)
        field = Number(val if index is None else val[index], step, 6)
        field.setObjectName(key if index is None else key+str(index))
        def change(v):
            if index is None:
                setattr(obj, key, v)
            else:
                values = list(getattr(obj, key))
                values[index] = v
                setattr(obj, key, tuple(values))
            self.mark()
        field.valueChanged.connect(change)
        if title:
            self.layout.addRow(title, field)
        return field

    def triple(self, title, key, target=None):
        self.layout.addRow(caption(title, "field"))
        inputs = QHBoxLayout()
        inputs.setSpacing(4)
        for i, axis in enumerate("XYZ"):
            a = QLabel(axis)
            a.setObjectName(axis)
            inputs.addWidget(a)
            inputs.addWidget(self.field("", key, 1. if key in ("angles", "turn", "turn2") else .1, target, i), 1)
        self.layout.addRow(inputs)

    def part_form(self):
        p = self.p
        self.form("part")
        self.header(SHAPES[p.shape][0]+"  ·  几何")
        name = QLineEdit(p.name)
        name.setObjectName("part_name")
        name.setMaxLength(80)
        def rename(text):
            self.p.name = text
            self.mark()
        name.textChanged.connect(rename)
        self.layout.addRow("名称", name)
        self.choice("外观", "color", {k: k for k in COLORS})
        labels = SHAPES[p.shape][1]
        for i, text in enumerate(labels):
            self.field(text+("  / mm" if p.shape != "mesh" else ""), "size", .1, index=i)
        if p.shape == "profile":
            edit = QPushButton(f"编辑 XY 轮廓    ·    {len(p.outline)} 点")
            def change_outline():
                dialog = Sketch(self, p.outline)
                if dialog.exec_():
                    p.outline = tuple(dialog.canvas.points)
                    edit.setText(f"编辑 XY 轮廓    ·    {len(p.outline)} 点")
                    self.mark()
            edit.clicked.connect(change_outline)
            self.layout.addRow(edit)
            self.note("局部 XY 原点保持不变，厚度沿 ±Z 对称拉伸。")
        if p.shape == "mesh":
            _, tri, span, closed = inspect_mesh(p.mesh)
            self.note(" × ".join(f"{v*p.size[0]:.3g}" for v in span)+f" mm   ·   {len(tri)} 面\n"
                      + ("封闭网格惯量" if closed else "网格未闭合，惯量采用凸包"))
            self.choice("碰撞形状", "collision", COLLISIONS)
            self.note("凸包会封孔。拉伸保留平顶面的孔，忽略侧孔和变截面。")
        self.header("初始位姿  ·  世界坐标")
        self.triple("位置  / mm", "pos")
        self.triple("旋转  / °    固定轴 X → Y → Z", "angles")
        self.header("质量与表面")
        def material():
            self.p.set_material(self.p.material)
            for key in ("density", "friction", "torsion"):
                self.content_part.findChild(Number, key).setValue(getattr(self.p, key))
        self.content_part = self.content
        self.choice("材料预设", "material", {k: k for k in MATERIALS}, material)
        self.field("密度  / kg/m³", "density", 10)
        self.field("质量  / kg", "mass", .01)
        mass = self.sim.model.body_mass[self.sim.ids[self.sim.selected]]
        self.note(f"填 0 按密度计算。已应用质量 {mass:.6g} kg。")
        self.field("滑动摩擦系数", "friction", .01)
        self.field("扭转摩擦  / mm", "torsion", .01)
        self.finish()

    def motion_form(self):
        p = self.p
        self.form("motion")
        self.header("运动与约束")
        self.choice("方式", "mode", MODES, self.motion_form)
        if p.mode == "fixed":
            self.note("保持初始位姿，承受其他运动件的接触。可切换为自由体、伺服、铰链、滑轨或刚接。")
        elif p.mode == "child":
            choices = {i: f"{i+1}  {other.name[:14]}" for i, other in enumerate(self.draft.parts)
                       if i != self.sim.selected and other.mode != "child"}
            if choices:
                if p.parent not in choices:
                    p.parent = next(iter(choices))
                self.choice("父件", "parent", choices)
            self.note("按两件的初始位姿保持刚性连接。接触力按各自接触面统计。父件须为独立零件。")
        elif p.mode == "drive":
            def edit_path():
                from .trajectory import Trajectory
                editor = Trajectory(self, p)
                if editor.exec_():
                    p.trajectory = editor.result_rows
                    self.mark()
                    self.motion_form()

            def clear_path():
                p.trajectory = ()
                self.mark()
                self.motion_form()

            edit = QPushButton("编辑多段轨迹  ·  导入 / 导出 CSV")
            edit.clicked.connect(edit_path)
            self.layout.addRow(edit)
            if p.trajectory:
                self.note(f"使用轨迹表  ·  {len(p.trajectory)} 段  ·  {sum(r[0] for r in p.trajectory):g} s")
                clear = QPushButton("清除轨迹表，恢复下方两段设置")
                clear.clicked.connect(clear_path)
                self.layout.addRow(clear)
            else:
                self.note("两段平滑轨迹依次执行，结束后保持。平移和转角均为相对上一段的世界轴增量。")
                for suffix, name in (("", "第一段"), ("2", "第二段")):
                    self.header(name+"  ·  目标增量")
                    self.triple("平移  / mm", "travel"+suffix)
                    self.triple("转角  / °", "turn"+suffix)
                    self.field("时间  / s", "duration"+suffix, .05)
            self.header("定时释放")
            self.field("释放时刻  / s", "release_s", .05)
            self.note("0 表示不释放。到时撤去伺服和重力补偿，带刚接子件一起自由运动。")
            self.header("伺服与重力补偿")
            self.field("线刚度  / N/mm", "stiffness", .1)
            self.field("角刚度  / N·m/rad", "angular_k", .1)
            self.field("阻尼比", "damping", .05)
            self.note("重力自动补偿。转角走最短弧，单段不能指定多圈。刚度过大时请减小仿真步长。")
        elif p.mode == "free":
            self.header("六自由度  ·  世界坐标")
            self.triple("初速度  / mm/s", "velocity")
            self.triple("初始角速度  / °/s", "spin")
            self.triple("恒定外力  / N", "force")
            self.triple("恒定外力矩  / N·m", "torque")
            self.note("载荷施加在零件原点，重力单独计算。")
        else:
            hinge = p.mode == "hinge"
            self.triple("局部轴方向", "axis")
            if hinge:
                self.triple("局部枢轴点  / mm", "pivot")
            unit = "°" if hinge else "mm"
            self.field("下限  / "+unit, "limits", index=0)
            self.field("上限  / "+unit, "limits", index=1)
            self.field("力矩  / N·m" if hinge else "驱动力  / N", "effort", .01)
            self.field("阻尼  / N·m·s/rad" if hinge else "阻尼  / N·s/m", "drag", .01)
            self.note("轴固定在世界中，初始关节值为 0，限位应跨过 0。")
        self.finish()

    def env_form(self):
        self.form("env")
        self.header("场景  ·  MuJoCo")
        self.triple("重力加速度  / m/s²", "gravity", self.draft)
        self.field("步长  / ms", "step_ms", .05, self.draft)
        self.header("软接触")
        self.field("时间常数  / ms", "contact_ms", .1, self.draft)
        self.field("阻尼比", "ratio", .05, self.draft)
        self.note("时间常数越小，约束越硬。至少设为步长的两倍。接触使用椭圆摩擦锥，材料数值仅作初始估计。")
        self.field("摩擦阻抗比", "impratio", 1, self.draft)
        noslip = QCheckBox("追加摩擦求解  ·  5 轮")
        noslip.setChecked(self.draft.noslip)
        def change(on):
            self.draft.noslip = on
            self.mark()
        noslip.toggled.connect(change)
        self.layout.addRow(noslip)
        self.note("用于减小持续夹持时的数值滑移。对照时可取消追加求解，并把摩擦阻抗比改为 1。")
        self.header("读数约定")
        self.note("力和力矩均以世界轴表示，力矩参考点为选中件原点。网格仅供定位，无隐含地面。")
        self.finish()
