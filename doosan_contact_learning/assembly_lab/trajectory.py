"""Editable world-axis servo increments with a portable CSV interchange format."""
import csv
from PyQt5.QtWidgets import (QDialog, QFileDialog, QHeaderView, QLabel, QMessageBox,
                             QPushButton, QTableWidget, QVBoxLayout)
from .design import validate_path
from .inspector import Number, row

COLUMNS = ("duration_s", "dx_mm", "dy_mm", "dz_mm", "rx_deg", "ry_deg", "rz_deg")


def parse(rows):
    result = tuple(tuple(float(x) for x in r) for r in rows if r)
    validate_path(result)
    if not result:
        raise ValueError("请添加至少一段运动")
    return result


class Trajectory(QDialog):
    def __init__(self, parent, part):
        super().__init__(parent)
        self.setWindowTitle("编辑六自由度伺服轨迹  ·  "+part.name)
        self.resize(790, 445)
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel("每行从上一段终点出发，按世界轴平移和旋转。到点速度为零，等待时只填时长。"))
        self.table = QTableWidget(0, 7)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setHorizontalHeaderLabels(["时长 s", "ΔX mm", "ΔY mm", "ΔZ mm", "ΔRx °", "ΔRy °", "ΔRz °"])
        self.fill(part.segments())
        layout.addWidget(self.table)
        self.total = QLabel()
        self.total.setObjectName("section")
        self.table.verticalHeader().setDefaultSectionSize(36)
        self.update_total()
        layout.addWidget(self.total)
        actions = row()
        layout.addLayout(actions)
        for name, callback in [("插入段", self.insert), ("删除段", self.remove), ("导入 CSV", self.read),
                               ("导出 CSV", self.write), ("取消", self.reject), ("使用此轨迹", self.commit)]:
            b = QPushButton(name)
            b.setAutoDefault(False)
            if name == "取消":
                actions.addStretch()
            if name == "使用此轨迹":
                b.setObjectName("main")
            b.clicked.connect(callback)
            actions.addWidget(b)

    def fill(self, rows):
        self.table.setRowCount(0)
        for values in rows:
            self.add(self.table.rowCount(), values)

    def add(self, i, values):
        self.table.blockSignals(True)
        self.table.insertRow(i)
        for j, x in enumerate(values):
            field = Number(x, .05 if j == 0 else (.1 if j < 4 else 1.), 8)
            if j == 0:
                field.setMinimum(0.)
            field.valueChanged.connect(self.update_total)
            self.table.setCellWidget(i, j, field)
        self.table.blockSignals(False)

    def insert(self):
        i = self.table.currentRow()+1 or self.table.rowCount()
        self.add(i, (.5, 0, 0, 0, 0, 0, 0))
        self.table.setCurrentCell(i, 0)
        self.update_total()

    def remove(self):
        self.table.removeRow(self.table.currentRow())
        self.update_total()

    def values(self):
        return parse([[self.table.cellWidget(i, j).value() for j in range(7)] for i in range(self.table.rowCount())])

    def update_total(self):
        try:
            values = self.values()
            self.total.setText(f"{len(values)} 段    ·    总时长  {sum(v[0] for v in values):g} s    ·    旋转取最短弧")
        except ValueError:
            self.total.setText("请检查时长和各列数值")

    def read(self):
        path = QFileDialog.getOpenFileName(self, "导入轨迹", "", "CSV (*.csv)")[0]
        if path:
            try:
                with open(path, encoding="utf-8-sig", newline="") as f:
                    rows = csv.reader(f)
                    if tuple(next(rows, ())) != COLUMNS:
                        raise ValueError("表头应为 "+",".join(COLUMNS))
                    self.fill(parse(rows))
                self.update_total()
            except (OSError, csv.Error, ValueError) as exc:
                QMessageBox.warning(self, "导入失败", str(exc))

    def write(self):
        path = QFileDialog.getSaveFileName(self, "导出轨迹", "trajectory.csv", "CSV (*.csv)")[0]
        if path:
            try:
                rows = self.values()
                with open(path, "w", newline="", encoding="utf-8-sig") as f:
                    writer = csv.writer(f)
                    writer.writerow(COLUMNS)
                    writer.writerows(rows)
            except (OSError, ValueError) as exc:
                QMessageBox.warning(self, "导出失败", str(exc))

    def commit(self):
        try:
            self.result_rows = self.values()
            self.accept()
        except ValueError as exc:
            QMessageBox.warning(self, "请检查轨迹", str(exc))
