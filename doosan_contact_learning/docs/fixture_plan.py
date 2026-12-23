"""Check the T44 design worksheet and render the three conceptual fixture sections."""
import argparse
import csv
from decimal import Decimal
from pathlib import Path

DOCS = Path(__file__).resolve().parent
PLAN = DOCS / "fixture_measurements.csv"
ART = DOCS / "assets" / "t44.png"
CHANNELS = {
    "peg": ("clearance", "depth", "offset", "slip"),
    "surface": ("profile", "path", "normal_force", "slip"),
    "placement": ("position", "yaw", "seat_gap", "slip"),
    "all": ("clock", "wrist_force", "wrist_moment"),
}
UNITS = dict(yaw="rad", normal_force="N", wrist_force="N", wrist_moment="N·m", clock="s")


def check(rows):
    expected = {(task, key) for task, keys in CHANNELS.items() for key in keys}
    for row in rows:
        pair = row["task"], row["channel"]
        if pair not in expected or None in row or row["unit"] != UNITS.get(row["channel"], "mm"):
            raise ValueError(f"unexpected channel, duplicate or unit mismatch {pair}")
        expected.remove(pair)
        if row["verified_resolution"] != "" or not all(row[k].strip() for k in
                ("instrument", "reference", "independent_check", "missing_if")):
            raise ValueError(f"expected an unverified design with independent checks {pair}")
        interval, target = Decimal(row["design_interval"]), Decimal(row["target_resolution"])
        if not (interval.is_finite() and target.is_finite() and 0 < target*5 <= interval):
            raise ValueError(f"check the provisional resolution budget {pair}")
    if expected:
        raise ValueError(f"missing channels {sorted(expected)}")


def draw(path):
    # Match the handbook's rendering stack. All dimensions here are drawing coordinates.
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtCore import Qt, QPointF, QRectF
    from PyQt5.QtGui import QColor, QFont, QGuiApplication, QImage, QPainter, QPen, QPolygonF
    from math import atan2, cos, sin, pi

    app = QGuiApplication.instance() or QGuiApplication([])
    image = QImage(1680, 708, QImage.Format_RGB32)
    image.fill(Qt.white)
    p = QPainter(image)
    p.setRenderHint(QPainter.Antialiasing)
    ink, blue, green, red = "#193d54", "#386694", "#00766e", "#b65222"
    plate, part, white = "#d3e3ec", "#94d8cc", "#ffffff"

    def label(x, y, text, size=25, color=ink, bold=False):
        font = QFont("Noto Sans CJK SC")
        font.setPixelSize(size)
        font.setBold(bold)
        p.setFont(font)
        p.setPen(QColor(color))
        p.drawText(QRectF(x-270, y-28, 540, 56), Qt.AlignCenter, text)

    def shape(fill, line):
        p.setPen(QPen(QColor(line), 3))
        p.setBrush(QColor(fill))

    def block(x, y, w, h, fill=plate, line=ink):
        shape(fill, line)
        p.drawRect(x, y, w, h)

    def poly(points, fill, line=ink):
        shape(fill, line)
        p.drawPolygon(QPolygonF([QPointF(*v) for v in points]))

    def line(x, y, u, v, color=ink, dashed=False, arrow=False):
        p.setPen(QPen(QColor(color), 3, Qt.DashLine if dashed else Qt.SolidLine))
        p.drawLine(QPointF(x, y), QPointF(u, v))
        if arrow:
            a = atan2(v-y, u-x)
            poly([(u, v)] + [(u-15*cos(a+b), v-15*sin(a+b)) for b in (-.35, .35)], color, color)

    def panel(i, title, caption, reading):
        p.resetTransform()
        p.translate(i*560, 0)
        p.fillRect(6, 5, 548, 695, QColor("#f4f8fa"))
        p.fillRect(6, 5, 548, 80, QColor(ink))
        label(280, 43, title, 32, white, True)
        label(280, 604, caption, 27, green, True)
        label(280, 656, reading, 24)
        block(45, 121, 107, 45, white, blue)
        label(98, 142, "D435i", 24, blue, True)

    def jaws(half_width):
        for x in (280-half_width-42, 280+half_width):
            block(x, 190, 42, 82, plate)
            block(x+13, 225, 16, 16, red, red)

    panel(0, "P   /   圆销与可换孔板", "双侧视  ·  销肩与孔口", "插深、偏心、夹持相对位移")
    line(98, 166, 88, 390, blue, True, True)
    block(245, 156, 70, 320, part)
    jaws(35)
    block(218, 288, 124, 26, part)
    label(290, 123, "上端腕点", 24, green)
    line(280, 144, 280, 168, green, arrow=True)
    for flip in (1, -1):
        poly([(280+flip*x, y) for x, y in [(207, 396), (78, 396), (50, 424), (50, 540), (207, 540)]], plate)
    line(60, 396, 504, 396, blue, True)
    line(280, 319, 280, 533, green, True, True)
    label(280, 553, "+Z", 23, green)
    line(321, 476, 433, 476, red, True)
    line(413, 397, 413, 475, red, arrow=True)
    label(459, 438, "深度", 23, red)
    label(152, 462, "孔板")
    label(442, 267, "独立侧视", 24, red)
    line(493, 303, 345, 303, red, True, True)
    label(165, 368, "端面基准", 22, blue)

    panel(1, "S   /   球头与可换曲面", "独立轮廓  ·  基座测力", "弧长并集、法向误差、失触")
    line(98, 166, 128, 422, blue, True, True)
    block(256, 145, 48, 193, part)
    jaws(24)
    shape(part, ink)
    p.drawEllipse(QPointF(280, 345), 49, 49)
    points = [(x, 394+(x-280)**2/580) for x in range(68, 493, 4)]
    poly(points+[(492, 493), (68, 493)], plate)
    block(94, 493, 372, 64, "#fde6d9", red)
    label(280, 524, "独立三轴测力台", 25, red)
    line(280, 394, 280, 283, green, arrow=True)
    line(280, 394, 439, 394, green, arrow=True)
    label(186, 325, "外法向", 23, green)
    label(426, 366, "切向", 23, green)
    label(435, 262, "球心轨迹", 23, red)
    line(456, 286, 285, 344, red, True, True)
    label(280, 458, "实测轮廓", 23)
    label(280, 117, "工具腕点", 23, green)

    panel(2, "I   /   异形件与匹配槽", "独立顶视与侧视  ·  三点测高", "合法入槽、保持、释放后稳定性")
    block(128, 188, 299, 185)
    line(98, 166, 171, 240, blue, True, True)
    for radius, fill in ((81, white), (66, part)):
        poly([(280+radius*cos(a*pi/180), 281+radius*sin(a*pi/180)) for a in range(60, 301, 3)], fill)
    for x, y in ((236, 275), (287, 236), (287, 309)):
        block(x, y, 13, 13, red, red)
    line(294, 283, 385, 283, green, arrow=True)
    label(373, 255, "+X", 22, green)
    label(276, 142, "顶视 · 唯一键向", 24, red)
    label(482, 269, "D 形", 22)
    poly([(92, 444), (194, 444), (194, 512), (358, 512), (358, 444),
          (463, 444), (463, 550), (92, 550)], plate)
    block(206, 405, 140, 102, part)
    for x in (228, 304):
        block(x, 398, 13, 13, red, red)
    line(486, 404, 320, 404, red, True, True)
    label(419, 422, "侧视", 22, red)
    line(276, 421, 276, 487, green, arrow=True)
    label(151, 489, "槽底", 22)
    p.end()
    if not image.save(str(path)):
        raise OSError(path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--draw", action="store_true", help="regenerate the project-local T44 diagram")
    args = parser.parse_args()
    with PLAN.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    check(rows)
    if args.draw:
        draw(ART)
    if not ART.is_file():
        raise FileNotFoundError("regenerate the fixture figure with --draw")
    print(f"3 套工装，{len(rows)} 项设计分辨率，已实测 0 项。图见 docs/assets/{ART.name}")
