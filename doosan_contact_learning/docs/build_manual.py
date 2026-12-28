"""Render the project handbook. Each Markdown H2 starts a new A4 sheet."""
import os
from pathlib import Path
import re

if os.name != "nt":
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5.QtCore import Qt, QRect, QMarginsF
from PyQt5.QtGui import (QColor, QFont, QFontMetrics, QGuiApplication, QImage,
                         QPageLayout, QPageSize, QPainter, QPdfWriter)

DOCS = Path(__file__).resolve().parent
INK, TEAL, GREY = "#16344d", "#007d76", "#536f84"
LEFT, WIDTH = 84, 1022


def font(px, bold=False, mono=False):
    fixed, latin, chinese = ("Consolas", "Arial", "Microsoft YaHei") if os.name == "nt" else (
        "DejaVu Sans Mono", "DejaVu Sans", "Noto Sans CJK SC")
    face = QFont(fixed if mono else chinese)
    if not mono:
        face.setFamilies([latin, chinese])
    face.setPixelSize(px)
    face.setBold(bold)
    return face


def write(p, x, y, text, px=22, colour=INK, bold=False, mono=False):
    p.setFont(font(px, bold, mono))
    p.setPen(QColor(colour))
    p.drawText(x, y, text)


def render(p, page, index, total, title):
    heading, body = page.split("\n", 1)
    p.fillRect(LEFT, 65, 9, 26, QColor(TEAL))
    write(p, LEFT+24, 86, title, 19, TEAL, True)
    write(p, 901, 86, "MUJOCO    /    LAB", 19, GREY, True)
    write(p, LEFT, 168, heading, 46, INK, True)
    p.fillRect(LEFT, 1578, WIDTH, 2, QColor("#dce7ee"))
    write(p, LEFT, 1624, "doosan_contact_learning    /    docs/operation_manual.md", 17, GREY)
    write(p, 1018, 1624, f"{index:02d}  /  {total:02d}", 19, TEAL, True)
    y = 208
    for block in re.split(r"\n{2,}", body.strip()):
        if block.startswith("### "):
            write(p, LEFT, y+35, block[4:], 27, TEAL, True)
            y += 55
        elif block.startswith("!["):
            path = DOCS / re.fullmatch(r"!\[.*?\]\((.*?)\)", block)[1]
            image = QImage(str(path))
            if image.isNull():
                raise ValueError(f"Missing screenshot {path}")
            height = round(WIDTH*image.height()/image.width())
            p.drawImage(QRect(LEFT, y, WIDTH, height), image)
            y += height+14
        elif block.startswith("```"):
            lines = block.splitlines()[1:-1]
            size = 21
            while max(QFontMetrics(font(size, mono=True)).horizontalAdvance(line) for line in lines) > WIDTH-44:
                size -= 1
            if size < 17:
                raise ValueError(f"Split long commands on page {index}")
            height = 30 + len(lines)*32
            p.fillRect(LEFT, y, WIDTH, height, QColor("#112e43"))
            for j, line in enumerate(lines):
                write(p, LEFT+21, y+36+j*32, line, size,
                      "#8ce1ce" if line.startswith("#") else "#ffffff", mono=True)
            y += height+15
        elif block.startswith("|"):
            rows = [[v.strip() for v in line.strip("|").split("|")] for line in block.splitlines()]
            del rows[1]
            size = 21
            while True:
                widths = [max(QFontMetrics(font(size, i==0)).horizontalAdvance(v) for i,v in enumerate(col))+36
                          for col in zip(*rows, strict=True)]
                if sum(widths) <= WIDTH:
                    break
                size -= 1
                if size < 17:
                    raise ValueError(f"Table too wide on page {index}")
            gap = (WIDTH-sum(widths))//len(widths)
            for i, row in enumerate(rows):
                bg = "#d9f1ee" if not i else ("#f0f5f8" if i%2 else "#f9fbfc")
                p.fillRect(LEFT, y, WIDTH, 48, QColor(bg))
                x = LEFT+16
                for width, cell in zip(widths, row):
                    write(p, x, y+32, cell, size, TEAL if not i else INK, not i)
                    x += width + gap
                y += 48
            y += 14
        else:
            text = block.replace("**", "").replace("`", "")
            p.setFont(font(22))
            p.setPen(QColor(INK))
            box = QRect(LEFT, y, WIDTH, 1500)
            flags = Qt.TextWordWrap | Qt.AlignLeft | Qt.AlignTop
            bounds = p.boundingRect(box, flags, text)
            if bounds.width() > WIDTH+2:
                raise ValueError(f"Text too wide on page {index}")
            p.drawText(box, flags, text)
            y += bounds.height()+16
    print(f"{index:02d} {heading}   {y}/1570")
    if y > 1570:
        raise ValueError(f"Split long section on page {index}")


def main():
    app = QGuiApplication([])
    source = DOCS / "operation_manual.md"
    title, *pages = source.read_text(encoding="utf-8").split("\n## ")
    title = title.strip().removeprefix("# ")
    temp = source.with_suffix(".tmp.pdf")
    pdf = QPdfWriter(str(temp))
    pdf.setTitle(title)
    pdf.setResolution(144)
    pdf.setPageSize(QPageSize(QPageSize.A4))
    pdf.setPageMargins(QMarginsF(), QPageLayout.Millimeter)
    p = QPainter(pdf)
    try:
        for i, page in enumerate(pages, 1):
            if i > 1:
                pdf.newPage()
            render(p, page, i, len(pages), title)
    finally:
        p.end()
    temp.replace(source.with_suffix(".pdf"))


if __name__ == "__main__":
    main()
