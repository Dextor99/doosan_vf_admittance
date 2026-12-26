"""Read the same local Markdown used to build the printable handbook."""

from PyQt5.QtCore import Qt, QUrl
from PyQt5.QtGui import QDesktopServices, QImage, QTextDocument
from PyQt5.QtWidgets import (
    QApplication, QComboBox, QDialog, QHBoxLayout, QPushButton, QTextBrowser, QVBoxLayout,
)

from experiments.records import ROOT


class ManualText(QTextBrowser):
    def loadResource(self, kind, url):
        if kind == QTextDocument.ImageResource:
            image = QImage(str(ROOT / "docs" / url.path()))
            if not image.isNull():
                return image.scaledToWidth(720, Qt.SmoothTransformation)
        return super().loadResource(kind, url)


class Handbook(QDialog):
    def __init__(self, parent):
        super().__init__(parent)
        self.resize(940, 800)
        self.setMinimumWidth(816)
        self.setWindowTitle("Doosan 接触仿真操作手册")
        self.setStyleSheet("QTextBrowser {background:white; border:1px solid #d1e1e8; padding:12px;}")
        self.path = ROOT / "docs" / "operation_manual.md"
        layout = QVBoxLayout(self)
        row = QHBoxLayout()
        layout.addLayout(row)
        self.sections = QComboBox()
        row.addWidget(self.sections, 1)
        self.copy = QPushButton("复制启动命令")
        self.copy.clicked.connect(self.copy_command)
        row.addWidget(self.copy)
        pdf = QPushButton("打开 PDF")
        pdf.clicked.connect(lambda: QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.path.with_suffix(".pdf")))))
        row.addWidget(pdf)
        self.text = ManualText()
        layout.addWidget(self.text)
        self.sections.currentIndexChanged.connect(self.display)

    def show_mode(self, code):
        pages = self.path.read_text(encoding="utf-8").split("\n## ")[1:]
        self.sections.blockSignals(True)
        self.sections.clear()
        selected = 0
        for i, page in enumerate(pages):
            title = page.splitlines()[0]
            if title.startswith(code):
                selected = i
            self.sections.addItem(f"{i+1:02d}    {title}", page)
        self.sections.setCurrentIndex(selected)
        self.sections.blockSignals(False)
        self.display()
        self.show()
        self.raise_()
        self.activateWindow()

    def display(self):
        page = self.sections.currentData()
        self.command = next((s for s in page.splitlines() if s.startswith(("./run_viewer.sh", "./run_assembly.sh")) and "--run" not in s and "--snapshot" not in s), "")
        self.copy.setVisible(bool(self.command))
        self.copy.setText("复制启动命令")
        self.text.setMarkdown("## " + page)
        self.text.verticalScrollBar().setValue(0)

    def copy_command(self):
        QApplication.clipboard().setText(f"cd {ROOT}\n{self.command}")
        self.copy.setText("已复制")
