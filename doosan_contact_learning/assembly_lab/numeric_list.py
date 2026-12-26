"""Keep direct list / multiline paste while stepping the number under the caret."""
from decimal import Decimal
import re
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QTextCursor
from PyQt5.QtWidgets import (QApplication, QHBoxLayout, QLineEdit, QPlainTextEdit, QToolButton,
                             QVBoxLayout, QWidget)

TOKEN = re.compile(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][-+]?\d+)?")


class NumericList(QWidget):
    def __init__(self, value="", step=.1, multiline=False):
        super().__init__()
        self.step = Decimal(str(step))
        self.multiline = multiline
        self.input = QPlainTextEdit(value) if multiline else QLineEdit(value)
        if multiline:
            self.input.setFixedHeight(85)
        self.input.setMinimumWidth(0)
        self.input.setToolTip("点击要调整的数，再点右侧箭头。可直接输入或粘贴整组数值。")
        layout = QHBoxLayout(self)
        layout.setSpacing(2)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.input, 1)
        arrows = QVBoxLayout()
        arrows.setSpacing(0)
        layout.addLayout(arrows)
        for direction in (1, -1):
            b = QToolButton()
            b.setArrowType(Qt.UpArrow if direction == 1 else Qt.DownArrow)
            b.setFixedSize(20, 20 if multiline else 16)
            b.setFocusPolicy(Qt.NoFocus)
            b.setAutoRepeat(True)
            b.setStyleSheet("QToolButton {background:#ebf4f8;color:#116f70;border:1px solid #cfdfe8;}"
                            "QToolButton:hover {background:#c7ece6;}")
            b.setToolTip(f"调整光标所在数字 {direction*step:+g}，按住 Ctrl 使用十倍步长")
            b.clicked.connect(lambda _, d=direction: self.adjust(d))
            arrows.addWidget(b)
        if multiline:
            arrows.addStretch()

    def text(self):
        return self.input.toPlainText() if self.multiline else self.input.text()

    def adjust(self, direction):
        edit = self.input
        pos = edit.textCursor().position() if self.multiline else edit.cursorPosition()
        matches = list(TOKEN.finditer(self.text()))
        if not matches:
            return
        match = min(matches, key=lambda m: max(0, m.start()-pos, pos-m.end()))
        if len(match.group()) > 32:
            return
        value = Decimal(match.group())
        if abs(value.adjusted()) > 12:
            return
        factor = 10 if QApplication.keyboardModifiers() & Qt.ControlModifier else 1
        replacement = format((value+direction*self.step*factor).normalize(), "f")
        if self.multiline:
            cursor = edit.textCursor()
            cursor.setPosition(match.start())
            cursor.setPosition(match.end(), QTextCursor.KeepAnchor)
            cursor.insertText(replacement)
            edit.setTextCursor(cursor)
        else:
            edit.setSelection(match.start(), match.end()-match.start())
            edit.insert(replacement)
        edit.setFocus()
