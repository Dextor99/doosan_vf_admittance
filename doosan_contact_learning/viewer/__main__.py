"""Start the local workbench with .venv/bin/python -m viewer."""
import argparse
import sys
from pathlib import Path

from PyQt5.QtCore import Qt
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import QApplication

from .replay import Replay
from .window import Workbench


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, help="Completed T06 or T08 run directory")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--bore", action="store_true", help="Start T08 coaxial insertion")
    modes.add_argument("--chamfer", action="store_true", help="Start T09 chamfer inspection")
    modes.add_argument("--probe", action="store_true", help="Start in static contact mode")
    parser.add_argument("--snapshot", action="store_true", help="Save a screenshot and exit")
    parser.add_argument("--time", type=float, default=0, help="Starting time in seconds")
    args = parser.parse_args()
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    app = QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    app.setFont(QFont("Microsoft YaHei UI" if sys.platform == "win32" else "Noto Sans CJK SC", 10))
    run = Replay.load(args.run, bore=args.bore)
    view = Workbench(run)
    if args.chamfer:
        view.mode.setCurrentIndex(3)
    elif args.probe:
        view.mode.setCurrentIndex(1)
    else:
        view.seek(run.index_at(args.time))
    if args.snapshot:
        print(view.save_capture())
        view.close()
    else:
        view.show()
        sys.exit(app.exec_())


if __name__ == "__main__":
    main()
