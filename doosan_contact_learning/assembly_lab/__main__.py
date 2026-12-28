"""Start the desktop editor, render a frame, or record a deterministic run."""
import argparse
import os
from pathlib import Path
import sys

from .design import DEMOS, Design, demo


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--demo", choices=DEMOS, default="grip")
    source.add_argument("--scene", type=Path)
    parser.add_argument("--time", type=float, default=0., help="Initial simulation time in s")
    parser.add_argument("--step-ms", type=float, help="Override the physics timestep in milliseconds")
    parser.add_argument("--part", type=int, help="Selected part, counting from 1")
    parser.add_argument("--snapshot", type=Path, help="Write PNG and exit")
    parser.add_argument("--csv", type=Path, help="Record selected part and exit")
    from .protocols import FIELDS
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--study", choices=FIELDS, help="Run an offline study and exit")
    actions.add_argument("--center", action="store_true", help="Open experiment center")
    actions.add_argument("--review", type=Path, help="Review a completed study folder")
    parser.add_argument("--settings", type=Path, help="Study parameters as JSON")
    parser.add_argument("--vary-part", type=int, help="Part to vary in a scene study, counting from 1")
    args = parser.parse_args()
    if args.settings and not args.study:
        parser.error("--settings 需要指定 --study")
    if args.snapshot:
        if sys.platform != "win32":
            os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        if sys.platform.startswith("linux"):
            os.environ.setdefault("MUJOCO_GL", "egl")
    from .physics import Simulation
    design = Design.load(args.scene) if args.scene else demo(args.demo)
    if args.step_ms is not None:
        design.step_ms = args.step_ms
        try:
            design.validate()
        except ValueError as exc:
            parser.error(str(exc))
    if args.part is not None and not 1 <= args.part <= len(design.parts):
        parser.error("零件序号无效")
    selected = (args.part or len(design.parts))-1

    if args.study:
        from .studies import prepare, read, execute
        varied = args.vary_part-1 if args.vary_part is not None else selected
        if args.vary_part is not None and not 0 <= varied < len(design.parts):
            parser.error("扫描零件序号无效")
        folder = prepare(args.study, design, selected, read(args.settings) if args.settings else None, varied)
        print(folder, flush=True)
        execute(folder)
        print(folder/"report.json")
        return

    def run(sim):
        if args.time < 0:
            parser.error("时间不能为负")
        sim.advance(round(args.time/sim.dt))
        if args.csv:
            args.csv.parent.mkdir(parents=True, exist_ok=True)
            sim.export(args.csv)
            print(f"{args.csv}    {len(sim.history)} samples    peak {sim.peak:.5g} N")

    if args.csv and not args.snapshot:
        run(Simulation(design, selected))
        return
    from PyQt5.QtCore import Qt
    from PyQt5.QtGui import QFont
    from PyQt5.QtWidgets import QApplication
    from .window import Workbench
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    app = QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    app.setFont(QFont("Microsoft YaHei UI" if sys.platform == "win32" else "Noto Sans CJK SC", 10))
    w = Workbench(design, args.scene.stem if args.scene else DEMOS[args.demo], args.scene)
    if args.snapshot:
        w.setAttribute(Qt.WA_DontShowOnScreen)
        w.resize(1480, 910)
    w.select(selected)
    run(w.sim)
    w.refresh()
    w.show()
    target = w
    if args.center or args.review:
        target = w.study(args.review)
        if args.snapshot:
            target.resize(1480, 900)
    if args.snapshot:
        app.processEvents()
        args.snapshot.parent.mkdir(parents=True, exist_ok=True)
        if not target.grab().save(str(args.snapshot)):
            parser.error("无法写入截图")
        print(args.snapshot)
        target.close()
        w.close()
    else:
        sys.exit(app.exec_())


if __name__ == "__main__":
    main()
