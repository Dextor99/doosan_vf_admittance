"""Run A4 with all large intermediate and restart files under ignored outputs/."""
import argparse

from .a4_decisions import benchmark, plan
from .a4_probe import prepare
from .a4_rollout import run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--stage", choices=("prepare", "plan", "base", "fusion", "diagnose", "timing", "publish"))
    parser.add_argument("--resume", action="store_true", help="reuse same-protocol local rollout files")
    args = parser.parse_args()
    for stage in ("prepare", "plan", "base", "fusion", "diagnose", "timing", "publish"):
        if args.stage and args.stage != stage:
            continue
        if stage == "prepare":
            prepare(args.workers)
        elif stage == "plan":
            plan()
        elif stage in ("base", "fusion"):
            run(args.workers, stage, args.resume)
        elif stage == "diagnose":
            from .a4_diagnostics import diagnose
            diagnose(args.workers)
        elif stage == "timing":
            benchmark()
        else:
            from .analyze_a4 import publish
            publish()


if __name__ == "__main__":
    main()
