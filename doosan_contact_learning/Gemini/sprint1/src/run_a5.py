"""S1-A5, simulation only. Fresh full run or individual stages from local checkpoints."""
import argparse

from .a5_protocol import prepare
from .a5_audit import audit
from .a5_grid import grid
from .a5_closed import closed
from .a5_evidence import assemble
from .analyze_a5 import analyze


def main():
    stages = ("prepare", "audit", "grid", "closed", "publish")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage", choices=stages)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--resume", action="store_true",
                        help="Resume same-protocol grid or closed stage from trusted local files")
    args = parser.parse_args()
    for stage in stages:
        if args.stage and args.stage != stage:
            continue
        if stage == "prepare":
            prepare(args.workers)
        elif stage == "audit":
            audit()
        elif stage == "grid":
            grid(args.workers, args.resume)
        elif stage == "closed":
            closed(args.workers, args.resume)
        else:
            assemble()
            analyze()


if __name__ == "__main__":
    main()
