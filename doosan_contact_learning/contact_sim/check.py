"""Run with python -m contact_sim.check from the project directory."""
import json
import platform
from datetime import datetime, timezone
from pathlib import Path

import mujoco

from .geometry import check_geometry, model_xml


def main():
    xml = model_xml()
    results = check_geometry(mujoco.MjModel.from_xml_string(xml))
    passed = sum(r["passed"] for r in results)
    out = Path(__file__).resolve().parents[1] / "outputs" / "geometry"
    out /= datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    out.mkdir(parents=True)
    report = dict(scope="static_geometry_only", python=platform.python_version(),
                  mujoco=mujoco.__version__, passed=passed, total=len(results),
                  samples=results)
    (out / "model.xml").write_text(xml, encoding="utf-8")
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"{passed}/{len(results)} static poses passed. {out}")
    if passed != len(results):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
