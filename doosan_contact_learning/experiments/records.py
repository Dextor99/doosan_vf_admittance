"""Record a run in a new project-local directory, including unsuccessful runs."""
from contextlib import contextmanager
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
from importlib.metadata import version
import json
from pathlib import Path
import platform
import sys
import time
import traceback
from uuid import uuid4


ROOT = Path(__file__).resolve().parents[1]
OUTPUTS = ROOT / "outputs"


def _write_json(path, obj):
    text = json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False)
    temp = path.with_suffix(".tmp")
    temp.write_text(text + "\n", encoding="utf-8")
    temp.replace(path)


def _sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _unique_keys(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f"Duplicate configuration key: {key}")
        obj[key] = value
    return obj


@dataclass
class Run:
    path: Path
    parameters: dict
    summary: dict

    def event(self, name, detail=""):
        with (self.path / "events.csv").open("a", newline="", encoding="utf-8") as stream:
            csv.writer(stream).writerow([datetime.now(timezone.utc).isoformat(), name, detail])


@contextmanager
def record_run(stage: str, config_path: Path):
    """Publish a running manifest before the experiment, then finalize on exit."""
    if not stage.isidentifier():
        raise ValueError(f"Invalid stage name: {stage!r}")
    started = datetime.now(timezone.utc)
    clock = time.monotonic()
    run_id = started.strftime("%Y%m%dT%H%M%S_%fZ_") + uuid4().hex[:12]
    out = OUTPUTS / stage / run_id
    out.mkdir(parents=True, exist_ok=False)
    run = Run(out, {}, {})
    manifest = {
        "schema_version": 1, "run_id": run_id, "stage": stage,
        "started_utc": started.isoformat(), "status": "running",
        "python": platform.python_version(), "platform": platform.platform(),
        "config_source": str(config_path), "config_snapshot": "config.json",
    }
    manifest_path = out / "manifest.json"
    _write_json(manifest_path, manifest)
    try:
        (out / "events.csv").write_text("utc,event,detail\n", encoding="utf-8")
        run.event("started", stage)
        (out / "figures").mkdir()
        (out / "notes.md").write_text(f"# {stage} · {run_id}\n", encoding="utf-8")
        sources = [ROOT / "requirements.txt"]
        for package in ("contact_sim", "experiments", "policy", "tasks"):
            sources.extend(sorted((ROOT / package).rglob("*.py")))
        sources.extend(sorted((ROOT / "configs").glob("split*.json")))
        manifest["source_sha256"] = {p.relative_to(ROOT).as_posix(): _sha256(p) for p in sources}
        manifest["dependencies"] = {
            name: version(name) for name in ("mujoco", "numpy", "matplotlib")
        }

        raw = config_path.read_bytes()
        manifest["config_sha256"] = hashlib.sha256(raw).hexdigest()
        (out / "config.json").write_bytes(raw)
        params = json.loads(raw, object_pairs_hook=_unique_keys)
        if not isinstance(params, dict):
            raise ValueError("Expected a JSON object as the experiment configuration")
        # Check for NaN and infinity before putting the inputs in a JSON manifest.
        json.dumps(params, allow_nan=False)
        run.parameters = params
        manifest["parameters"] = params
        _write_json(manifest_path, manifest)
        yield run
        _write_json(out / "summary.json", run.summary)
        manifest.update(status="completed", stop_reason="finished")
    except BaseException as exc:
        reason = f"{type(exc).__name__}: {exc}"
        manifest.update(status="failed", stop_reason=reason)
        (out / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        _write_json(out / "summary.json", {"status": "failed", "stop_reason": reason})
        print(f"Failed run saved in {out}", file=sys.stderr)
        raise
    finally:
        run.event(manifest["status"], manifest["stop_reason"])
        manifest["ended_utc"] = datetime.now(timezone.utc).isoformat()
        manifest["elapsed_s"] = time.monotonic() - clock
        manifest["artifact_sha256"] = {
            p.relative_to(out).as_posix(): _sha256(p) for p in sorted(out.rglob("*"))
            if p.is_file() and p.name not in ("manifest.json", "notes.md")
        }
        _write_json(manifest_path, manifest)
