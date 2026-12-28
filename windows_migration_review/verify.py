"""Verify the exported data using only the Python standard library."""
import csv
from hashlib import sha256
import json
from pathlib import Path
from zipfile import ZipFile

root = Path(__file__).resolve().parent / "results"


def check(condition, label):
    if not condition:
        raise ValueError(label)


def rows(name):
    with (root / name).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def main():
    meta = json.loads((root / "metrics.json").read_bytes())
    check(len(meta["sha256"]) == 6, "table count")
    for name, expected in meta["sha256"].items():
        check(sha256((root / name).read_bytes()).hexdigest() == expected, name)
    raw = meta["raw_sha256"]
    keys = set()
    with ZipFile(root / "windows_final_20261228.zip") as archive:
        check(len(raw) == len(archive.namelist()) == 192, "case count")
        for name, expected in raw.items():
            data = archive.read(name)
            check(sha256(data).hexdigest() == expected, name)
            branches = json.loads(data)["branches"]
            check(len(branches) == 5, name)
            keys.update((Path(name).stem, b["method"]) for b in branches)
    check(len(keys) == 960, "case-method coverage")
    for name in ("summary.csv", "differences.csv"):
        table = rows(name)
        check(len(table) == 960 and {(r["case"], r["method"]) for r in table} == keys, name)
    differences = rows("differences.csv")
    totals = rows("totals.csv")
    check(len(totals) == 10, "totals")
    for total in totals:
        block = [r for r in differences if r["method"] == total["method"]]
        check(len(block) == int(total["n"]) == 192, total["method"])
        for field in ("physically_seated", "no_side_load_seated", "fixture_strict_ok", "load"):
            col = total["system"].lower() + "_" + field
            check(sum(r[col] == "True" for r in block) == int(total[field]), col)
    changed = {(r["case"], r["method"]) for r in differences if r["changed"]}
    repeated = rows("repeated.csv")
    check(len(changed) == len(repeated) == 19, "repeat count")
    check(changed == {(r["case"], r["method"]) for r in repeated
                      if r["trajectory_equal"] == r["all_fields_equal"] == "True"}, "repeats")
    replay = rows("replay.csv")
    check(len(replay) == 752 and all(r["tier_equal"] == r["decision_equal"] == "True"
                                     for r in replay), "frozen inputs")
    print("OK: 192 cases, 960 branches, 752 replays, 19 repeat checks")


if __name__ == "__main__":
    main()
