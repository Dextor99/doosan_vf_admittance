"""Read the archived blind cohort and replay one PG-3T case per mode in memory."""
import csv

from Gemini.sprint1.src import s1_final_run as run


FLAGS = ("physically_seated", "no_side_load_seated", "fixture_strict_ok", "load")


def main():
    with (run.OUT / "summary.csv").open(encoding="utf-8", newline="") as stream:
        rows = [r for r in csv.DictReader(stream) if r["dataset"] == "B"]
    expected = {run.key(job) for job in run.jobs()}
    for method in ("B_fixed_probe", "PG-3T"):
        selected = [r for r in rows if r["method"] == method]
        archive = {r["case"]: r for r in selected}
        if len(selected) != 192 or set(archive) != expected:
            raise ValueError(f"{method}: incomplete or duplicate held-out cases")
        if any(r[k] not in ("True", "False") for r in selected for k in FLAGS):
            raise ValueError(f"{method}: invalid outcome flag")
        print(method, "P/N/S/overload", [sum(r[k] == "True" for r in selected) for k in FLAGS])
        if method == "PG-3T":
            reference = archive

    seen = set()
    mismatches = []
    for job in run.jobs():
        if job[0] in seen:
            continue
        seen.add(job[0])
        case = run.key(job)
        old = reference[case]
        root, noise, vision = run.setup(job)
        new = run.roll(run.clone(root), noise, vision, "PG-3T")
        new["load"] = new["peak_force_N"] > 12 or new["peak_moment_Nm"] > .5
        diff = [k for k in ("decision", *FLAGS) if str(new[k]) != old[k]]
        if diff:
            mismatches.append(case)
        print(case, "changed:", diff, "peak force delta (N):",
              new["peak_force_N"] - float(old["peak_force_N"]),
              "exact trajectory:", new["trajectory"] == old["trajectory"], flush=True)
    if mismatches:
        raise SystemExit(f"Different decisions or outcomes: {mismatches}")


if __name__ == "__main__":
    main()
