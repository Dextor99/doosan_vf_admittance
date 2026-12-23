"""Post hoc sensitivity on the same parents. No new independent sample."""
from concurrent.futures import ProcessPoolExecutor
from .choice_review import SOURCE, CFG, verify, design, record_run, save, read, _sha256
from .active_probe import trial


def smaller(job):
    return trial(job,paths=("probe",),extended=True,probe_x=28e-6)


def run():
    verify(SOURCE,"probe_choice")
    original = {r["parent"]:r["prefix"] for r in read(SOURCE/"branches.csv")}
    with record_run("choice_amplitude",CFG) as rec:
        with ProcessPoolExecutor(8) as pool:
            rows = [r for batch in pool.map(smaller,[(rec.path,c) for c in design(rec.parameters)]) for r in batch]
        if any(r["prefix"]!=original[r["parent"]] for r in rows):
            raise ValueError("changed initial conditions")
        save(rec.path/"smaller.csv",rows)
        rec.summary.update(source=SOURCE.name,digest=_sha256(SOURCE/"manifest.json"),probe_x_um=28,
                           completed=sum(r["completed"] for r in rows),
                           sense_bad=sum(r["sense_bad"] for r in rows))
    print(rec.path)


if __name__=="__main__":
    run()
