"""Repeatable T21a contract examples on the three T21 debug inputs."""
from dataclasses import asdict

from tasks import task
from tasks.evaluation import Measurement, evaluate
from tasks.interfaces import FEATURES, observe, propose, screen, rank, execute
from .decision_data import sample
from .records import record_run, _write_json
from .split import CONFIG, partition


def example(row):
    data, line, sources, limits = sample(row)
    description = task.describe(row["task_id"])
    obs = observe(data["frames_json"], data["decision_step"], data["dt_s"], limits,
                  frame=data["frame"], reference_point=data["reference_point"],
                  units=data["units_json"])
    menu = propose(description, obs)
    blocked = screen(description, obs, menu)
    stop = execute(blocked, rank(blocked))
    checks = screen(description, obs, menu, "fixture_step_v1", "fixture_cal_v1")
    decision = rank(checks)
    log = execute(checks, decision)
    if stop.status != "invalid_model" or stop.references_m or log.status != "dry_run":
        raise ValueError("unexpected interface outcome")
    return dict(episode_id=row["episode_id"], source_kind=row["source_kind"],
                source_line=line, sources=sources, decision_step=data["decision_step"],
                default_exit=asdict(stop), fixture_screen=asdict(checks),
                decision=asdict(decision), execution=asdict(log))


def debug_rows(config):
    assignments, _ = partition(config)
    rows = config["episodes"]
    if (sorted(r["task_id"] for r in rows) != ["peg", "placement", "surface"]
            or any(a["split_role"] != "debug" for a in assignments)):
        raise ValueError("expected only three debug examples")
    return rows


def main():
    with record_run("task_interfaces", CONFIG) as run:
        cases = [example(row) for row in debug_rows(run.parameters)]
        _write_json(run.path/"examples.json", dict(features=FEATURES, cases=cases))
        # Independent test vectors, never labels for the historical sensor fragment.
        offline = {}
        for reason in ("", "overload"):
            trace = [Measurement(.5, .1, False), Measurement(1., .2, True, reason)]
            offline[reason or "success"] = dict(trace=[asdict(r) for r in trace],
                                                outcome=evaluate(trace))
        _write_json(run.path/"offline_fixtures.json", offline)
        run.summary.update(debug_only=True, physical_executions=0,
                           examples=len(cases), candidates=sum(
                               len(c["fixture_screen"]["checks"]) for c in cases),
                           allowed_in_fixture=sum(len(c["decision"]["scores"]) for c in cases),
                           default_exits=[c["default_exit"]["status"] for c in cases],
                           fixture_choices=[c["decision"]["choice"] for c in cases])
    print(run.path)


if __name__ == "__main__":
    main()
