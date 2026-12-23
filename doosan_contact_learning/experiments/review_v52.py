"""V5.2 documentary supplement. Read only T43 and T32e archives."""
from itertools import groupby
from statistics import mean
import os

from .records import ROOT, record_run
from .measurability import source
from .peg_dual import save
from .recheck import rows

CONFIG = ROOT / "configs/review_v52.json"


def pose(row, key):
    return " ".join(row.get(f"{key}_{name}", "") for name in
                    ("x_mm", "y_mm", "z_mm", "a_deg", "b_deg", "c_deg")).strip()


def event_table(trace, stop, tag):
    extended = "robot_sequence" in trace[0]
    peak = max(trace, key=lambda r: float(r["host_actual_mm"]))
    first = next((r for r in trace if float(r["host_actual_mm"]) > 0), None)
    last_new = next((r for r in reversed(trace) if r.get("repeat") == "False"), None)
    base = dict(run_id=tag, frame="TCP/base", unit="mm,deg", alignment_uncertainty="unknown")
    for r in trace:
        labels = [name for name, hit in (("first", r is trace[0]), ("first_nonzero", r is first),
                  ("max_distance", r is peak), ("last_new_sequence", r is last_new),
                  ("last_saved", r is trace[-1])) if hit]
        if r.get("transition"):
            labels.append(r["transition"])
        for label in labels:
            yield dict(base, source=stop["source"], row_id=r["row"], clock_domain="host_loop_s",
                       timestamp=r["time_s"], feedback_seq=r.get("robot_sequence"), event=label,
                       host_target=pose(r,"target"), controller_target=pose(r,"controller"),
                       actual_pose=pose(r,"actual"), stop_record=None, evidence_level="derived_from_csv",
                       missing_field="send,apply,source_time,flush" + ("" if extended else ",seq,C,hold"))
    yield dict(base, source=stop["source"]+".stop.txt", event=stop["stop_kind"],
               stop_record=stop["stop_record"], evidence_level="sidecar", clock_domain="unknown",
               missing_field="trigger_row,time,seq,poses,root_cause")


def differences(trace):
    for r in trace:
        item = {k:r[k] for k in ("row","time_s","host_actual_mm","host_actual_deg")}
        item["robot_sequence"] = r.get("robot_sequence")
        for left,right in (("target","actual"), ("target","controller"), ("controller","actual")):
            if "controller" in (left,right) and not item["robot_sequence"]:
                continue
            for a in "xyz":
                key = "_"+a+"_mm"
                item[left+"_minus_"+right+key] = float(r[left+key])-float(r[right+key])
        yield item


def plot(trace, tag, out):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT/".tmp"/"matplotlib"))
    from matplotlib.figure import Figure
    fig = Figure(figsize=(10,5), layout="constrained")
    axes = fig.subplots(3, sharex=True)
    t = [float(r["time_s"]) for r in trace]
    for ax, key, label in zip(axes, ("host","controller","actual"), ("Host target","Controller target","Feedback")):
        field = key+"_from_start_mm"
        ax.set_ylabel(label+"\nmm")
        if field in trace[0]:
            ax.step(t, [float(r[field]) for r in trace], where="post", color="#006f79")
        else:
            ax.text(.5,.5,"Not logged", transform=ax.transAxes, ha="center")
        ax.fill_between(t,0,1,where=[r.get("tracking_hold")=="1" for r in trace],
                        transform=ax.get_xaxis_transform(),color="#e89029",alpha=.22,step="post")
        ax.grid(alpha=.18)
    for r in trace:
        if r.get("repeat") in ("", "False") and "robot_sequence" in r:
            axes[-1].axvline(float(r["time_s"]), color="#606882",alpha=.22)
    axes[-1].set_xlabel("Host loop time (s)   /   send, apply and stop times unknown")
    fig.suptitle(tag+"   |   Distance from configured start   ·   gold = hold   ·   ticks = callback first seen")
    fig.savefig(out/f"{tag}.png", dpi=135)


def cards(data):
    design = {
        "peg": ("侧窗分区与独立指示", "双侧肩标插深及保持", "销肩相对两指", "孔轴向内"),
        "surface": ("球面间隙与独立反力", "轮廓弧长首次覆盖", "杆标相对两指", "切向推进，外法向反力"),
        "placement": ("独立槽边指示与双侧视", "三点座高与键向保持", "件标相对两指", "入槽为正，切边定向"),
    }
    for r in data:
        mode, endpoint, slip, axis = design[r["task"]]
        yield dict(**r, axis_plan=axis, mode_plan=mode, endpoint_plan=endpoint, slip_plan=slip,
                   peak_plan="独立动态载荷参考待验证", reset_unit="独立复位并记录装夹",
                   permission="待T45", **dict.fromkeys(("tool_id grip remount date transform sampled_s "
                   "received_s clock_map clock_residual_s cutoff_s meaningful_gap resolution "
                   "repeatability uncertainty mode_label peak_label endpoint slip reviewer owner review_date").split()))


def run():
    with record_run("review_v52", CONFIG) as rec:
        cfg = rec.parameters
        if cfg["training"] is not False or cfg["action_release"] is not False:
            raise ValueError("offline review only")
        def audit(name):
            return rows(source(cfg, "hardware_log_audit", name+".csv"))
        events, stats = [], []
        for stop in audit("hardware_log_audit"):
            tag = stop["source"].split("_")[-2]
            trace = audit("timeline_"+tag)
            events.extend(event_table(trace,stop,tag))
            save(rec.path/f"vectors_{tag}.csv",list(differences(trace)))
            plot(trace,tag,rec.path/"figures")
            samples = {"all_rows": trace}
            if "robot_sequence" in trace[0]:
                unique = [next(group) for _,group in groupby(trace,key=lambda r:r["robot_sequence"])]
                samples["first_per_sequence"] = unique
                save(rec.path/"first_per_sequence.csv",unique)
            for basis, part in samples.items():
                stats.append(dict(run_id=tag,basis=basis,n=len(part),
                                  mean_mm=mean(float(r["host_actual_mm"]) for r in part),
                                  max_mm=max(float(r["host_actual_mm"]) for r in part),
                                  max_host_dt_s=max(float(r["dt_s"]) for r in trace)))
        sheet = list(cards(rows(source(cfg,"measurability","channels.csv"))))
        if len(sheet)!=64 or len({(r["task"],r["stage"],r["channel"]) for r in sheet})!=64:
            raise ValueError("incomplete cards")
        save(rec.path/"measurement_cards.csv",sheet)
        save(rec.path/"hardware_log_audit.csv",events)
        save(rec.path/"counts.csv",stats)
        rec.summary.update(events=len(events),cards=len(sheet),training=False,action_release=False)
    return rec.path


if __name__ == "__main__":
    print(run())
