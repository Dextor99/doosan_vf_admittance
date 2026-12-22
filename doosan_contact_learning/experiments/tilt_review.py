"""Verify contact geometry, force/moment transport and matched comparisons from T32b."""
import numpy as np

from .tilt import compare
from .peg_dual import save
from .recheck import archive,rows
from .records import ROOT,record_run
from contact_sim.fixture import PEG_HALF_LENGTH_M

CONFIG = ROOT/"configs"/"tilt_review.json"


def audit(src,cfg):
    data = []
    for row in rows(src/"loads.csv"):
        with np.load(src/row["trace"]) as record:
            trace = record["trace"]
        r = {k:float(v) for k,v in row.items() if k not in ("phase","trace","replay")}
        r["phase"] = row["phase"]
        angle = np.deg2rad(r["angle_deg"])
        arm = PEG_HALF_LENGTH_M*np.array([np.sin(angle),0.,np.cos(angle)])
        np.testing.assert_allclose(trace[:,15]-trace[:,16],2*arm[0],atol=1e-14)
        np.testing.assert_allclose(trace[:,7:10]+np.cross(arm,trace[:,4:7]),trace[:,10:13],atol=1e-14)
        tail = trace[-round(cfg["window_s"]/r["dt_s"]):]
        mean = tail.mean(axis=0)
        expected = [*mean[4:7],mean[8],mean[11],-mean[8]/mean[4],-mean[11]/mean[4],trace[:,14].max()]
        keys = ("fx_n","fy_n","fz_n","my_nm","center_my_nm","arm_m","center_arm_m","penetration_m")
        np.testing.assert_allclose(expected,[r[k] for k in keys],atol=1e-14)
        data.append(r)
    pairs = compare(data,cfg)
    if len(pairs)!=288 or len(data)!=288:
        raise ValueError("incomplete geometry grid")
    return data,pairs


def run():
    with record_run("tilt_review",CONFIG) as rec:
        src = ROOT/"outputs"/"tilt"/rec.parameters["source"]
        cfg = archive(src,rec.parameters["source_hash"],"tilt")["parameters"]
        data,pairs = audit(src,cfg)
        report = []
        for tc in cfg["contact_times_s"]:
            records = [r for r in data if r["contact_time_s"]==tc]
            for a,b in ((-2,2),(-2,0),(2,0)):
                part = [r for r in pairs if (r["a_deg"],r["b_deg"],r["contact_time_s"])==(a,b,tc)]
                matched = [r for r in part if r["matched"]]
                stats = dict(contact_time_s=tc,a_deg=a,b_deg=b,total=len(part),matched=len(matched),
                             peak_penetration_m=max(r["penetration_m"] for r in records),
                             above_55um=sum(r["penetration_m"]>55e-6 for r in records))
                for k in ("delta_arm_m","delta_center_arm_m","delta_my_nm","force_diff_n","axial_diff_n"):
                    if matched:
                        values = [abs(r[k]) for r in matched]
                        stats.update({k+"_min":min(values),k+"_median":float(np.median(values)),k+"_max":max(values)})
                report.append(stats)
        save(rec.path/"sensitivity.csv",report)
        rec.summary.update(traces=len(data),matched=sum(r["matched"] for r in pairs),
                           rotation_dof=0,action_release=False,training=False)
    return rec.path


if __name__=="__main__":
    print(run())
