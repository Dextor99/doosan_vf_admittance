"""Build the sanitized audit after s25_yaw_ablation.py completes."""
import json
import numpy as np
from s25_compare import compare,OUT,load
import s25_tolerance_audit as t
from s25_figures import synthetic,plots
from s25_landscape import swap
from b33_freeze import verify


def publish():
    verify()
    data=dict(swap=swap(),synthetic=synthetic())
    data.update(scope="offline_relative_consistency_and_conditional_design",
                baseline="d43a905",variants=compare(),region_max_abs_error=0.,
                variants_description=["frozen v2.1","outer only","directional gradient",
                                      "outer only + directional gradient"],
                switch_span_deg=1.,profile_offsets_deg=(np.arange(-60,61)/20).tolist(),
                proxy_mm_deg=t.b.budgets()[2],frozen_replaced=False)
    m=data["variants"]
    for k,s in m.items():
        print(k,s["all_frames"],s["within_yaw"]["switches"],
              s["common"]["errors"]["dyaw_deg"]["RMS"],flush=True)
    best=min(("C1","C2","C3"),key=lambda k:m[k]["common"]["errors"]["dyaw_deg"]["RMS"])
    data["best_paired_yaw"]=best
    plots(data)
    data["design"]=t.compute(m,best)
    verify()
    (OUT/"s25_prefab_audit.json").write_text(json.dumps(data,ensure_ascii=False,
        allow_nan=False,default=lambda x:x.tolist(),indent=1)+"\n",encoding="utf8",newline="\n")
    from s25_report import render
    render(data)


if __name__=="__main__":
    publish()
