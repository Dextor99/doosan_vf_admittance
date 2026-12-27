"""Theorem 1 diagnostics, one actual selected frame per triggered window."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def plot(groups, folder):
    keys = ("D12_level", "D12_tilt", "G1_3ms", "G2_3ms", "G3_3ms", "G4_3ms")
    labels = ["D12 level", "D12 tilt", "G1 post", "G2 D rim", "G3 mixed jig", "G4 cut rim"]
    colors = ("#076b75", "#d37233")
    fig, axes = plt.subplots(2, 2, figsize=(13.6, 9.2))
    fig.subplots_adjust(left=.099, right=.97, top=.845, bottom=.12, wspace=.35, hspace=.45)
    fig.text(.04, .944, "S1-A3    |    What a single contact wrench resolves", size=18, weight="bold")
    fig.text(.04, .898, "D12 accepted windows and A2 at 3 ms    /    last selected sample    /    nominal height with tilt allowance", size=11)
    a, b, c, d = axes.ravel()
    for ax in axes.ravel():
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="x", color="#dfe5eb", linewidth=.8)
        ax.set_axisbelow(True)
    a.set_title("Contact azimuth error vs. angular bound", loc="left", weight="bold", pad=12)
    a.plot([0, 90], [0, 90], lw=1.3, color="#354659", ls="--")
    a.axvspan(94, 106, color="#edf0f3")
    a.set(xlim=(0, 106), ylim=(-2, 92), xticks=[0, 15, 30, 45, 60, 75, 90, 100],
          xticklabels=["0", "15", "30", "45", "60", "75", "90", "N/A"],
          xlabel="Theorem 1 half-angle (deg)", ylabel="Absolute error (deg)")
    b.set_title("Windows with a finite angular bound", loc="left", weight="bold", pad=12)
    b.set(xlim=(0, 115), xticks=[0, 25, 50, 75, 100], xlabel="Share of triggered windows (%)")
    c.set_title("Signed geometric offset before direction mapping", loc="left", weight="bold", pad=12)
    c.set(xlim=(-185, 185), xticks=np.arange(-180, 181, 60), xlabel="Contact bearing minus ideal correction (deg)")
    d.set_title("Residual offset after the rim sign reversal", loc="left", weight="bold", pad=12)
    d.set(xlim=(0, 180), xticks=np.arange(0, 181, 30), xlabel="Absolute geometric offset (deg)")
    for ax in (b, c, d):
        ax.set(yticks=range(len(keys)), yticklabels=labels, ylim=(5.55, -.55))
    rng = np.random.default_rng(270213)
    for i, key in enumerate(keys):
        s = groups[key]
        n = sum(r["alpha_bound_deg"] is not None for r in s)
        b.barh(i, 100, height=.52, color="#e4eaf0")
        b.barh(i, 100*n/len(s), height=.52, color="#45679c")
        b.text(102, i, f"{n}/{len(s)}", va="center", fontsize=10)
        for multi, marker, name in ((0, "o", "Single contact"), (1, "^", "Multiple contacts")):
            part = [r for r in s if r["is_multipoint"] == multi]
            jitter = rng.uniform(-.23, .23, len(part))
            kwargs = dict(color=colors[multi], s=19, alpha=.68, marker=marker, linewidths=0)
            a.scatter([r["alpha_bound_deg"] if r["alpha_bound_deg"] is not None else 100+14*j
                       for r, j in zip(part, jitter)], [r["contact_azimuth_err_deg"] for r in part],
                      label=name if i == 0 else None, **kwargs)
            c.scatter([r["geom_offset_deg"] for r in part], i+jitter, **kwargs)
            d.scatter([abs(r["mapped_geom_deg"]) for r in part], i+jitter, **kwargs)
        d.plot(np.median([abs(r["mapped_geom_deg"]) for r in s]), i, "|",
               markersize=21, color="#192c46", markeredgewidth=2, label="Median" if not i else None)
    fig.legend(loc="lower center", ncol=3, bbox_to_anchor=(.5, .037), frameon=False)
    fig.text(.5, .02, "Dashed line: error = bound.    N/A: radius reaches the inner radial limit, so no angular guarantee.    Jitter is for display only.",
             ha="center", size=10)
    folder.mkdir(parents=True, exist_ok=True)
    fig.savefig(folder/"bearing_error_envelope.png", dpi=122)
    plt.close(fig)
