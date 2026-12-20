"""Render the absolute matched-cohort sensitivity figures."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FixedLocator

ROOT = Path(__file__).resolve().parents[2] / "results/sensitivity"
COLORS = {"arrival": "#925e32", "replay": "#1c6690"}


def values(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def style():
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                        "axes.grid": True, "grid.alpha": .22, "figure.dpi": 150,
                        "axes.axisbelow": True, "axes.labelcolor": "#172d3a"})


def save(fig, name):
    for ext in ("pdf", "png"):
        fig.savefig(ROOT.parents[1] / "figures/sensitivity" / f"{name}.{ext}", dpi=250, bbox_inches="tight")
    plt.close(fig)


def noise_figure(rows, paired):
    conditions = ["sd0.5", "sd1.0", "sd2.0"]
    metrics = [
        ("PositionErrorRMS","Position estimation RMS (m)"),
        ("PositionRMSE_m","Position tracking RMSE (m)"),
        ("NormalizedNEES","Normalized NEES"),
        ("NEES95","Central 95% NEES coverage"),
    ]
    figure, axes = plt.subplots(2, 2, figsize=(8.4, 5.5), layout="constrained")
    for ax,(metric,label) in zip(axes.flat,metrics):
        x = [0,1,2]
        data = [[float(row[metric]) for row in rows if row["Completed"] == "1" and
                 row["Experiment"] == "A" and float(row["NoiseSD"]) == sd]
                for sd in (.5,1,2)]
        ax.boxplot(data,positions=x,widths=.33,showfliers=False,medianprops={"color":"#102b42"},
                   boxprops={"color":COLORS["replay"]},whiskerprops={"color":COLORS["replay"]},
                   capprops={"color":COLORS["replay"]})
        for i,group in enumerate(data):
            for j,value in enumerate(group):
                ax.plot(i+(j%5-2)*.024,value,"o",ms=2.2,color=COLORS["replay"],alpha=.58)
        ax.set_xticks(x,["0.5×","1×","2×"])
        ax.set_ylabel(label)
        if metric in ("NormalizedNEES","NEES95"):
            ax.axhline(1 if metric=="NormalizedNEES" else .95,color="#7e6d48",ls="--",lw=.9)
        intervals = {r["Contrast"]: r for r in paired if r["Experiment"] == "A" and r["Metric"] == metric}
        parts = []
        for condition in (conditions[0],conditions[2]):
            r = intervals[f"{condition}-sd1.0"]
            if r["Mean"]:
                parts.append(f"{condition[2:]}×: {float(r['Mean']):+.3f} [{float(r['Lower95']):+.3f}, {float(r['Upper95']):+.3f}]")
        ax.set_title("Δ vs nominal  "+ "  •  ".join(parts),fontsize=7.8,loc="left")
    figure.suptitle("Actual white-noise standard deviation with fixed ESKF assumptions",fontweight="bold")
    save(figure,"noise_sensitivity")


def delay_figure(absolute):
    delays = [0,300,600,700,800,1000,1500]
    metrics = [("PositionErrorRMS","Position estimation RMS (m)"),
               ("PositionRMSE_m","Position tracking RMSE (m)"),
               ("USBLAccepted","USBL updates accepted per run"),
               ("P99Time_ms","Navigation P99 (ms)")]
    figure, axes = plt.subplots(2,2,figsize=(8.4,5.3),layout="constrained")
    stats = {(r["Condition"],r["Metric"]):r for r in absolute if r["Experiment"]=="B"}
    for ax,(metric,label) in zip(axes.flat,metrics):
        for mode in ("arrival","replay"):
            rows = [stats[f"{d:04d}_{mode}",metric] for d in delays]
            values = lambda key: [float(r[key]) if r[key] else float("nan") for r in rows]
            ax.fill_between(delays,values("Min"),values("Max"),alpha=.10,color=COLORS[mode],linewidth=0)
            ax.plot(delays,values("Mean"),label=mode,marker="o" if mode=="arrival" else "s",lw=1.6,
                    mfc="white" if mode=="arrival" else COLORS[mode],ms=4,
                    ls="--" if mode=="arrival" else "-",color=COLORS[mode])
        ax.axvline(700,color="#5a6870",lw=.9,ls=":",label="700 ms age limit")
        if metric == "P99Time_ms":
            ax.axhline(10,color="#9b4447",lw=.8,ls=":")
        ax.xaxis.set_major_locator(FixedLocator(delays))
        ax.tick_params(axis="x",labelrotation=28)
        ax.set_ylabel(label)
        ax.set_xlabel("USBL acquisition-to-delivery age (ms)")
    axes[0,0].legend(loc="best",frameon=False,fontsize=7.5)
    figure.suptitle("USBL-only delay with shared admission and fixed history",fontweight="bold")
    save(figure,"delay_sensitivity")


if __name__ == "__main__":
    style()
    noise_figure(values(ROOT/"runs.csv"),values(ROOT/"paired_summary.csv"))
    delay_figure(values(ROOT/"absolute.csv"))
