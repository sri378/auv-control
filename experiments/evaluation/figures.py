"""Render the v1 holdout summaries into PDF and 300 dpi PNG figures."""

import argparse
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import PercentFormatter

from aggregate import COMMAND_RATE, EFFORT, POST, ROOT, read_csv

PROFILES = (
    "Healthy", "FaultOnly", "HealthyActuator", "FaultActuator",
    "Hydro", "Current", "Transport", "Combined",
)
LABELS = (
    "Healthy", "Fault only", "Healthy actuator", "Fault actuator",
    "Hydrodynamics", "Current", "Transport", "Combined",
)
ARMS = ("historical", "model", "arrival", "replay", "final")
ARM_LABELS = ("Historical", "Model", "Arrival", "Replay", "Final")
COLORS = ("#525763", "#8A5808", "#B0455A", "#19747C", "#2354A5")
CONTRASTS = (
    ("arrival-model", "Arrival − model"),
    ("replay-arrival", "Replay − arrival"),
    ("final-replay", "Final − replay"),
    ("final-historical", "Final − historical"),
)
T2 = ("FaultOnly", "FaultActuator", "Combined")
LINE = "#737E8D"
GRID = "#DCE3EB"
INK = "#202B39"
BLUE = COLORS[-1]

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 9, "text.color": INK,
    "axes.labelcolor": INK, "axes.edgecolor": "#AFBAC6", "axes.titleweight": "bold",
    "axes.spines.top": False, "axes.spines.right": False,
    "xtick.color": INK, "ytick.color": INK, "grid.color": GRID,
    "grid.linewidth": .55, "pdf.fonttype": 42, "savefig.facecolor": "white",
})


def save(fig, output, stem):
    fig.savefig(output / f"{stem}.pdf", bbox_inches="tight", pad_inches=.18)
    fig.savefig(output / f"{stem}.png", bbox_inches="tight", pad_inches=.18, dpi=300)
    plt.close(fig)


def legends(labels, colors, marker="o"):
    return [Line2D([], [], color=color, marker=marker, linestyle="none", markersize=5, label=label)
            for label, color in zip(labels, colors)]


def interval(ax, mean, lower, upper, y, color, open_marker=False):
    ax.hlines(y, lower, upper, color=color, lw=1.5, zorder=2)
    ax.plot(mean, y, "o", ms=4.7, mfc="white" if open_marker else color, mec=color, zorder=3)


def profile_axis(ax):
    ax.set_yticks(range(len(PROFILES)), LABELS)
    ax.set_ylim(len(PROFILES)-.55, -.65)
    ax.grid(axis="y")
    ax.set_axisbelow(True)


def tracking_forest(data, output):
    fig, axes = plt.subplots(1, 4, figsize=(12.6, 4.7), sharey=True, sharex=True)
    lookup = {(row["Profile"], row["Contrast"]): row for row in data["paired_contrasts"]
              if row["Metric"] == POST}
    fig.suptitle("Paired post-boundary tracking differences", x=.12, ha="left", fontsize=15, weight="bold")
    for ax, (contrast, label) in zip(axes, CONTRASTS):
        profile_axis(ax)
        ax.set_title(label, fontsize=10, pad=11)
        ax.axvline(0, color=LINE, ls=":", lw=1)
        if contrast == "final-historical":
            ax.plot([.03, .03], [-.35, 1.35], color=COLORS[2], lw=1.7, solid_capstyle="round")
        for y, profile in enumerate(PROFILES):
            row = lookup[profile, contrast]
            if row["Finite"] != "0":
                control = contrast == "replay-arrival" and row["ZeroDelayPair"] == "1"
                interval(ax, *(float(row[key]) for key in ("Mean", "Lower95", "Upper95")),
                         y, LINE if control else BLUE, open_marker=control)
            if row["Finite"] != row["Planned"]:
                ax.text(.88, y-.14, f'n={row["Finite"]}', transform=ax.get_yaxis_transform(),
                        ha="right", color=COLORS[2], fontsize=7)
        ax.tick_params(axis="x", labelsize=8)
    fig.supxlabel("Mean candidate − reference position RMSE, 15–40 s (m)", y=.13, fontsize=9)
    fig.text(.12, .02, "Points and lines show paired means and 95% bootstrap intervals. Open points mark zero-delay controls. "
             "The red segment marks the +0.03 m gate.", fontsize=8)
    fig.subplots_adjust(left=.12, right=.99, bottom=.23, top=.84, wspace=.12)
    save(fig, output, "01_tracking_contrasts")


def gate_forest(data, output):
    gates = data["matched_gates"]
    fig, axes = plt.subplots(1, 3, figsize=(10.2, 3.35), sharey=True)
    keys = (POST, EFFORT + "_Ratio", COMMAND_RATE + "_Ratio")
    titles = ("Position RMSE difference (m)", "Produced squared-thrust ratio", "RMS command-rate ratio")
    fig.suptitle("Final versus historical engineering gates", x=.12, ha="left", fontsize=14, weight="bold")
    for ax, key, title in zip(axes, keys, titles):
        rows = [row for row in gates if row["Metric"] == key]
        ax.set_title(title, fontsize=9)
        ax.axvline(float(rows[0]["Limit"]), color=COLORS[2], lw=1.5, label="Acceptance limit")
        ax.axvline(0 if key == POST else 1, color=LINE, ls=":", lw=1)
        for y, row in enumerate(rows):
            color = BLUE if row["Pass"] == "1" else COLORS[2]
            if row["Finite"] != "0":
                interval(ax, *(float(row[k]) for k in ("Mean", "Lower95", "Upper95")), y, color)
            ax.text(.02, y+.24, f'{"Pass" if row["Pass"] == "1" else "Fail"}  ·  '
                    f'{row["Finite"]}/{row["Planned"]} pairs', transform=ax.get_yaxis_transform(),
                    ha="left", va="center", color=color, fontsize=7.7)
        ax.set_yticks([0, 1], ["Healthy", "Fault only"])
        ax.set_ylim(1.62, -.58)
        ax.grid(axis="y")
        ax.set_axisbelow(True)
    fig.text(.12, .03, "Points and lines show the paired means and 95% intervals. Ratios average "
             "the within-seed candidate/reference values.", fontsize=8)
    fig.subplots_adjust(left=.12, right=.98, bottom=.20, top=.77, wspace=.2)
    save(fig, output, "02_matched_gates")


def distributions(data, output):
    pairs = data["paired_seeds"]
    values = defaultdict(dict)
    metrics = (POST, "PositionErrorRMS", "NormalizedPositionNEESDistanceFromOne")
    for row in pairs:
        metric, profile, seed = (row[name] for name in ("Metric", "Profile", "Seed"))
        if metric in metrics:
            for side in ("Candidate", "Reference"):
                value = row[side + "Value"]
                if value:
                    values[metric, profile, row[side]][seed] = float(value)
    fig, axes = plt.subplots(1, 3, figsize=(11.6, 6.4), sharey=True)
    titles = ("Position tracking RMSE, 15–40 s (m)", "Navigation position RMS error (m)",
              "Normalized position NEES distance from 1")
    fig.suptitle("Within-profile tracking and navigation distributions", x=.115, ha="left",
                 fontsize=14, weight="bold")
    for ax, metric, title in zip(axes, metrics, titles):
        profile_axis(ax)
        ax.set_title(title, fontsize=9)
        for y, profile in enumerate(PROFILES):
            for index, (arm, color) in enumerate(zip(ARMS, COLORS)):
                v = list(values[metric, profile, arm].values())
                if not v:
                    continue
                at = y + (index - 2)*.135
                ax.boxplot(v, positions=[at], vert=False, widths=.095, manage_ticks=False,
                           patch_artist=True, boxprops={"facecolor": color, "edgecolor": color, "alpha": .65},
                           medianprops={"color": "white"}, whiskerprops={"color": color},
                           capprops={"color": color},
                           flierprops={"marker": "o", "markerfacecolor": color,
                                       "markeredgecolor": color, "markersize": 2})
        if metric == metrics[-1]:
            ax.set_xscale("symlog", linthresh=.02)
        elif metric == POST:
            ax.axvline(.20, color=LINE, ls=":", lw=1)
    handles = legends(ARM_LABELS, COLORS, marker="s")
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False, bbox_to_anchor=(.56, .058))
    fig.text(.115, .018, "Each box summarizes complete finite runs within one profile and arm. "
             "The dotted tracking line marks the 0.20 m mission flag.", fontsize=8)
    fig.subplots_adjust(left=.115, right=.99, bottom=.16, top=.86, wspace=.20)
    save(fig, output, "03_tracking_navigation_distributions")


def detector_events(data, output):
    event_names = (
        "HealthyAlarm", "PreOnsetLatch", "CorrectIsolation", "WrongIsolation", "MissedIsolation",
    )
    titles = ("Healthy alarm", "Fault pre-onset latch", "Correct fault isolation",
              "Wrong fault isolation", "No-latch miss")
    lookup = {(row["Profile"], row["Arm"], row["Event"]): row for row in data["event_rates"]}
    fig, axes = plt.subplots(1, len(event_names), figsize=(13.0, 5.5), sharey=True)
    fig.suptitle("First-latch detector outcomes by arm and profile", x=.105, ha="left",
                 fontsize=14, weight="bold")
    for ax, event, title in zip(axes, event_names, titles):
        profile_axis(ax)
        ax.set_title(title, fontsize=9)
        ax.set_xlim(-.025, 1.025)
        ax.set_xticks((0, .5, 1))
        ax.xaxis.set_major_formatter(PercentFormatter(1, decimals=0))
        for y, profile in enumerate(PROFILES):
            for index, (arm, color) in enumerate(zip(ARMS, COLORS)):
                row = lookup.get((profile, arm, event))
                if not row:
                    continue
                at = y + (index - 2)*.13
                if row["Unknown"] != "0":
                    ax.hlines(at, float(row["ScheduledLower"]), float(row["ScheduledUpper"]),
                              color=color, linestyle="dotted", linewidth=1.1)
                if row["Known"] != "0":
                    interval(ax, *(float(row[key]) for key in ("KnownCaseRate", "WilsonLower95", "WilsonUpper95")),
                             at, color)
    fig.legend(handles=legends(ARM_LABELS, COLORS), loc="lower center", bbox_to_anchor=(.55, .075),
               ncol=5, frameon=False)
    fig.text(.105, .025, "Points show completed-case rates. Solid lines show Wilson 95% intervals. Dotted "
             "lines show scheduled-rate bounds when outcomes are unknown.", fontsize=8)
    fig.subplots_adjust(left=.105, right=.99, bottom=.20, top=.86, wspace=.11)
    save(fig, output, "04_first_latch_outcomes")


def navigation(data, output):
    columns = ("P99Time_ms", "MaxTime_ms", "PeakBufferBytes")
    titles = ("P99 navigation latency (ms)", "Maximum navigation latency (ms)",
              "Peak logical history (MiB)")
    fig, axes = plt.subplots(1, 3, figsize=(11.9, 6.4), sharey=True)
    fig.suptitle("Shared-host navigation latency and memory", x=.115, ha="left",
                 fontsize=14, weight="bold")
    for ax, column, title in zip(axes, columns, titles):
        profile_axis(ax)
        ax.set_title(title, fontsize=9)
        values = defaultdict(list)
        for row in data["navigation_gates"]:
            if row[column]:
                value = float(row[column])
                if column == "PeakBufferBytes":
                    value /= 1024**2
                values[row["Profile"], row["Arm"]].append(value)
        for y, profile in enumerate(PROFILES):
            for index, (arm, color) in enumerate(zip(ARMS, COLORS)):
                points = values[profile, arm]
                positions = [y + (index - 2)*.135] * len(points)
                ax.scatter(points, positions, s=7, alpha=.6, color=color, linewidths=0, zorder=3)
        ax.axvline(2 if column == "PeakBufferBytes" else 10, color=COLORS[2], ls=":", lw=1.3)
        if column != "PeakBufferBytes":
            ax.set_xscale("log")
    fig.legend(handles=legends(ARM_LABELS, COLORS), loc="lower center", bbox_to_anchor=(.55, .065),
               ncol=5, frameon=False)
    fig.text(.115, .022, "Each point is one completed run. Dotted lines mark 10 ms and 2 MiB thresholds. "
             "Latency axes use logarithmic scales.", fontsize=8)
    fig.subplots_adjust(left=.115, right=.99, bottom=.16, top=.86, wspace=.15)
    save(fig, output, "05_navigation_cost")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--analysis", type=Path, default=ROOT / "results/evaluation/analysis")
    parser.add_argument("--output", type=Path, default=ROOT / "figures/evaluation")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    inputs = ("paired_contrasts", "matched_gates", "paired_seeds", "event_rates", "navigation_gates")
    data = {name: read_csv(args.analysis / f"{name}.csv") for name in inputs}
    for figure in (tracking_forest, gate_forest, distributions, detector_events, navigation):
        figure(data, args.output)


if __name__ == "__main__":
    main()
