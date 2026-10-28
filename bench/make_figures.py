#!/usr/bin/env python3
"""Regenerate the three benchmark figures from the bench-data/ CSVs.

    /Users/pitta1981/Develop/venv/bin/python3 bench/make_figures.py

Reads (all produced by the bench/ scripts, see README there):
    bench-data/sweep/sweep-bench.csv            -> fig_throughput_scaling
    bench-data/real/real-bench.csv               -> fig_throughput_scaling (field-dataset markers)
    bench-data/real/real-bench-budgets.csv       -> fig_fullscale_throughput
    bench-data/sweep/sweep-cold-firstframe.csv   -> fig_firstframe_latency
        (produced by: bench/measure-cold-firstframe.sh --trials 3
         bench-data/sweep/synth{1000000,40000000}.{ooc,copc.laz,potree1/cloud.js,potree2/metadata.json})

Writes fig_*-latest.{png,pdf} into "Claude outputs/", overwriting the
previous -latest pair each run so it always reflects the current CSVs — the
"-1", "-2", ... files alongside it are manually kept historical snapshots,
never touched by this script.

Mirrors the design of the original hand-built figures: same axes, series,
colors and markers, so a rerun after a benchmark change is a drop-in refresh.
"""
import csv
import statistics as stats
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "Claude outputs"

plt.rcParams.update({
    "font.family": "serif",
    "mathtext.fontset": "cm",
    "axes.titlesize": 13,
    "axes.labelsize": 12,
    "legend.fontsize": 10,
    "xtick.labelsize": 10,
    "ytick.labelsize": 10,
})

BACKEND_STYLE = {
    "OOC1":    dict(color="black",        marker="o", ls="-",  label="OOC1"),
    "Potree2": dict(color="#1f77b4",      marker="s", ls="--", label="Potree 2.0"),
    "Potree1": dict(color="#d4a017",      marker="^", ls="-.", label="Potree 1.x"),
    "COPC":    dict(color="#c0392b",      marker="D", ls=":",  label="COPC"),
}
BACKEND_ORDER = ["OOC1", "Potree2", "Potree1", "COPC"]


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


# ─────────────────────────────────────────────────────────────────────────
# Figure 1: throughput scaling (synthetic sweep, lines) + field datasets
#           (open markers), @ 2e7-point budget.
# ─────────────────────────────────────────────────────────────────────────
def fig_throughput_scaling():
    sweep = read_csv(ROOT / "bench-data/sweep/sweep-bench.csv")
    real = read_csv(ROOT / "bench-data/real/real-bench.csv")

    fig, ax = plt.subplots(figsize=(6.2, 4.6), dpi=150)

    for backend in BACKEND_ORDER:
        rows = [r for r in sweep if r["backend"] == backend]
        rows.sort(key=lambda r: int(r["points"]))
        if not rows:
            continue
        xs = [int(r["points"]) for r in rows]
        ys = [float(r["mpts_per_sec"]) for r in rows]
        st = BACKEND_STYLE[backend]
        ax.plot(xs, ys, color=st["color"], marker=st["marker"], ls=st["ls"],
                 label=st["label"], markersize=6, linewidth=1.6,
                 markerfacecolor=st["color"])

    for backend in BACKEND_ORDER:
        rows = [r for r in real if r["backend"] == backend]
        if not rows:
            continue
        st = BACKEND_STYLE[backend]
        xs = [int(r["points"]) for r in rows]
        ys = [float(r["mpts_per_sec"]) for r in rows]
        ax.scatter(xs, ys, facecolors="none", edgecolors=st["color"],
                   marker=st["marker"], s=70, linewidths=1.6, zorder=5)

    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("points in cloud $N$")
    ax.set_ylabel("traversal throughput (Mpts/s)")
    ax.set_title(r"Steady-state traversal throughput ($2\times10^{7}$-pt budget)")
    ax.grid(True, which="major", alpha=0.3)
    ax.legend(loc="lower left", frameon=False)
    ax.text(0.97, 0.03, "lines: synthetic sweep\nopen markers: field datasets",
            transform=ax.transAxes, ha="right", va="bottom",
            fontsize=9, color="0.35", style="italic")

    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(OUT / f"fig_throughput_scaling-latest.{ext}")
    plt.close(fig)


# ─────────────────────────────────────────────────────────────────────────
# Figure 2: full-scale throughput, @2e7 vs unbounded, Catania1 / Donna Lina.
# ─────────────────────────────────────────────────────────────────────────
def fig_fullscale_throughput():
    rows = read_csv(ROOT / "bench-data/real/real-bench-budgets.csv")

    def value(dataset, backend, budget):
        for r in rows:
            if r["dataset"] == dataset and r["backend"] == backend and r["budget"] == str(budget):
                return float(r["mpts_per_sec"])
        return None

    datasets = [("catania1", "Catania1 (1.28 B pts)"), ("donnalina", "Donna Lina (486 M pts)")]
    backends = ["OOC1", "Potree2", "Potree1", "COPC"]
    backend_labels = ["OOC1", "Potree 2.0", "Potree 1.x", "COPC"]

    fig, axes = plt.subplots(1, 2, figsize=(9.2, 4.6), dpi=150, sharey=True)
    fig.suptitle(r"Traversal throughput: $2\times10^{7}$-point budget vs. unbounded (full file)")

    width = 0.32
    for ax, (dskey, dslabel) in zip(axes, datasets):
        x = range(len(backends))
        v20 = [value(dskey, b, 20000000) for b in backends]
        vfull = [value(dskey, b, 0) for b in backends]

        for i, (b, v2, vf) in enumerate(zip(backends, v20, vfull)):
            if v2 is None:
                ax.text(i, 12, "OOM\n(import)", ha="center", va="bottom",
                        color="firebrick", fontsize=9, style="italic")
                continue
            bar1 = ax.bar(i - width / 2, v2, width, color="#8fc1e3",
                          edgecolor="black", linewidth=0.7,
                          label="@$2\\times10^{7}$" if i == 0 else None)
            bar2 = ax.bar(i + width / 2, vf, width, color="black",
                          edgecolor="black", linewidth=0.7,
                          label="full file" if i == 0 else None)
            for bar, val in ((bar1, v2), (bar2, vf)):
                ax.text(bar[0].get_x() + bar[0].get_width() / 2, val * 1.05,
                        f"{val:.0f}" if val >= 100 else f"{val:.0f}",
                        ha="center", va="bottom", fontsize=8.5)

        ax.set_xticks(list(x))
        ax.set_xticklabels(backend_labels, rotation=20, ha="right")
        ax.set_yscale("log")
        ax.set_ylim(bottom=10)
        ax.set_title(dslabel)
        ax.grid(True, which="major", axis="y", alpha=0.3)

    axes[0].set_ylabel("traversal throughput (Mpts/s)")
    axes[0].legend(loc="upper right", frameon=False)

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    for ext in ("png", "pdf"):
        fig.savefig(OUT / f"fig_fullscale_throughput-latest.{ext}")
    plt.close(fig)


# ─────────────────────────────────────────────────────────────────────────
# Figure 3: first-frame latency, cold vs warm, N=1e6 and N=4e7.
# ─────────────────────────────────────────────────────────────────────────
def fig_firstframe_latency():
    rows = read_csv(ROOT / "bench-data/sweep/sweep-cold-firstframe.csv")

    def agg(dataset, backend):
        cold = [float(r["first_frame_cold_ms"]) for r in rows
                if r["dataset"] == dataset and r["backend"] == backend]
        warm = [float(r["first_frame_warm_ms"]) for r in rows
                if r["dataset"] == dataset and r["backend"] == backend]
        return stats.median(cold), min(warm)

    datasets = [("synth1000000", "$N=10^{6}$"), ("synth40000000", "$N=4\\times10^{7}$")]
    backends = ["OOC1", "Potree2", "Potree1", "COPC"]
    backend_labels = ["OOC1", "Potree 2.0", "Potree 1.x", "COPC"]

    fig, axes = plt.subplots(1, 2, figsize=(9.2, 4.4), dpi=150, sharey=True)
    fig.suptitle("First-frame latency: cold cache vs. warm cache")

    width = 0.30
    gap = 0.21
    for ax, (dskey, dslabel) in zip(axes, datasets):
        for i, b in enumerate(backends):
            cold, warm = agg(dskey, b)
            bar1 = ax.bar(i - gap, cold, width, color="#c0392b",
                          edgecolor="black", linewidth=0.7,
                          label="cold" if i == 0 else None)
            bar2 = ax.bar(i + gap, warm, width, color="#3070b8",
                          edgecolor="black", linewidth=0.7,
                          label="warm" if i == 0 else None)
            ax.text(bar1[0].get_x() + bar1[0].get_width() / 2, cold * 1.06,
                    f"{cold:.1f}", ha="center", va="bottom", fontsize=8)
            ax.text(bar2[0].get_x() + bar2[0].get_width() / 2, warm * 1.06,
                    f"{warm:.1f}", ha="center", va="bottom", fontsize=8)

        ax.set_xticks(range(len(backends)))
        ax.set_xticklabels(backend_labels, rotation=20, ha="right")
        ax.set_yscale("log")
        ax.set_title(dslabel)
        ax.grid(True, which="major", axis="y", alpha=0.3)

    axes[0].set_ylabel("first-frame latency (ms)")
    axes[0].legend(loc="upper left", frameon=False)

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    for ext in ("png", "pdf"):
        fig.savefig(OUT / f"fig_firstframe_latency-latest.{ext}")
    plt.close(fig)


if __name__ == "__main__":
    fig_throughput_scaling()
    fig_fullscale_throughput()
    fig_firstframe_latency()
    print("done")
