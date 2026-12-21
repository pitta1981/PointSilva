#!/usr/bin/env python3
"""Tables and figures from bench/run-benchmark-scaling.sh.

    /Users/pitta1981/Develop/venv/bin/python3 bench/make_scaling_report.py [--out DIR]

Reads   DIR/scaling-build.csv, DIR/scaling-bench.csv   (default DIR:
        bench-data/real/Terrazzo/results) and, for the synthetic lines of the
        throughput-scaling figure, bench-data/sweep/sweep-bench.csv.
Writes  DIR/summary.md                      all tables, plus a content check
        "Claude outputs"/fig_scaling_*-latest.{png,pdf}
        "Claude outputs"/fig_throughput_scaling-latest.{png,pdf}
            (same figure as make_figures.py, with this series as the field
             markers instead of the old Piazza/Donna Lina/Catania1 set)

Aggregation, matching the paper's method:
  first frame cold = median of the evicted trials' first_frame_ms
  first frame warm = best of the trials' first_frame_warm_ms (each already a
                     best of 3)
  traversal        = mpts_per_sec of the 'budget' / 'full' pass (best of N
                     repeats, chosen by the bench itself)
Styles are those of make_figures.py so the figures sit together in the paper.
"""
import argparse
import csv
import statistics as stats
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
FIG_OUT = ROOT / "Claude outputs"
RAM_BYTES = 16 * 1024**3

plt.rcParams.update({
    "font.family": "serif", "mathtext.fontset": "cm",
    "axes.titlesize": 12, "axes.labelsize": 11, "legend.fontsize": 9.5,
    "xtick.labelsize": 9.5, "ytick.labelsize": 9.5,
})
STYLE = {
    "OOC1":    dict(color="black",   marker="o", ls="-",  label="OOC1"),
    "Potree2": dict(color="#1f77b4", marker="s", ls="--", label="Potree 2.0"),
    "Potree1": dict(color="#d4a017", marker="^", ls="-.", label="Potree 1.x"),
    "COPC":    dict(color="#c0392b", marker="D", ls=":",  label="COPC"),
}
ORDER = ["OOC1", "Potree2", "Potree1", "COPC"]
STATUS_LABEL = {"oom": "OOM", "nospace": "no disk", "timeout": "timeout", "error": "error"}


def read_csv(p):
    if not Path(p).exists():
        return []
    with open(p, newline="") as f:
        return list(csv.DictReader(f))


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


class Data:
    def __init__(self, out):
        self.build = read_csv(out / "scaling-build.csv")
        self.bench = read_csv(out / "scaling-bench.csv")
        ds = {}
        for r in self.build:
            ds[r["dataset"]] = (int(r["points"]), int(r["las_bytes"]))
        self.datasets = sorted(ds, key=lambda d: ds[d][0])
        self.points = {d: ds[d][0] for d in ds}
        self.las_bytes = {d: ds[d][1] for d in ds}

    def build_row(self, d, b):
        rows = [r for r in self.build if r["dataset"] == d and r["backend"] == b]
        return rows[-1] if rows else None

    def bench_rows(self, d, b, p):
        return [r for r in self.bench
                if r["dataset"] == d and r["backend"] == b and r["pass"] == p]

    def throughput(self, d, b, p):
        rows = self.bench_rows(d, b, p)
        return fnum(rows[-1]["mpts_per_sec"]) if rows else None

    def cold(self, d, b):
        """median (and min, max) of the evicted single-traversal trials"""
        v = [float(r["mpts_per_sec"]) for r in self.bench_rows(d, b, "cold")]
        return (stats.median(v), min(v), max(v)) if v else (None, None, None)

    def firstframe(self, d, b):
        rows = self.bench_rows(d, b, "firstframe")
        if not rows:
            return None, None
        return (stats.median(float(r["first_frame_ms"]) for r in rows),
                min(float(r["first_frame_warm_ms"]) for r in rows))


# ── summary.md ───────────────────────────────────────────────────────────
def fmt(v, spec):
    return "—" if v is None else format(v, spec)


def table(header, rows):
    out = ["| " + " | ".join(header) + " |",
           "|" + "|".join("---" if i == 0 else "---:" for i in range(len(header))) + "|"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


def cell_status(D, d, b, fn):
    """fn(d, b) only for a successful build, else the build's status."""
    br = D.build_row(d, b)
    if br is None:
        return "n/a"
    if br["status"] != "ok":
        return STATUS_LABEL.get(br["status"], br["status"])
    return fn(d, b)


def summary(D, out):
    L = []
    mt = out / "machine.txt"
    L.append("# Scaling benchmark — Terrazzo series\n")
    if mt.exists():
        L.append("```\n" + mt.read_text().strip() + "\n```\n")

    L.append("## Datasets\n")
    L.append(table(["dataset", "points", "LAS (GB)", "LAS > RAM"],
                   [[d, f"{D.points[d]:,}", f"{D.las_bytes[d]/1e9:.2f}",
                     "yes" if D.las_bytes[d] > RAM_BYTES else "no"] for d in D.datasets]))

    def per_backend(title, fn, note=""):
        L.append(f"\n## {title}\n")
        if note:
            L.append(note + "\n")
        L.append(table(["dataset"] + [STYLE[b]["label"] for b in ORDER],
                       [[d] + [cell_status(D, d, b, fn) for b in ORDER] for d in D.datasets]))

    def b_wall(d, b):
        r = D.build_row(d, b); return fmt(fnum(r["wall_ms"]) / 1000, ".1f")
    def b_rate(d, b):
        r = D.build_row(d, b); return fmt(D.points[d] / fnum(r["wall_ms"]) / 1e3, ".2f")
    def b_rss(d, b):
        r = D.build_row(d, b); return fmt(fnum(r["peak_rss_mb"]) / 1024, ".2f")
    def b_out(d, b):
        r = D.build_row(d, b); o = fnum(r["output_bytes"])
        return f"{o/1e9:.2f} ({o/D.points[d]:.1f} B/pt)"
    def b_disk(d, b):
        r = D.build_row(d, b); return fmt(fnum(r["peak_disk_mb"]) / 1024, ".1f")

    per_backend("Build time (s, wall clock)", b_wall)
    per_backend("Build rate (Mpts/s)", b_rate)
    per_backend("Peak RSS during build (GiB)", b_rss,
                "Kernel high-water mark; includes resident file-backed pages.")
    per_backend("Output size (GB, bytes/point)", b_out)
    per_backend("Peak disk footprint during build (GiB, temporaries included)", b_disk,
                "Largest drop in free space on the volume, sampled every 2 s.")
    # failure details (memory guard reason etc.) for anything not ok
    fails = [r for r in D.build if r["status"] != "ok"]
    if fails:
        L.append("\nFailed / skipped builds:\n")
        for r in fails:
            L.append(f"- {r['dataset']} / {r['backend']}: **{r['status']}** "
                     f"(peak RSS {r['peak_rss_mb']} MB, disk {r['peak_disk_mb']} MB)")

    per_backend("Traversal throughput @2e7-point budget (Mpts/s)",
                lambda d, b: fmt(D.throughput(d, b, "budget"), ".1f"))
    per_backend("Traversal throughput, whole file (Mpts/s)",
                lambda d, b: fmt(D.throughput(d, b, "full"), ".1f"),
                "Payload evicted before the pass; best of 3 repeats.")

    def drop(d, b):
        a, f = D.throughput(d, b, "budget"), D.throughput(d, b, "full")
        return fmt(a / f, ".2f") + "×" if a and f else "—"
    per_backend("Fall-off @2e7 → whole file (ratio)", drop)
    if any(r["pass"] == "cold" for r in D.bench):
        def cold_cell(d, b):
            m, lo, hi = D.cold(d, b)
            return "—" if m is None else f"{m:.1f} [{lo:.1f}–{hi:.1f}]"
        per_backend("Traversal throughput @2e7-point budget, cold (Mpts/s, median [min–max])",
                    cold_cell, "Payload evicted before each trial; one traversal per trial.")

    per_backend("First frame, cold (ms, median of 3)",
                lambda d, b: fmt(D.firstframe(d, b)[0], ".1f"))
    per_backend("First frame, warm (ms, best)",
                lambda d, b: fmt(D.firstframe(d, b)[1], ".2f"))
    per_backend("Open (ms, index only, median of first-frame trials)",
                lambda d, b: fmt(stats.median(float(r["open_ms"]) for r in D.bench_rows(d, b, "firstframe"))
                                 if D.bench_rows(d, b, "firstframe") else None, ".1f"))

    # ── reader-count sweep (pass threads-*, trial = reader count)
    thr = [r for r in D.bench if r["pass"].startswith("threads-")]
    if thr:
        counts = sorted({int(r["trial"]) for r in thr})
        for p, title in (("threads-budget", "@2e7-point budget"), ("threads-full", "whole file")):
            L.append(f"\n## Reader-count sweep, {title}, cold (Mpts/s)\n")
            rows = []
            for d in D.datasets:
                for b in ORDER:
                    vals = {int(r["trial"]): float(r["mpts_per_sec"]) for r in thr
                            if r["dataset"] == d and r["backend"] == b and r["pass"] == p}
                    if vals:
                        rows.append([f"{d} {STYLE[b]['label']}"] + [fmt(vals.get(c), ".1f") for c in counts])
            L.append(table(["dataset / backend"] + [f"{c} readers" for c in counts], rows))

    # ── content check: the whole-file pass must read every point, and every
    # backend must decode the same extent and colour.
    L.append("\n## Content check (whole-file pass)\n")
    rows = []
    for d in D.datasets:
        ok = [(b, D.bench_rows(d, b, "full")[-1]) for b in ORDER if D.bench_rows(d, b, "full")]
        if not ok:
            continue
        complete = all(int(r["points_read"]) == D.points[d] for _, r in ok)
        def spread(key):
            vals = [float(r[key]) for _, r in ok]
            return max(vals) - min(vals)
        rows.append([d, ", ".join(f"{STYLE[b]['label']}={int(r['points_read']):,}" for b, r in ok),
                     "yes" if complete else "**NO**",
                     f"{max(spread('extent_x'), spread('extent_y'), spread('extent_z')):.3f}",
                     f"{max(spread('mean_r'), spread('mean_g'), spread('mean_b')):.2f}"])
    L.append(table(["dataset", "points read", "all = N", "max extent Δ (m)", "max mean-colour Δ"], rows))
    (out / "summary.md").write_text("\n".join(L) + "\n")


# ── figures ──────────────────────────────────────────────────────────────
def save(fig, name):
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(FIG_OUT / f"{name}-latest.{ext}")
    plt.close(fig)


def plot_series(ax, D, fn, annotate_fail=True):
    """One line per backend over the datasets; failed builds marked × with a label."""
    for b in ORDER:
        st = STYLE[b]
        xs, ys = [], []
        for d in D.datasets:
            v = fn(d, b)
            if v is not None:
                xs.append(D.points[d]); ys.append(v)
        if xs:
            ax.plot(xs, ys, color=st["color"], marker=st["marker"], ls=st["ls"],
                    label=st["label"], markersize=5.5, linewidth=1.6)
        if annotate_fail:
            for d in D.datasets:
                br = D.build_row(d, b)
                if br and br["status"] != "ok":
                    y = ys[-1] if ys else ax.get_ylim()[1]
                    ax.scatter([D.points[d]], [y], marker="x", color=st["color"], s=55, zorder=6)
                    ax.annotate(STATUS_LABEL.get(br["status"], br["status"]), (D.points[d], y),
                                textcoords="offset points", xytext=(4, 4), fontsize=7.5,
                                color="0.25", style="italic")


def axes_n(ax, log_y=True):
    ax.set_xscale("log")
    if log_y:
        ax.set_yscale("log")
    ax.set_xlabel("points in cloud $N$")
    ax.grid(True, which="major", alpha=0.3)


def plot_both(ax, D, S, fn):
    """Same convention as fig_throughput_scaling: synthetic sweep S as lines
    with filled markers, field series D as open markers. fn(data, d, b)."""
    for b in ORDER:
        st = STYLE[b]
        if S is not None:
            pts = [(S.points[d], fn(S, d, b)) for d in S.datasets]
            pts = [p for p in pts if p[1] is not None]
            if pts:
                ax.plot(*zip(*pts), color=st["color"], marker=st["marker"], ls=st["ls"],
                        label=st["label"], markersize=5, linewidth=1.5)
        pts = [(D.points[d], fn(D, d, b)) for d in D.datasets]
        pts = [p for p in pts if p[1] is not None]
        if pts:
            ax.scatter(*zip(*pts), facecolors="none", edgecolors=st["color"], marker=st["marker"],
                       s=48, linewidths=1.4, zorder=5,
                       label=None if S is not None else st["label"])


def key_note(ax, S, loc=(0.97, 0.03), ha="right", va="bottom"):
    if S is not None:
        ax.text(*loc, "lines: synthetic sweep\nopen markers: field series T1\u2013T8",
                transform=ax.transAxes, ha=ha, va=va, fontsize=8.5, color="0.35", style="italic")


def ok_build(X, d, b, col, scale):
    r = X.build_row(d, b)
    return fnum(r[col]) / scale if r and r["status"] == "ok" else None


def fig_build(D, S=None):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9.4, 4.2), dpi=150)
    plot_both(a1, D, S, lambda X, d, b: ok_build(X, d, b, "wall_ms", 1000))
    axes_n(a1); a1.set_ylabel("construction time (s)"); a1.set_title("Construction time")
    plot_both(a2, D, S, lambda X, d, b: ok_build(X, d, b, "peak_rss_mb", 1024))
    a2.axhline(RAM_BYTES / 1024**3, color="0.5", lw=1, ls="--")
    axes_n(a2, log_y=False); a2.set_ylim(0, RAM_BYTES / 1024**3 * 1.12)
    a2.text(0.02, RAM_BYTES / 1024**3, "physical RAM", transform=a2.get_yaxis_transform(),
            ha="left", va="bottom", fontsize=8.5, color="0.35")
    a2.set_ylabel("peak resident memory (GiB)"); a2.set_title("Peak memory during construction")
    a1.legend(loc="upper left", frameon=False)
    key_note(a1, S)
    save(fig, "fig_scaling_build")


def fig_throughput(D, S=None):
    """Cold budgeted (field only: the sweep has no cold pass) and whole-file
    traversal; the warm budgeted series is in fig_throughput_scaling."""
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.6), dpi=150, sharey=True)
    plot_both(a1, D, None, lambda X, d, b: X.cold(d, b)[0])
    plot_both(a2, D, S, lambda X, d, b: X.throughput(d, b, "full"))
    for ax in (a1, a2):
        axes_n(ax)
    ticks = [1e8, 2e8, 4e8, 8e8]
    a1.set_xticks(ticks, [f"{int(t / 1e6)}M" for t in ticks]); a1.set_xticks([], minor=True)
    a1.set_ylabel("traversal throughput (Mpts/s)")
    a1.set_title(r"Budgeted ($2\times10^{7}$ pts), cold (field series only)")
    a2.set_title("Uncapped (whole file)")
    h, l = a2.get_legend_handles_labels()
    fig.legend(h, l, loc="lower center", ncol=4, frameon=False, bbox_to_anchor=(0.5, 0.0))
    if S is not None:
        fig.text(0.99, 0.01, "lines: synthetic sweep\nopen markers: field series T1\u2013T8",
                 ha="right", va="bottom", fontsize=8.5, color="0.35", style="italic")
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(FIG_OUT / "fig_scaling_throughput-latest.png")
    fig.savefig(FIG_OUT / "fig_scaling_throughput-latest.pdf")
    plt.close(fig)


def fig_firstframe(D, S=None):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9.4, 4.2), dpi=150, sharey=True)
    plot_both(a1, D, S, lambda X, d, b: X.firstframe(d, b)[0])
    plot_both(a2, D, S, lambda X, d, b: X.firstframe(d, b)[1])
    axes_n(a1); axes_n(a2)
    a1.set_title("cold (evicted, median of 3)"); a2.set_title("warm (best of 3)")
    a1.set_ylabel("first-frame latency (ms)")
    a2.legend(loc="center right", frameon=False)
    key_note(a2, S)
    save(fig, "fig_scaling_firstframe")


def fig_throughput_scaling(D, sweep_dir=None):
    """make_figures.py's Figure 1 with this series as the field markers.
    Synthetic lines from sweep_dir's 'budget' pass when given, else from the
    old run-benchmark-sweep.sh CSV."""
    new = read_csv(sweep_dir / "scaling-bench.csv") if sweep_dir else []
    sweep = ([r for r in new if r["pass"] == "budget"] if new
             else read_csv(ROOT / "bench-data/sweep/sweep-bench.csv"))
    fig, ax = plt.subplots(figsize=(6.2, 4.6), dpi=150)
    for b in ORDER:
        rows = sorted((r for r in sweep if r["backend"] == b), key=lambda r: int(r["points"]))
        st = STYLE[b]
        if rows:
            ax.plot([int(r["points"]) for r in rows], [float(r["mpts_per_sec"]) for r in rows],
                    color=st["color"], marker=st["marker"], ls=st["ls"], label=st["label"],
                    markersize=6, linewidth=1.6)
        pts = [(D.points[d], D.throughput(d, b, "budget")) for d in D.datasets]
        pts = [p for p in pts if p[1] is not None]
        if pts:
            ax.scatter(*zip(*pts), facecolors="none", edgecolors=st["color"],
                       marker=st["marker"], s=60, linewidths=1.5, zorder=5)
    axes_n(ax)
    ax.set_ylabel("traversal throughput (Mpts/s)")
    ax.set_title(r"Steady-state traversal throughput ($2\times10^{7}$-pt budget)")
    ax.legend(loc="center left", bbox_to_anchor=(0.0, 0.42), frameon=False)
    ax.text(0.97, 0.03, "lines: synthetic sweep\nopen markers: field series T1\u2013T8",
            transform=ax.transAxes, ha="right", va="bottom", fontsize=9, color="0.35", style="italic")
    save(fig, "fig_throughput_scaling")


def main():
    global FIG_OUT
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=ROOT / "bench-data/real/Terrazzo/results")
    ap.add_argument("--no-figures", action="store_true")
    ap.add_argument("--fig-dir", type=Path, default=FIG_OUT)
    ap.add_argument("--sweep", type=Path, default=None,
                    help="results dir of the synthetic run (lines of fig_throughput_scaling)")
    a = ap.parse_args()
    FIG_OUT = a.fig_dir
    D = Data(a.out)
    if not D.datasets:
        raise SystemExit(f"no results in {a.out}")
    summary(D, a.out)
    if not a.no_figures:
        FIG_OUT.mkdir(exist_ok=True)
        S = Data(a.sweep) if a.sweep else None
        if S is not None and not S.datasets:
            S = None
        fig_build(D, S); fig_throughput(D, S); fig_firstframe(D, S); fig_throughput_scaling(D, a.sweep)
    print(a.out / "summary.md")


if __name__ == "__main__":
    main()
