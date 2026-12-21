#!/usr/bin/env python3
"""Single-panel first-frame figure: cold opening + cold first frame.

    /Users/pitta1981/Develop/venv/bin/python3 bench/make_firstframe_open_fig.py

Field series T1-T8 only, same data model and styles as
make_scaling_report.py (one line per backend). Per dataset and backend the plotted value
is the median over the evicted first-frame trials of open_ms + first_frame_ms,
i.e. the latency from opening the file to the first displayed frame.

Reads   bench-data/real/Terrazzo/results-final-p1index/  (field series)
Writes  "Claude outputs"/fig_scaling_firstframe_open-latest.{png,pdf}
"""
import argparse
import statistics as stats
from pathlib import Path

import make_scaling_report as R


def open_plus_cold(X, d, b):
    rows = X.bench_rows(d, b, "firstframe")
    if not rows:
        return None
    return stats.median(float(r["open_ms"]) + float(r["first_frame_ms"]) for r in rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--field", type=Path, default=R.ROOT / "bench-data/real/Terrazzo/results-final-p1index")
    ap.add_argument("--fig-dir", type=Path, default=R.FIG_OUT)
    a = ap.parse_args()
    R.FIG_OUT = a.fig_dir
    D = R.Data(a.field)

    fig, ax = R.plt.subplots(figsize=(6.2, 4.6), dpi=150)
    R.plot_series(ax, D, lambda d, b: open_plus_cold(D, d, b))
    R.axes_n(ax)
    # Field series only spans ~1 decade in N and ~2 in time: label plain
    # values instead of leaving a single power of ten on each axis.
    from matplotlib.ticker import FixedLocator, FixedFormatter, NullLocator
    xt = [7e7, 1e8, 2e8, 4e8, 8e8]
    ax.xaxis.set_major_locator(FixedLocator(xt))
    ax.xaxis.set_major_formatter(FixedFormatter([f"{v/1e6:.0f} M" for v in xt]))
    ax.xaxis.set_minor_locator(NullLocator())
    yt = [10, 20, 50, 100, 200, 500, 1000, 2000]
    ax.yaxis.set_major_locator(FixedLocator(yt))
    ax.yaxis.set_major_formatter(FixedFormatter([f"{v:g}" for v in yt]))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.set_ylim(10, 2500)
    ax.set_ylabel("open + cold first frame (ms)")
    ax.set_title("Time to first frame, cold (median of 3)")
    ax.legend(loc="upper left", frameon=False)
    R.save(fig, "fig_scaling_firstframe_open")


if __name__ == "__main__":
    main()
