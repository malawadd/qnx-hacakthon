"""Plot the signed source run and verify its sampled range against the independent grade."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("samples", type=Path)
    cli.add_argument("common_grade", type=Path)
    cli.add_argument("output", type=Path)
    args = cli.parse_args()
    rows = json.loads(args.samples.read_bytes())
    grade = json.loads(args.common_grade.read_bytes())
    time = np.array([r["time_s"] for r in rows])
    actual = np.array([r["applied_max_c"] for r in rows])
    published = np.array([r["published_max_c"] for r in rows])
    corrected = np.array([r["elapsed_max_c"] for r in rows])
    if (len(time) < 590 or time[-1] < 59.8 or not np.all(np.diff(time) > 0)
            or abs(actual.max() - grade["delivered_effort_thermal_model_peak_c"]) > .02):
        raise ValueError("Plot samples do not agree with the complete source course")
    crossing = next(r["time_s"] for r in rows if r["applied_max_c"] > 35.)
    ink, teal, red = "#21393d", "#006e68", "#a14b2b"
    plt.rcParams.update({"font.family":"DejaVu Sans", "font.size":10,
                         "axes.labelcolor":ink, "xtick.color":ink, "ytick.color":ink})
    fig, (main_ax, detail) = plt.subplots(1, 2, figsize=(11.1, 3.55),
                                        gridspec_kw={"width_ratios":[2.05, 1]})
    for ax in (main_ax, detail):
        ax.grid(axis="y", color="#dce4df", linewidth=.8)
        ax.spines[["top","right","left"]].set_visible(False)
        ax.spines["bottom"].set_color("#c1ccc9")
        ax.tick_params(length=0, pad=5)
        ax.set_xlim(0, 60)
        ax.set_xlabel("Simulated time (s)")
        ax.set_xticks([0, 15, 30, 45, 60])
    main_ax.set_title("Hottest modeled driver (°C)", loc="left", weight="bold", color=ink)
    main_ax.plot(time, actual, color=red, lw=2.3, label="Applied effort in DART")
    main_ax.plot(time, published, color=teal, lw=2.2, label="Published observer")
    main_ax.axhline(35, color=ink, lw=1.2, ls="--")
    main_ax.fill_between(time, 35, actual, where=actual>35, color=red, alpha=.13)
    main_ax.annotate("35 °C limit", (2.5, 35), xytext=(2.5, 35.35), color=ink, fontsize=10)
    main_ax.annotate("Crossed at 41.07 s", xy=(crossing, 35.02), xytext=(27, 37.2),
                     color=red, fontsize=10, arrowprops={"arrowstyle":"->","color":red})
    main_ax.set_ylim(24.4, 38.1)
    main_ax.legend(loc="lower right", frameon=False)
    detail.set_title("Elapsed-time correction", loc="left", weight="bold", color=ink)
    detail.plot(time, 1000*(corrected-actual), color=teal, lw=1.1)
    detail.axhline(0, color=ink, lw=.6)
    detail.set_ylabel("Hottest-driver difference (m°C)")
    peak = max(3., float(np.max(np.abs(1000*(corrected-actual))))*1.15)
    detail.set_ylim(-peak,peak)
    fig.subplots_adjust(left=.06,right=.985,bottom=.18,top=.88,wspace=.29)
    fig.savefig(args.output,dpi=180,facecolor="white")
    plt.close(fig)


if __name__=="__main__":
    main()
