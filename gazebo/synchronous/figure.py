"""Plot the common physical window of the fixed-schedule Gazebo evidence."""
import argparse
from base64 import b64decode
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def draw(replay, output):
    tape = json.loads(replay.read_text(encoding="utf8").split("=", 1)[1].rstrip(";\r\n"))
    colors = ("#076865", "#a2482f", "#596f9b")
    figure, (accuracy, speed) = plt.subplots(1, 2, figsize=(10.3, 3.4), layout="constrained")
    for course, color in zip(tape["controllers"], colors):
        values = np.frombuffer(b64decode(course["data"]), dtype="<f4").reshape(course["samples"], 10)
        clock = np.arange(len(values)) * tape["sample_s"]
        metrics = course["metrics"]
        platform = course["execution"].split(" ·")[0]
        label = f'{course["label"]} ({platform})'
        accuracy.plot(clock, np.hypot(values[:,6],values[:,7]), color=color, label=label, linewidth=1.25)
        speed.plot(clock, values[:,9], color=color, label=label, linewidth=1.)
        if not np.isclose(clock[-1], tape["duration_s"]) or metrics["whole_rmse_mm"] < 0.:
            raise ValueError("Incomplete or invalid common-horizon evidence")
    for ax, axis in ((accuracy,"Tool-position error (mm)"), (speed,"Fastest joint (rad/s)")):
        ax.set_xlabel("Gazebo simulation time (s)")
        ax.set_ylabel(axis)
        ax.grid(axis="y",color="#dce5e2",linewidth=.7)
        ax.set_xlim(0,tape["duration_s"])
        ax.set_ylim(bottom=0)
        ax.spines[["top","right"]].set_visible(False)
    speed.axhline(2., color="#343d42", linestyle="--", linewidth=.9)
    speed.text(.98,2.04,"2 rad/s limit",ha="right",va="bottom",transform=speed.get_yaxis_transform(),fontsize=8)
    accuracy.legend(frameon=False, fontsize=8, loc="upper right")
    figure.savefig(output, dpi=180, facecolor="white")
    plt.close(figure)


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replay", type=Path)
    parser.add_argument("output", type=Path)
    args=parser.parse_args()
    draw(args.replay,args.output)
