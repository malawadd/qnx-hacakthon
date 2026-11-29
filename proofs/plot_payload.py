"""Plot the source-arm point-load sensitivity and the stationary feasibility bands."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def draw(sensitivity, bands, output):
    moving=json.loads(sensitivity.read_bytes())["robust_offset"]["masses"]
    stationary=json.loads(bands.read_bytes())["corners"]
    fig,(heat,chart)=plt.subplots(1,2,figsize=(10.2,3.2),layout="constrained")
    for key,label,color in (("absolute_peak_c","Absolute loss","#066963"),("squared_peak_c","Squared loss","#a2472c")):
        heat.plot([r["added_grams"] for r in moving],[max(r[key]) for r in moving],marker="o",ms=3,
                  linewidth=1.4,color=color,label=label)
    heat.axhline(35,ls="--",lw=1,color="#293d3d")
    heat.text(495,37,"35 °C limit",ha="right",fontsize=8)
    heat.set(xlabel="Point mass at tool (g)",ylabel="Peak modeled driver temperature (°C)",title="Moving at an 8.4 mm tool offset")
    heat.legend(frameon=False,fontsize=8)
    for y,(corner,row) in enumerate(stationary.items()):
        for lo,hi in row["possibly_feasible_mass_kg"]:
            chart.plot([lo*1000,hi*1000],[y,y],color="#acb8b4",lw=12,solid_capstyle="butt")
        for lo,hi in row["certainly_feasible_mass_kg"]:
            chart.plot([lo*1000,hi*1000],[y,y],color="#076863",lw=7,solid_capstyle="butt")
    chart.set(xlabel="Point mass at tool (g)",title="Stationary at the exact tool target",
              yticks=range(len(stationary)),yticklabels=[k.title() for k in stationary],xlim=(0,180),ylim=(-.55,2.55))
    chart.invert_yaxis()
    chart.grid(axis="x",alpha=.2)
    for ax in (heat,chart):
        ax.spines[["top","right"]].set_visible(False)
        ax.title.set_fontsize(11)
    fig.savefig(output,dpi=180,facecolor="white")
    plt.close(fig)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("sensitivity","bands","output"):
        p.add_argument(name,type=Path)
    a=p.parse_args()
    draw(a.sensitivity,a.bands,a.output)
