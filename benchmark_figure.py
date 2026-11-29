"""Render the published-task comparison directly from independent whole-course grades."""
import argparse
import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE=Path(__file__).resolve().parent
TEAL="#006e68"
INK="#21393d"
RUST="#a14b2b"


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    paired=json.loads((HERE/"replay/comparison.json").read_bytes())
    rows=[]
    for name in ("Periodic hold","Adaptive park","Reserve then move"):
        if name in paired:
            m=paired[name]["metrics"]
            rows.append((name,m["whole_rmse_mm"],m["total_joint_travel_rad"],"Within limits",TEAL))
    labels={"exact":"Exact static","near":"Sustainable park","reserve":"Exact then park","variable":"Variable posture",
            "published":"Published SS-Epi"}
    for key,name in labels.items():
        path=HERE/"verification"/("published-ss-epi-300s.json" if key=="published" else f"source-controls/{key}.json")
        m=json.loads(path.read_bytes())["results"]["300"]
        status="Within limits"
        if not m["all_limits_and_full_duration_pass"]:
            if m["peak_realized_temperature_c"]>35.+1e-8:
                status=f'{m["peak_realized_temperature_c"]:.3f} °C peak'
            else:
                status=f'{m["peak_speed_rad_s"]:.3f} rad/s peak'
        rows.append((name,1000*m["tool_rmse_m"],m["aggregate_joint_travel_rad"],status,
                     RUST if status!="Within limits" else "#647e80"))
    fig,(error,travel,result)=plt.subplots(1,3,figsize=(11.3,1.05+.42*len(rows)),width_ratios=(1.25,1.25,1.02))
    fig.patch.set_facecolor("white")
    positions=np.arange(len(rows))[::-1]
    for ax,column,title in ((error,1,"Whole-course RMS error (mm)"),(travel,2,"Joint travel (rad)")):
        ax.set_xscale("log")
        ax.set_ylim(-.7,len(rows)-.3)
        ax.set_title(title,loc="left",fontsize=11.3,fontweight="bold",color=INK,pad=12)
        ax.grid(axis="x",which="major",color="#dce4df",linewidth=.8)
        ax.spines[["top","right","left","bottom"]].set_visible(False)
        ax.tick_params(length=0,labelcolor=INK,pad=4)
        for index,row in enumerate(rows):
            value=row[column]
            ax.scatter(value,positions[index],color=row[4],s=29,zorder=3)
            ax.annotate(f"{value:.2f}",(value,positions[index]),xytext=(5,0),textcoords="offset points",
                        ha="left",va="center",fontsize=9,color=INK)
        ax.set_yticks(positions,labels=[r[0] for r in rows] if ax is error else [""]*len(rows),fontsize=10)
    error.set_xlim(1.5,175)
    travel.set_xlim(1,2500)
    for ax,ticks in ((error,[2,10,50,100]),(travel,[1,10,100,1000])):
        ax.set_xticks(ticks,labels=list(map(str,ticks)),fontsize=9)
        ax.minorticks_off()
    result.set_ylim(-.7,len(rows)-.3);result.set_xlim(0,1);result.set_axis_off()
    result.set_title("Constraint outcome",loc="left",fontsize=11.3,fontweight="bold",color=INK,pad=12)
    for y,row in zip(positions,rows):
        result.text(.02,y,row[3],va="center",fontsize=9.5,color=row[4])
    fig.subplots_adjust(left=.16,right=.985,top=.88,bottom=.13,wspace=.22)
    fig.savefig(a.output,dpi=180,facecolor="white");plt.close(fig)


if __name__=="__main__":
    main()
