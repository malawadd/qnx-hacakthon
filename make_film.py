"""Render the recorded source-plant traces and mix locally recorded Codex narration."""
import argparse
import base64
import json
import math
from pathlib import Path
import subprocess
import textwrap
import wave

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE=Path(__file__).resolve().parent
W,H,FPS=1280,720,15
INK="#183239"; MUTED="#536b6b"; BG="#f5f6ef"; COLORS=("#006f68","#a34827")


def timestamp(t):
    ms=round(t*1000)
    return f"{ms//3600000:02d}:{ms//60000%60:02d}:{ms//1000%60:02d},{ms%1000:03d}"


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--ffmpeg",required=True,type=Path);p.add_argument("--fonts",required=True,type=Path)
    p.add_argument("--voice",required=True,type=Path);p.add_argument("--output",required=True,type=Path)
    a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=False)
    raw=(HERE/"replay/evidence.js").read_text()
    evid=json.loads(raw.split("=",1)[1].strip().removesuffix(";"))
    controllers=evid["controllers"]
    sample=[np.frombuffer(base64.b64decode(r["data"]),dtype="<f4").reshape(-1,10) for r in controllers]
    chapters=json.loads((HERE/"film-script.json").read_bytes())
    events=[];cues=[];offset=0.
    for j,ch in enumerate(chapters,1):
        wav=a.voice/f"chapter-{j}.wav"
        metadata=json.loads(Path(str(wav)+".json").read_bytes())
        if metadata["script"]!=ch["text"]:
            raise ValueError("Voice script mismatch in chapter "+str(j))
        with wave.open(str(wav)) as f:seconds=f.getnframes()/f.getframerate()
        frames=math.ceil((seconds+.6)*FPS)
        phrases=[s.strip()+"." for s in ch["text"].split(".") if s.strip()]
        words=sum(len(s.split()) for s in phrases);begin=0.
        local=[]
        for sentence in phrases:
            end=begin+seconds*len(sentence.split())/words
            local.append((begin,end,sentence))
            cues.append((offset+begin,offset+end,sentence))
            begin=end
        events.append((frames,local));offset+=frames/FPS
    if offset>=180:raise ValueError("Film exceeds the three-minute submission limit")
    def font(name,size):return ImageFont.truetype(str(a.fonts/(name+".ttf")),size)
    body=font("DejaVuSans",22); small=font("DejaVuSans",16); caption=font("DejaVuSans",23)
    title=font("DejaVuSerif",46); sub=font("DejaVuSerif",30); number=font("DejaVuSans-Bold",29)
    mono=font("DejaVuSansMono",23)
    figure=Image.open(HERE/"figures/fixed-tip-node73.png").convert("RGB")
    figure.thumbnail((1188,410),Image.Resampling.LANCZOS)
    comparison=Image.open(HERE/"figures/benchmark-controls.png").convert("RGB")
    comparison.thumbnail((1188,435),Image.Resampling.LANCZOS)
    field_heat=Image.open(HERE/"figures/gazebo-thermal-observer.png").convert("RGB")
    field_heat.thumbnail((1188,405),Image.Resampling.LANCZOS)
    robust=Image.open(HERE/"figures/robust-frontier.png").convert("RGB")
    robust.thumbnail((1188,420),Image.Resampling.LANCZOS)
    if len(chapters)>9:
        field_figure=Image.open(HERE/"figures/gazebo-fixed-schedule.png").convert("RGB")
        field_figure.thumbnail((1190,392),Image.Resampling.LANCZOS)
        sync=json.loads((HERE/"replay/sync-evidence.js").read_text(encoding="utf8").split("=",1)[1].strip().removesuffix(";"))
    warm=json.loads((HERE/"verification/independent-warm/held-warm-native-aggregate.json").read_bytes())
    monitor=HERE/"film/native-monitor"
    terminal=[]
    if (monitor/"verified.json").is_file():
        if not json.loads((monitor/"verified.json").read_bytes())["all_displayed_packets_byte_identical"]:
            raise ValueError("Unverified guest monitor evidence")
        _, *terminal = [json.loads(row) for row in (monitor/"native-monitor.cast").read_bytes().splitlines()]
    warm_rows={r["arm"]:r for r in warm["physical_metrics"] if r["horizon_s"]==300}
    visual=a.output/"hold-position.mp4"
    enc=[str(a.ffmpeg),"-v","error","-n","-f","rawvideo","-pix_fmt","rgb24","-s",f"{W}x{H}",
         "-r",str(FPS),"-i","-","-an","-c:v","libx264","-threads","2","-preset","veryfast",
         "-crf","19","-pix_fmt","yuv420p","-movflags","+faststart",str(visual)]
    def text(draw,xy,s,f=body,color=INK):draw.text(xy,s,font=f,fill=color)
    def line(draw,points,color,width=1):draw.line(points,fill=color,width=width)
    def arm(draw,index,t):
        c=controllers[index]; vals=sample[index][min(len(sample[index])-1,round(t*20))]
        left=44+index*609;top=147
        draw.rounded_rectangle((left,top,left+579,550),radius=9,fill="#fffefa",outline="#c9d5cf",width=2)
        text(draw,(left+18,top+13),c["label"],sub,COLORS[index])
        at=(left+291,top+72); scale=474
        for j in range(5):line(draw,[(left+74,at[1]+j*.1*scale),(left+503,at[1]+j*.1*scale)],"#e5e9e2")
        angle=0.;xx,yy=at
        for joint in vals[:3]:
            angle+=joint; nx=xx+evid["length"]*math.sin(angle)*scale;ny=yy+evid["length"]*math.cos(angle)*scale
            line(draw,[(xx,yy),(nx,ny)],COLORS[index],7)
            draw.ellipse((xx-5,yy-5,xx+5,yy+5),fill=INK);xx,yy=nx,ny
        tx=at[0]+scale*(evid["target"][0]-evid["base"][0]);ty=at[1]-scale*(evid["target"][2]-evid["base"][1])
        line(draw,[(tx-6,ty-6),(tx+6,ty+6)],INK,2);line(draw,[(tx-6,ty+6),(tx+6,ty-6)],INK,2)
        numbers=[("Tool error",f"{math.hypot(vals[6],vals[7]):.2f} mm"),("Hottest driver",f"{max(vals[3:6]):.2f} °C"),("Joint travel",f"{vals[8]:.1f} rad")]
        for j,(label,value) in enumerate(numbers):
            px=left+17+j*190;text(draw,(px,top+314),label,small,MUTED);text(draw,(px,top+339),value,number,COLORS[index])
    with subprocess.Popen(enc,stdin=subprocess.PIPE) as proc:
        try:
            for j,(frames,local) in enumerate(events):
                for k in range(frames):
                    f=k/max(1,frames-1); sec=k/FPS
                    im=Image.new("RGB",(W,H),BG);draw=ImageDraw.Draw(im)
                    line(draw,[(44,29),(1236,29)],INK,3)
                    text(draw,(44,42),chapters[j]["title"],title)
                    tag={5:"Published controller  /  original Pinocchio arm",
                         7:"Published controller  /  recorded Gazebo physics",
                         8:"Verified intervals  /  modeled robot"}.get(j,"Recorded QNX decisions  /  simulated arm")
                    text(draw,(1236-draw.textlength(tag,font=small),65),tag,small,MUTED)
                    if j in (0,2,3):
                        t=(172+12*f) if j==0 else 300*f if j==2 else min(300,48+252*f)
                        text(draw,(46,110),f"Mission time   {t:06.2f} s  /  300 s",body)
                        arm(draw,0,t);arm(draw,1,t)
                        intro=["The cross marks the requested fixed tool position.","","Whole-mission RMSE   2.31 mm periodic hold     /     8.89 mm adaptive park","Five-minute joint travel   823.03 rad periodic hold     /     3.11 rad adaptive park"][j]
                        text(draw,(48,572),intro,body)
                    elif j==1:
                        im.paste(figure,((W-figure.width)//2,145))
                        text(draw,(46,570),"Node 73  /  published three-joint arm  /  adverse fitted driver model",body)
                    elif j==4 and terminal and sec<12.5:
                        text(draw,(46,119),"QNX 8.0.0 x86pc   ·   native actuator replies",sub)
                        draw.rounded_rectangle((44,188,1236,516),radius=7,fill=INK)
                        text(draw,(66,208),"Recorded live from the public squared-heating mission",body,"#a8dbc8")
                        first_data=terminal[2][0]
                        current=first_data+sec
                        visible=[row[2].rstrip() for row in terminal[2:] if row[0]<=current]
                        text(draw,(66,260),terminal[1][2].strip(),mono,"#d4e2dd")
                        for line_no,value in enumerate(visible[-5:]):
                            text(draw,(66,302+36*line_no),value,mono,"#ffffff")
                        text(draw,(48,550),"Each displayed torque reply matches the completed QNX wire recording byte for byte.",body)
                    elif j==4:
                        text(draw,(46,123),"QNX 8.0.0 x86pc    ·    120,000 native torque decisions",sub)
                        draw.rounded_rectangle((43,190,1236,398),radius=7,fill=INK)
                        text(draw,(69,219),"orbit_control.cpp   /   serve()",mono,"#97d6c2")
                        for i,s in enumerate(["const int id=MsgReceive(channel,&r,sizeof(r),&info);","const Reply out=timed(state,r);","MsgReply(id,0,&out,sizeof(out));"]):
                            text(draw,(70,267+i*36),s,mono,"#f4f8f5")
                        text(draw,(48,422),"Median compute    0.113 ms        99th percentile    0.626 ms",number)
                        text(draw,(48,477),"252 decisions exceeded 2.5 ms. Median host round trip was 3.382 ms.",body)
                        text(draw,(48,533),"Recorded public cold mission · software-emulated guest · no physical robot",small,MUTED)
                    elif j==5:
                        im.paste(comparison,((W-comparison.width)//2,123))
                        text(draw,(48,568),"Matched 300 s cold mission · original SS-Epi solver and direct-torque plant",body)
                    elif j==7:
                        im.paste(field_heat,((W-field_heat.width)//2,155))
                        text(draw,(48,568),"60,000 physics steps  ·  35,935 observer publications  ·  modeled driver temperature",body)
                    elif j==8:
                        im.paste(robust,((W-robust.width)//2,128))
                        text(draw,(48,565),"Continuous moving and stationary bounds  ·  independent Pinocchio verification",body)
                    elif j==9:
                        im.paste(field_figure,((W-field_figure.width)//2,130))
                        rows=sync["controllers"]
                        values="    /    ".join(f'{row["label"]}: {row["metrics"]["whole_rmse_mm"]:.2f} mm' for row in rows[:2])
                        text(draw,(48,530),values,number)
                        text(draw,(48,577),f'{sync["duration_s"]} simulated seconds in Gazebo/DART  ·  same command schedule  ·  recorded QNX responses',body)
                    else:
                        text(draw,(48,118),"Five minutes at the same tool target. Both controllers ran on QNX.",body)
                        for idx,(key,label) in enumerate((("direct-phase","Periodic hold"),("adaptive-static","Adaptive park"))):
                            row=warm_rows[key];left=46+idx*601
                            draw.rounded_rectangle((left,185,left+577,511),radius=8,fill="#fffefa",outline="#c9d5cf",width=2)
                            text(draw,(left+20,209),label,sub,COLORS[idx])
                            text(draw,(left+20,274),f'{row["whole_course_tool_rmse_mm"]:.3f} mm RMS',number,COLORS[idx])
                            text(draw,(left+20,345),f'{row["peak_realized_temperature_c"]:.3f} °C peak driver',body)
                            text(draw,(left+20,393),f'{row["total_absolute_joint_travel_rad"]:.3f} rad joint travel',body)
                            text(draw,(left+20,454),f'{row["native_decisions"]:,} native decisions',small,MUTED)
                        text(draw,(48,558),"Signed, independently graded warm-start aggregate · fitted driver temperatures",body)
                    draw.rectangle((0,628,W,H),fill=INK)
                    phrase=next((s for start,end,s in local if start<=sec<end),"")
                    lines=textwrap.wrap(phrase.replace("Q N X","QNX"),width=88)
                    for n,s in enumerate(lines):
                        text(draw,((W-draw.textlength(s,font=caption))/2,646+n*31),s,caption,"#ffffff")
                    proc.stdin.write(im.tobytes())
            proc.stdin.close()
            if proc.wait():raise RuntimeError("Video encoder failed")
        finally:
            if proc.poll() is None:proc.kill()
    (a.output/"hold-position.en.srt").write_text("\n".join(f"{i}\n{timestamp(start)} --> {timestamp(stop)}\n{s.replace('Q N X','QNX')}\n" for i,(start,stop,s) in enumerate(cues,1)),encoding="utf-8")
    # All chapters are mono PCM. Pad or trim each to its encoded visual length before joining.
    filters=[];sources=[]
    for i,(frames,_) in enumerate(events):
        sources+=["-i",str(a.voice/f"chapter-{i+1}.wav")]
        filters.append(f"[{i+1}:a]aresample=24000,apad,atrim=duration={frames/FPS:.9f},asetpts=PTS-STARTPTS[a{i}]")
    filters.append("".join(f"[a{i}]" for i in range(len(events)))+f"concat=n={len(events)}:v=0:a=1[voice]")
    preview=a.output/"hold-position-local-voice.mp4"
    subprocess.run([str(a.ffmpeg),"-v","error","-n","-i",str(visual),*sources,"-filter_complex",";".join(filters),
                    "-map","0:v","-map","[voice]","-c:v","copy","-c:a","aac","-metadata","comment=AI narration recorded through the installed Codex CLI","-movflags","+faststart",str(preview)],check=True)
    for path in (visual,preview):
        subprocess.run([str(a.ffmpeg),"-v","error","-xerror","-i",str(path),"-f","null","-"],check=True)
    (a.output/"film.json").write_text(json.dumps(dict(duration_s=offset,fps=FPS,frames=sum(f for f,_ in events),
        chapter_start_s=[sum(n for n,_ in events[:i])/FPS for i in range(len(events))],fully_decoded=[visual.name,preview.name],
        public_video=visual.name,captioned_public_video_fully_decoded=True,local_voice_preview_packaged=False),indent=2))


if __name__=="__main__":main()
