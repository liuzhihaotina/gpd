#!/usr/bin/env python3
"""Render readable object-local target-position diagnostics. No robot access."""
import csv
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path("/ws")
PCD = ROOT / "docs/真机/tmp/data/aurora930_1790821974_406000000.pcd"
CSV = ROOT / "docs/真机/tmp/commands/current_grasps_for_visualization.csv"
OUT = ROOT / "docs/真机/tmp/check_imgs/tool_frame_targets_explained.png"

LO = np.array([-0.034273114055395126, -0.04245980829000473, 0.18700002133846283])
HI = np.array([-0.0069584110751748085, -0.017425937578082085, 0.1979999989271164])
CENTER = (LO + HI) / 2
TARGET_SPECS = [(0, "C0", (220, 30, 30)), (2, "C2", (20, 90, 220)), (4, "C4", (150, 0, 170))]
DEPTH, LATERAL, HEIGHT = 0.030, 0.0, -0.020


def load_pcd(path):
    with open(path, "rb") as f:
        fields = sizes = types = counts = None
        points = None
        while True:
            text = f.readline().decode("ascii", "replace").strip()
            if text.startswith("FIELDS "): fields = text.split()[1:]
            elif text.startswith("SIZE "): sizes = [int(x) for x in text.split()[1:]]
            elif text.startswith("TYPE "): types = text.split()[1:]
            elif text.startswith("COUNT "): counts = [int(x) for x in text.split()[1:]]
            elif text.startswith("POINTS "): points = int(text.split()[1])
            elif text.startswith("DATA "):
                if text.split()[1] != "binary": raise ValueError("binary PCD required")
                break
        counts = counts or [1] * len(fields)
        stride = sum(a*b for a,b in zip(sizes, counts))
        raw = f.read(points * stride)
    buf = np.frombuffer(raw, dtype=np.uint8).reshape(points, stride)
    xyz = np.empty((points, 3), np.float32)
    off = 0
    for i, name in enumerate(fields):
        n = sizes[i]*counts[i]
        if name in "xyz" and len(name) == 1:
            xyz[:, "xyz".index(name)] = buf[:, off:off+4].copy().view("<f4").ravel()
        off += n
    return xyz.astype(float)


def load_grasps(path):
    with open(path, newline="") as f: return list(csv.DictReader(f))


def frame(row):
    p = np.array([float(row[k]) for k in ("px","py","pz")])
    a = np.array([float(row[k]) for k in ("approach_x","approach_y","approach_z")])
    b = np.array([float(row[k]) for k in ("binormal_x","binormal_y","binormal_z")])
    h = np.array([float(row[k]) for k in ("axis_x","axis_y","axis_z")])
    return p, a, b, h


def make_mapper(axes, w, h, pad_mm=8):
    lo = LO[list(axes)]*1000 - pad_mm
    hi = HI[list(axes)]*1000 + pad_mm
    # Include targets explicitly; ranges get updated in caller through fixed generous pad.
    span = hi-lo
    scale = min((w-100)/span[0], (h-90)/span[1])
    center = (lo+hi)/2
    def cv(point):
        q=np.asarray(point)[list(axes)]*1000
        return (int(w/2+(q[0]-center[0])*scale), int(h/2-(q[1]-center[1])*scale))
    return cv


def cross(draw, xy, color, label):
    x,y=xy; r=7
    draw.ellipse((x-r,y-r,x+r,y+r),outline=color,width=3)
    draw.line((x-r-3,y,x+r+3,y),fill=color,width=2)
    draw.line((x,y-r-3,x,y+r+3),fill=color,width=2)
    draw.text((x+10,y-9),label,fill=color)


def main():
    cloud=load_pcd(PCD)
    object_mask=np.all((cloud>=LO)&(cloud<=HI),axis=1)
    obj=cloud[object_mask]
    grasps=load_grasps(CSV)
    targets=[]
    for idx,label,color in TARGET_SPECS:
        p,a,b,h=frame(grasps[idx])
        t=p+DEPTH*a+LATERAL*b+HEIGHT*h
        targets.append((label,color,t))

    pw,ph=620,430
    canvas=Image.new("RGB",(pw*2,ph*2),"white")
    views=[((0,1),"Top: camera X/Y"),((0,2),"Side: camera X/Z"),((1,2),"Side: camera Y/Z")]
    names=("X mm","Y mm","Z mm")
    for n,(axes,title) in enumerate(views):
        panel=Image.new("RGB",(pw,ph),"white"); d=ImageDraw.Draw(panel)
        cv=make_mapper(axes,pw,ph)
        # bbox rectangle
        corners=[LO.copy(),LO.copy(),HI.copy(),HI.copy()]
        corners[1][axes[0]]=HI[axes[0]]
        corners[2][axes[1]]=LO[axes[1]]
        box=[cv(c) for c in corners]
        d.line((box[0],box[1],box[2],box[3],box[0]),fill=(40,40,40),width=2)
        for p in obj:
            x,y=cv(p); d.ellipse((x-2,y-2,x+2,y+2),fill=(100,150,170))
        cross(d,cv(CENTER),(0,0,0),"object center")
        for label,color,t in targets: cross(d,cv(t),color,label)
        d.text((10,10),title,fill="black")
        d.text((10,30),f"horizontal={names[axes[0]]}; vertical={names[axes[1]]}",fill="black")
        canvas.paste(panel,((n%2)*pw,(n//2)*ph))

    panel=Image.new("RGB",(pw,ph),"white"); d=ImageDraw.Draw(panel)
    d.text((10,10),"How to read",fill="black")
    lines=[
      "blue dots = segmented red-block points (112 points)",
      "black rectangle = measured 3D bounding box",
      "black marker = object center",
      "C0/C2/C4 = proposed ArmPi target origins",
      "pitch 50 and 54 share same origin; orientation differs",
      "this image checks POSITION only, not jaw orientation/safety",
      "",f"object size = {(HI-LO)[0]*1000:.1f} x {(HI-LO)[1]*1000:.1f} x {(HI-LO)[2]*1000:.1f} mm",
    ]
    for label,color,t in targets:
        delta=(t-CENTER)*1000
        lines.append(f"{label} delta center = ({delta[0]:+.1f}, {delta[1]:+.1f}, {delta[2]:+.1f}) mm")
    y=42
    for line in lines:
        d.text((10,y),line,fill="black"); y+=22
    canvas.paste(panel,(pw,ph))
    OUT.parent.mkdir(parents=True,exist_ok=True); canvas.save(OUT)
    print(f"object points={len(obj)}")
    print(f"saved {OUT}")
    for label,_,t in targets: print(label,"target",t,"delta_mm",(t-CENTER)*1000)

if __name__=="__main__": main()
