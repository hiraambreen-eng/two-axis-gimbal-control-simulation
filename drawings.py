"""Generate engineering sheets and trajectory plots without external libraries."""
import csv
import json
import math
from html import escape
from gimbal import D, ROOT, simulate, rotation, multiply
from benchmark import TEST


def svg(name,width,height,body):
    text=f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">\n'
    text+='<rect width="100%" height="100%" fill="#f7fafc"/><g font-family="Segoe UI, sans-serif" fill="#142b43">\n'
    (ROOT/name).write_text(text+"\n".join(body)+"\n</g></svg>\n",encoding="utf-8",newline="\n")


def label(x,y,text,size=13):
    return f'<text x="{x}" y="{y}" font-size="{size}">{escape(text)}</text>'


def rect(x,y,w,h):
    return f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="none" stroke="#235476"/>'


def circle(x,y,r):
    return f'<circle cx="{x}" cy="{y}" r="{r}" fill="none" stroke="#235476"/>'


def line(x,y,a,b,dash=""):
    return f'<line x1="{x}" y1="{y}" x2="{a}" y2="{b}" stroke="#45617b" stroke-dasharray="{dash}"/>'


def mechanical():
    base=D["base"]
    platform=D["platform"]
    u=D["uprights"]
    c=D["crossmember"]
    cam=D["camera"]["size"]
    z=D["pitch_center"][2]
    body=[label(30,35,"GC-001 · GimbalControl · REV A",24),
          label(30,58,"Hira Ambreen · mm · educational independent CAD-ready reference")]
    body += [label(35,92,"TOP · B01 BASE AND Y01 PLATFORM",15),rect(45,110,*[2*v for v in base["size"][:2]]),
             circle(115,180,platform["diameter"]),circle(115,180,base["shaft_diameter"]),
             line(35,180,195,180,"5 3"),line(115,102,115,258,"5 3")]
    body += [circle(115+2*x,180-2*y,base["hole_diameter"]) for x,y in base["hole_xy"]]
    body += [label(35,275,f'B01 {base["size"]} · 4 × Ø{base["hole_diameter"]} at X/Y ±{abs(base["hole_xy"][0][0])}'),
             label(35,294,f'Y01 Ø{platform["diameter"]} × {platform["thickness"]} · coaxial Ø{platform["shaft_diameter"]}'),
             label(350,92,"FRONT · YZ · ASSEMBLY AT ZERO ANGLES",15)]
    center, datum=480,245
    for zc,w,h,y in [(base["center_z"],base["size"][1],base["size"][2],0),
                      (platform["center_z"],platform["diameter"],platform["thickness"],0),
                      (c["center_z"],c["size"][1],c["size"][2],0),
                      (u["center_z"],u["size"][1],u["size"][2],u["center_y"]),
                      (u["center_z"],u["size"][1],u["size"][2],-u["center_y"]),
                      (z,cam[1],cam[2],0)]:
        body.append(rect(center+2*y-w,datum-2*zc-h,2*w,2*h))
    body += [line(center-75,datum-2*z,center+75,datum-2*z,"5 3"),
             line(center,datum+5,center,datum-125,"5 3"),
             label(350,275,f'Yoke outer {c["size"][1]} · inner {2*u["center_y"]-u["size"][1]} · pitch Z {z}'),
             label(350,294,f'U01/U02 {u["size"]} · bore Ø{u["bore_diameter"]}'),
             label(680,92,"SIDE · XZ · CAMERA ENVELOPE",15),
             rect(730-cam[0],245-2*z-cam[2],2*cam[0],2*cam[2]),
             circle(730,245-2*z,D["camera"]["shaft_diameter"]),
             line(675,245-2*z,790,245-2*z,"5 3"),
             label(670,275,f'C01 {cam} · shaft Ø{D["camera"]["shaft_diameter"]}'),
             label(30,342,"Plan and elevations: shared 2 px/mm scale. Coaxial interfaces and idealized contact surfaces."),
             label(30,365,"Reference drawing. Clearances exclude fasteners, wiring, tolerance stack and actuator housings.")]
    svg("mechanical_reference.svg",990,390,body)
    with (ROOT/"bom.csv").open("w",encoding="utf-8",newline="") as f:
        writer=csv.writer(f,lineterminator="\n")
        writer.writerows([("ID","Item","Count","Status"),("B01","Fixed base",1,"Concept"),
            ("Y01","Yaw platform",1,"Concept"),("Y02","Crossmember",1,"Concept"),
            ("U01/U02","Uprights",2,"Concept"),("C01","Camera envelope",1,"Representative"),
            ("S01","Yaw shaft interface",1,"Unresolved fit"),("S02","Pitch shaft interfaces",2,"Unresolved fit"),
            ("A01/A02","Bearings and actuators",2,"Unspecified")])


def sweep():
    cam=D["camera"]["size"]
    radius=[v/2 for v in cam]
    z=D["pitch_center"][2]
    cross=D["crossmember"]
    values=[]
    for deg in range(-D["limits_deg"][1],D["limits_deg"][1]+1):
        r=rotation(0,math.radians(deg))
        minimum=min(multiply(r,(x,0,y))[2] for x in (-radius[0],radius[0]) for y in (-radius[2],radius[2]))
        values.append((z+minimum-cross["center_z"]-cross["size"][2]/2,deg))
    return min(values)


def plots(case_id="T02"):
    case=next(c for c in TEST if c.name==case_id)
    frozen=json.loads((ROOT/"frozen.json").read_text(encoding="utf-8"))["protocol"]
    runs={p:simulate(case,g)["rows"] for p,g in frozen["gains"].items()}
    body=[label(25,30,f"{case_id} · frozen PD and PID · synthetic simulation",20),
          label(25,52,"PD blue · PID orange · reference / applied dashed · horizontal axis: seconds")]
    panels=[("Angle (°)",lambda r,i:math.degrees(r["q"][i]),lambda r,i:math.degrees(r["ref"][i])),
            ("Tracking error (°)",lambda r,i:math.degrees(r["ref"][i]-r["q"][i]),None),
            ("Angular velocity (°/s)",lambda r,i:math.degrees(r["v"][i]),None),
            ("Requested / applied torque (N·m)",lambda r,i:r.get("raw",[0,0])[i],
             lambda r,i:r.get("applied",[0,0])[i])]
    for row,(title,primary,secondary) in enumerate(panels):
        for axis,name in enumerate(("Yaw","Pitch")):
            x,y=55+axis*475,92+row*150
            series=[(p,index,[(r["t"],fn(r,axis)) for r in rows[::4] if row!=3 or "raw" in r])
                    for p,rows in runs.items() for index,fn in enumerate((primary,secondary)) if fn]
            vals=[value for _,_,pairs in series for _,value in pairs]
            lo,hi=min(vals),max(vals)
            if hi-lo<1e-9:
                lo,hi=lo-1,hi+1
            body += [label(x,y-10,f"{name} · {title}"),rect(x,y,400,110),
                     label(x-50,y+6,f"{hi:.3g}",11),label(x-50,y+110,f"{lo:.3g}",11),
                     label(x,y+125,"0",10),label(x+385,y+125,str(case.seconds),10)]
            for policy,index,pairs in series:
                points=" ".join(f"{x+400*t/case.seconds:.2f},{y+110*(hi-v)/(hi-lo):.2f}" for t,v in pairs)
                stroke="#216493" if policy=="PD" else "#c06b22"
                body.append(f'<polyline points="{points}" fill="none" stroke="{stroke}" stroke-dasharray="{("4 3" if index else "")}"/>')
    svg(f"{case_id}_control.svg",980,690,body)


if __name__=="__main__":
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("--case",choices=[c.name for c in TEST],default="T02")
    args=parser.parse_args()
    mechanical()
    plots(args.case)
    print("Sampled minimum clearance (mm, degree):",sweep())
