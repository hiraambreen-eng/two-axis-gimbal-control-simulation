"""Kinematics, independent-axis dynamics and numerical observables."""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import statistics

ROOT = Path(__file__).resolve().parent
D = json.loads((ROOT / "design.json").read_text(encoding="utf-8-sig"))
DT = .01
LIMITS = tuple(map(math.radians,D["limits_deg"]))


def rotation(yaw, pitch):
    c,s = math.cos(yaw),math.sin(yaw)
    a,b = math.cos(pitch),math.sin(pitch)
    return ((c*a,-s,-c*b),(s*a,c,-s*b),(b,0,a))


def multiply(matrix, vector):
    return tuple(sum(a*b for a,b in zip(row,vector)) for row in matrix)


def transform(yaw,pitch):
    return tuple((*row,z) for row,z in zip(rotation(yaw,pitch),D["pitch_center"])) + ((0,0,0,1),)


def inverse(direction):
    x,y,z=direction
    radial=math.hypot(x,y)
    if not all(map(math.isfinite,direction)) or radial <= 1e-12:
        raise ValueError("Pointing is undefined or outside the pitch envelope.")
    result=math.atan2(y,x),math.atan2(z,radial)
    if any(abs(v)>limit+1e-12 for v,limit in zip(result,LIMITS)):
        raise ValueError("Pointing exceeds joint limits.")
    return result


def mechanics():
    camera=D["camera"]["size"]
    mass=D["camera"]["mass_kg"]
    sweep=math.hypot(camera[0]/2,camera[2]/2)
    upright=D["uprights"]
    gap=upright["center_y"]-upright["size"][1]/2
    return dict(payload_inertia=mass*((camera[0]/1000)**2+(camera[2]/1000)**2)/12,
                side_clearance_mm=gap-camera[1]/2,
                minimum_crossmember_clearance_mm=D["pitch_center"][2]-sweep-
                     (D["crossmember"]["center_z"]+D["crossmember"]["size"][2]/2),
                platform_gap_mm=D["platform"]["center_z"]-D["platform"]["thickness"]/2-
                     (D["base"]["center_z"]+D["base"]["size"][2]/2),
                pitch_radial_clearance_mm=(upright["bore_diameter"]-D["camera"]["shaft_diameter"])/2)


def gravity(angle,offset):
    return -D["camera"]["mass_kg"]*D["gravity"]*offset*math.cos(angle)


def gains(wn=8,zeta=.9,integral=0):
    if not all(math.isfinite(x) and x>=0 for x in (wn,zeta,integral)):
        raise ValueError("Tuning constants must be finite and nonnegative.")
    result=[(j*wn**2,2*zeta*wn*j-b,j*wn**2*integral) for j,b in zip(D["inertia"],D["damping"])]
    if any(kd<0 for _,kd,_ in result):
        raise ValueError("Derivative gain is negative.")
    return result


def saturation(value, limit):
    return max(-limit,min(limit,value))


def command(error,velocity,integral,gain,limit):
    kp,kd,ki=gain
    candidate=integral+ki*error*DT
    proposed=kp*error-kd*velocity+candidate
    blocked=(proposed>limit and error>0) or (proposed< -limit and error<0)
    if not blocked:
        integral=candidate
    raw=kp*error-kd*velocity+integral
    return raw,saturation(raw,limit),integral,blocked


def rk4(q,v,h,accel):
    a=accel(q,v)
    b=accel(q+h*v/2,v+h*a/2)
    c=accel(q+h*(v+h*a/2)/2,v+h*b/2)
    d=accel(q+h*(v+h*b/2),v+h*c)
    return q+h*(v+2*(v+h*a/2)+2*(v+h*b/2)+(v+h*c))/6, v+h*(a+2*b+2*c+d)/6


@dataclass(frozen=True)
class Scenario:
    name: str
    yaw: float
    pitch: float
    seconds: int=10
    offset: float=0
    pulse: tuple=(0,0)
    inertia: float=1
    damping: float=1
    sinusoid: bool=False


def simulate(case,tuning,substeps=1):
    if not 1<=case.seconds<=30 or substeps not in (1,2):
        raise ValueError("Unsupported duration or integration subdivision.")
    if any(not math.isfinite(x) for x in (case.yaw,case.pitch,case.offset,*case.pulse,case.inertia,case.damping)):
        raise ValueError("Parameters must be finite.")
    if case.inertia<=0 or case.damping<0 or abs(case.yaw)>90 or abs(case.pitch)>60:
        raise ValueError("Reference or plant is outside the valid domain.")
    if len(tuning)!=2 or any(len(axis)!=3 or any(not math.isfinite(k) or k<0 for k in axis) for axis in tuning):
        raise ValueError("Two sets of finite nonnegative gains are required.")
    q,v,integral=[0.,0.],[0.,0.],[0.,0.]
    rows=[]
    status="completed"
    for n in range(round(case.seconds/DT)+1):
        t=n*DT
        scale=math.sin(2*math.pi*.3*t) if case.sinusoid else float(n>=50)
        ref=[math.radians(case.yaw)*scale,math.radians(case.pitch)*scale]
        if not all(map(math.isfinite,(*q,*v,*integral))):
            status="numerical_failure"
            break
        violation=any(abs(a)>limit for a,limit in zip(q,LIMITS))
        if violation:
            rows.append(dict(t=t,q=q[:],v=v[:],ref=ref))
            status="joint_limit"
            break
        controls=[command(ref[i]-q[i],v[i],integral[i],tuning[i],D["torque_limit"][i]) for i in range(2)]
        rows.append(dict(t=t,q=q[:],v=v[:],ref=ref,raw=[c[0] for c in controls],applied=[c[1] for c in controls],
                         integral=[c[2] for c in controls],blocked=[c[3] for c in controls]))
        if n==round(case.seconds/DT):
            break
        for i,(_,torque,integral_value,_) in enumerate(controls):
            integral[i]=integral_value
            disturbance=case.pulse[i] if 300<=n<400 else 0
            def acceleration(angle,speed):
                imbalance=gravity(angle,case.offset) if i==1 else 0
                return (torque+disturbance+imbalance-D["damping"][i]*case.damping*speed)/(D["inertia"][i]*case.inertia)
            for _ in range(substeps):
                q[i],v[i]=rk4(q[i],v[i],DT/substeps,acceleration)
    return dict(status=status,rows=rows)


def metrics(result, case, axis):
    rows=result["rows"]
    samples=[row for row in rows if "raw" in row]
    intervals=[row for row in samples if row["t"] < rows[-1]["t"]]
    errors=[math.degrees(row["ref"][axis]-row["q"][axis]) for row in rows]
    saturated=sum(row["raw"][axis]!=row["applied"][axis] for row in intervals)
    out=dict(rmse_deg=math.sqrt(statistics.mean(e*e for e in errors)),mae_deg=statistics.mean(map(abs,errors)),
             max_error_deg=max(map(abs,errors)),peak_velocity_deg_s=max(abs(math.degrees(r["v"][axis])) for r in rows),
             peak_requested_nm=max(abs(r["raw"][axis]) for r in samples),
             peak_applied_nm=max(abs(r["applied"][axis]) for r in samples),
             saturation_fraction=saturated/max(1,len(intervals)),saturation_seconds=saturated*DT,
             limit_violation=result["status"]=="joint_limit",numerical_failure=result["status"]=="numerical_failure",
             steady_error_deg=None,rise_s=None,settling_s=None,overshoot_percent=None)
    target=(case.yaw,case.pitch)[axis]
    if not case.sinusoid and target:
        post=[row for row in rows if row["t"]>=.5]
        observed=[math.degrees(row["q"][axis])/target for row in post]
        t10=next((r["t"] for r,f in zip(post,observed) if f>=.1),None)
        t90=next((r["t"] for r,f in zip(post,observed) if f>=.9),None)
        bad=[i for i,f in enumerate(observed) if abs((f-1)*target)>max(.5,.02*abs(target))]
        first=(bad[-1]+1 if bad else 0)
        if observed:
            out.update(rise_s=round(t90-t10,6) if t10 is not None and t90 is not None else None,
                       overshoot_percent=max(0,100*(max(observed)-1)))
        if result["status"]=="completed":
            out["steady_error_deg"]=statistics.mean(errors[-100:])
            if first<len(post) and post[-1]["t"]-post[first]["t"]>=.5:
                out["settling_s"]=round(post[first]["t"]-.5,6)
    return out
