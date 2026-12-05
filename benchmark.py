"""Development-only tuning followed by immutable held-out evaluation."""
from dataclasses import asdict
import hashlib
import json
import statistics
import time
from gimbal import ROOT, DT, Scenario, gains, metrics, simulate

DEV=(Scenario("D01",30,0),Scenario("D02",0,25),Scenario("D03",0,15,offset=.002),
     Scenario("D04",65,40,pulse=(.006,-.003)))
TEST=(Scenario("T01",-42,22),Scenario("T02",55,-35),Scenario("T03",25,15,pulse=(.025,.012)),
      Scenario("T04",-20,32,offset=.002),Scenario("T05",44,-28,inertia=1.4,damping=.65),
      Scenario("T06",32,24,seconds=12,sinusoid=True))
GRID={"PD":(0,), "PID":(.5,1.,2.)}


def save(name,data,exclusive=False):
    with (ROOT / name).open("x" if exclusive else "w",encoding="utf-8",newline="\n") as handle:
        json.dump(data,handle,indent=2,allow_nan=False)
        handle.write("\n")


def evaluate(case,tuning):
    started=time.perf_counter()
    result=simulate(case,tuning)
    return dict(case=case.name,status=result["status"],samples=len(result["rows"]),
                seconds=time.perf_counter()-started,
                yaw=metrics(result,case,0),pitch=metrics(result,case,1))


def objective(rows):
    if any(row["status"]!="completed" for row in rows):
        return None
    axes=[item for row in rows for key in ("yaw","pitch") if (item:=row[key])]
    value=statistics.mean(a["rmse_deg"]/10+a["saturation_fraction"] for a in axes)
    steps=[a for a in axes if a["steady_error_deg"] is not None]
    return value+statistics.mean(abs(a["steady_error_deg"])/5+
                (a["settling_s"] if a["settling_s"] is not None else 10)/10 for a in steps)


def hashes():
    return {name:hashlib.sha256((ROOT/name).read_bytes().replace(b"\r\n",b"\n")).hexdigest()
            for name in ("gimbal.py","benchmark.py","design.json")}


def fingerprint(manifest):
    return hashlib.sha256(json.dumps(manifest,sort_keys=True).encode()).hexdigest()


def freeze():
    if (ROOT/"frozen.json").exists():
        raise FileExistsError("Frozen protocol already exists.")
    selected={}
    search={}
    for policy,integrals in GRID.items():
        options=[]
        for wn in (7,8,10):
            for integral in integrals:
                tuning=gains(wn,.9,integral)
                outcomes=[evaluate(case,tuning) for case in DEV]
                options.append(dict(wn=wn,integral=integral,gains=tuning,score=objective(outcomes),results=outcomes))
        search[policy]=options
        selected[policy]=min((opt for opt in options if opt["score"] is not None),key=lambda opt:opt["score"])
    protocol=dict(code=hashes(),dev=[asdict(c) for c in DEV],test=[asdict(c) for c in TEST],
                  sample_dt=DT,method="RK4 zero-order hold",gains={k:v["gains"] for k,v in selected.items()},
                  objective="mean RMSE/10 + saturation fraction plus mean step absolute final-second error/5 and settling/10 (10 s if nonsettling)",
                  seed=None)
    save("development.json",search,True)
    save("frozen.json",dict(protocol=protocol,sha256=fingerprint(protocol)),True)


def heldout():
    if (ROOT/"heldout.json").exists():
        raise FileExistsError("Held-out results already exist.")
    frozen=json.loads((ROOT/"frozen.json").read_text(encoding="utf-8"))
    protocol=frozen["protocol"]
    if fingerprint(protocol)!=frozen["sha256"] or protocol["code"]!=hashes():
        raise ValueError("Frozen code or protocol has changed.")
    rows={k:[evaluate(Scenario(**case),tuning) for case in protocol["test"]]
          for k,tuning in protocol["gains"].items()}
    a,b=[simulate(TEST[2],protocol["gains"]["PID"],substeps=n) for n in (1,2)]
    difference=[max(abs(x["q"][i]-y["q"][i]) for x,y in zip(a["rows"],b["rows"])) for i in (0,1)]
    save("heldout.json",dict(frozen_sha256=frozen["sha256"],results=rows,convergence_max_rad=difference),True)
