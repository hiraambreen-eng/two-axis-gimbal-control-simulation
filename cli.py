"""Command-line entry point."""
import argparse
import csv
import json
from pathlib import Path
from benchmark import DEV, TEST, freeze, heldout
from gimbal import ROOT, gains, mechanics, metrics, simulate


def export_csv(path, rows):
    with Path(path).open("x",encoding="utf-8",newline="") as stream:
        writer=csv.writer(stream)
        writer.writerow(["seconds","yaw_rad","pitch_rad","yaw_speed","pitch_speed","yaw_ref","pitch_ref",
                         "yaw_requested_nm","pitch_requested_nm","yaw_applied_nm","pitch_applied_nm",
                         "yaw_integral_nm","pitch_integral_nm","yaw_antiwindup","pitch_antiwindup"])
        for row in rows:
            writer.writerow([row["t"],*row["q"],*row["v"],*row["ref"],*row.get("raw",["",""]),
                             *row.get("applied",["",""]),*row.get("integral",["",""]),*row.get("blocked",["",""])])


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("action",choices=("mechanics","freeze","heldout","simulate"))
    parser.add_argument("--case",choices=[c.name for c in (*DEV,*TEST)],default="T01")
    parser.add_argument("--controller",choices=("PD","PID"),default="PID")
    parser.add_argument("--csv")
    args=parser.parse_args()
    if args.action=="mechanics":
        print(json.dumps(mechanics(),indent=2))
    elif args.action=="freeze":
        freeze()
    elif args.action=="heldout":
        heldout()
    else:
        case=next(c for c in (*DEV,*TEST) if c.name==args.case)
        frozen=json.loads((ROOT/"frozen.json").read_text(encoding="utf-8"))
        result=simulate(case,frozen["protocol"]["gains"][args.controller])
        if args.csv:
            export_csv(args.csv,result["rows"])
        print(json.dumps({"status":result["status"],"axes":[metrics(result,case,i) for i in (0,1)]},indent=2))


if __name__=="__main__":
    main()
