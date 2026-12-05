# GimbalControl

A standard-library yaw–pitch gimbal design and control simulator. It combines
mechanical reference geometry, forward and inverse pointing, sampled PD and
anti-windup PID, a paired synthetic benchmark, and a Tkinter wireframe viewer.

```powershell
python app.py
python cli.py mechanics
python cli.py simulate --case T02 --controller PID
python drawings.py --case T02
python -m unittest -v
```

To reproduce tuning and evaluation, use a separate checkout or working copy
without existing development.json, frozen.json and heldout.json. Run
`python cli.py freeze`, then `python cli.py heldout`. The commands refuse
existing output paths. See the benchmark card for the frozen protocol.

- [Mechanical design and interfaces](DESIGN_REPORT.md)
- [Plant and controller model](CONTROL_MODEL_CARD.md)
- [Controlled benchmark](BENCHMARK_CARD.md)
- [Solution manual](SOLUTION_MANUAL.md)
- [Verification](VERIFICATION_REPORT.md)
- [Project summary](PROJECT_SUMMARY.md)
- [Publication checklist](PUBLICATION_CHECKLIST.md)

No third-party packages are required. Original code license and publication
remain subject to separate approval.
