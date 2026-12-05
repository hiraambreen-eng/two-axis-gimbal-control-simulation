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

No third-party packages are required. The [MIT License](LICENSE) covers the original application code.
The original [mechanical reference SVG](mechanical_reference.svg) illustrates the proposed design.
The original [T02 trajectory plot](T02_control.svg) depicts synthetic simulation.
See the [held-out results](heldout.json) and the T03 partial traces for [PD](T03_PD_partial.csv) and [PID](T03_PID_partial.csv).
