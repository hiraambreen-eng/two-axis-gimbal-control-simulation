# Benchmark card

Four development and six held-out cases are defined in benchmark.py.
Before the freeze, the D04 pilot pulse was reduced from (+0.012, −0.008)
to (+0.006, −0.003) N·m because every PID candidate violated a limit.
No held-out score was consulted for this adjustment.

Three PD and nine PID gain configurations use the same four development
scenarios and objective. The objective averages axis RMSE/10 and saturation
fraction, plus mean step absolute final-second error/5 and settling/10.
Nonsettling steps carry a 10-second penalty. Invalid trajectories are
excluded from gain selection. Held-out failures remain in the report.

Frozen hash: 592b83e3705973673f35fb3687e04b09fd13f8b7c085ed52a20defdca8361211.
The selected PD gains (Kp, Kd, Ki) were (0.030, 0.00460, 0) yaw and
(0.007, 0.00096, 0) pitch. PID used the same proportional and derivative
gains with Ki 0.060 yaw and 0.014 pitch.

| Held-out metric | PD | PID |
| --- | ---: | ---: |
| Complete scheduled cases | 5/6 | 5/6 |
| Joint-limit violations | 1/6 | 1/6 |
| Numerical failures | 0/6 | 0/6 |
| Mean yaw RMSE, degrees | 5.146 | 5.184 |
| Mean pitch RMSE, degrees | 6.824 | 4.523 |
| T04 imbalance pitch RMSE, degrees | 19.421 | 5.810 |

All-case mean RMSE includes the observed T03 partial interval, 316 samples
per policy. Both policies stopped at 3.15 s. These means describe different
observed horizons by scenario. Partial CSV traces were reproduced with the
frozen gains for archival. They do not supply the missing later interval.

Step commands switch at 0.50 s. A pulse is applied over [3,4) s.
The sinusoid uses 0.30 Hz. Step rise is the first 10% to 90% transition.
Settling requires remaining in max(0.5 degrees, 2% amplitude) for at least
0.50 s. Steady error averages the last second for completed steps.
Step-only metrics are unset for sinusoidal commands.

RK4 substepping from 10 ms to 5 ms with the same 10 ms controller sampling
gave T03 PID max angle differences of 4.09e-9 rad yaw and 3.34e-8 rad pitch
over the common observed interval. This is comparison against a finer
integrator, not hardware validation.

Using the unrounded stored per-scenario metrics, PID reduced mean pitch RMSE
by 33.718% and T04 pitch RMSE by 70.086%, while mean yaw RMSE increased
by 0.729%. Percentages computed from the rounded table can differ slightly.
This synthetic benchmark supplies descriptive results without statistical
significance or a stability proof.
