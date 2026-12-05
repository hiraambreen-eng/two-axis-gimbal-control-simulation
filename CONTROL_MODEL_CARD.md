# Control model card

Rotation is Rz(yaw) Ry(−pitch), so positive pitch raises the boresight.
The homogeneous transform uses millimeter translation at the pitch datum.
The inverse uses atan2(y,x) and atan2(z,hypot(x,y)) and rejects vertical or
out-of-limit targets. Internally angular states use radians. Yaw is bounded
at ±90° and pitch at ±60°.

The independent plants follow J q'' + b q' = applied torque + disturbance
+ imbalance torque. Yaw J/b are 0.0003 and 0.0008. Pitch J/b are 0.00007
and 0.0003 in SI units. Pitch imbalance is −m g e cos(q). For 2 mm offset
at zero pitch this is −0.0023544 N·m. These are assumed lumped parameters.

Derivative acts on measured velocity. PID conditionally integrates only
if the candidate command fits or the error pushes inward. Applied torque
is limited to ±0.060 N·m yaw and ±0.025 N·m pitch. RK4 evaluates gravity
at each stage, holds torque per 10 ms interval and stops a trajectory
when a sampled joint angle exceeds its allowed range.

The model omits coupling, gyro effects, backlash, nonlinear friction,
motor electrical behavior, flexibility, delays, IMU feedback, airframe
motion and aerodynamics. A limit violation ends the simulation. Impacts,
mechanical stops and hardware performance are outside the model.
