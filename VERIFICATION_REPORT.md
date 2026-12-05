# Verification report

Python 3.14.4 and Tk 8.6 were used on Windows. No added dependencies.
In the previously executed regression run, 18 deterministic tests passed in 0.044 seconds, zero failures and skips.
They cover constant-torque closed-form agreement, zero-state equilibrium,
kinematic identities, geometry, saturation, anti-windup, metrics, export
integrity and frozen hashes. Analytical and sampled results are separate
from CAD interference or physical performance tests.

The generated reference sheet is SVG geometry. Native CAD files and
mechanical validation are outside this implementation. The benchmark
contains synthetic independent-axis simulations.

The actual Tkinter window rendered all seven modules. A 35-degree manual
pitch changed the projected model. The selected T01 simulation produced
1001 cached samples and playback advanced the timeline. Normal shutdown
was verified. No genuine screenshot was captured.
