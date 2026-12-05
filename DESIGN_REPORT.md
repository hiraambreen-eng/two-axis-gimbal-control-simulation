# Design report

GC-001 revision A uses a right-handed world frame with Z vertical.
The fixed base sits at Z = 0–5 mm. The yaw platform is at 8–13 mm and
the yoke crossmember at 13–18 mm. Uprights extend from 18 to 58 mm.
The pitch datum is (0, 0, 48) mm. Its axis follows yaw-rotated local Y.
The optical axis is local +X.

| Component | Nominal geometry, mm | Interface |
| --- | --- | --- |
| B01 base | 70 × 70 × 5 | Ø4.5 at X and Y = ±27, yaw Ø8 |
| Y01 yaw platform | Ø56 × 5 | Coaxial Ø8 yaw |
| Y02 crossmember | 20 × 60 × 5 | Centered XY |
| U01/U02 uprights | 20 × 5 × 40 each | Centers Y ±27.5, pitch bore Ø6.2 |
| C01 camera envelope | 40 × 40 × 30 | Centered pitch axis, conceptual shaft Ø6 |

The radial bore clearance is 0.1 mm, a geometric difference only. The
base-to-platform axial gap is 3 mm, and upright-to-camera clearance is
5 mm per side. The camera half diagonal in its pitch plane is 25 mm.
The conservative vertical clearance is therefore 48 − 25 − 18 = 5 mm.
Transforming all pitch-plane corners from −60° through +60° in 1°
increments gave 5.000064 mm as the minimum sampled vertical clearance.
This sweep compares idealized envelopes. It excludes fasteners, actuators,
cables, fits, tolerances and flex.

Candidate structure material is aluminium 6061-T6. The 120 g camera is
a uniform cuboid for the payload inertia reference. Its pitch inertia
is 2.5e-5 kg·m². The BOM contains conceptual items without supplier
identifiers. Future CAD work should retain these datums and add bearing,
fastening, cable, actuator and installation interfaces before interference
analysis or manufacturing preparation.
