# Implemented reference physics

This file describes the independent reference module and original fixed-stand
lab. The current tracked assembly and exact controller/coupling equations are
in chassis.md and mounted_crane.md.
SI units, double precision, right-handed coordinates, +Y up.
Ball mass: 500 kg; uniform gravitational acceleration: (0,-9.81,0) m/s².
State: position r and velocity v in three dimensions. Rotation is omitted in this
reference particle fixture; this is insufficient for the final contact model.

L = m v·v/2 - m g y. Euler–Lagrange gives m r'' = (0,-mg,0)+F.
First-order form: r'=v, v'=(0,-g,0)+F/m.
Semi-implicit Euler: v[n+1]=v[n]+h a[n], r[n+1]=r[n]+h v[n+1].
External impulses change velocity by J/m exactly once.

The reference massless cable has C=|r-a|-l<=0. With n=(r-a)/|r-a|,
the radial velocity is n·(v-a')-l'. At the limit, an inward impulse
m max(0,radial velocity) removes outward motion. Position projection removes
overshoot and is numerical stabilization, not a physical force. Reported impulse/h
is an average constraint tension. Slack produces zero tension.
The prescribed anchor excludes machinery reactions and supplies/removes external
work; no coupled-energy conservation claim is made. Retraction can remove energy
through the impulse and projection. A physically accounted winch is pending.

## Chrono coupling lab
The lab uses a project-owned sphere/OBB contact response, allowed as the
fallback in the brief. No sphere body, collision proxy, stock integration or
gravity is registered in Chrono for the ball. Chrono owns the receiving bodies.

For a receiving body, contact point offset r and world normal n, the scalar
inverse effective mass is 1/M + (r cross n)^T I_world^-1 (r cross n).
Add 1/m for the ball. Apply equal/opposite J and r cross J to linear and angular
velocities exactly once. Central elastic contact uses
J=-(1+e) v_relative_normal / effectiveInverseMass when approaching.
Ball rotation and tangential contact/friction are omitted in this initial lab.
Contact candidates are a bounded direct scan of 24 oriented boxes; there is
no broadphase or CCD yet, so this is not the fast-ball acceptance scene.

Cable C=distance-length<=0 uses the same effective mass at the moving boom tip.
J=max(0,(relativeRadialSpeed-lengthRate+C/h)/effectiveInverseMass).
Apply -Jn to the ball, +Jn and its moment to the boom. Eight alternating cable
and ball-contact passes are used. Reactions enter the same substep, before
Chrono resolves its hinge and wall contacts. This sequential split does not
jointly iterate Chrono's hinge constraints with the custom cable and contacts.
Its errors must be measured; it is not an exact shared complementarity solve.

Substep order:
1. Command length change, bounded to [1.5,4.5] m.
2. Kick custom ball velocity with gravity.
3. Eight cable/contact impulse passes at current geometry.
4. Apply bounded boom motor torque.
5. Chrono DoStepDynamics(h): machinery gravity, NSC contacts, hinge, integration.
6. Drift the ball once with its new velocity.

The rendering accumulator advances 1/120 s ticks, each with five 1/600 s
substeps. Catch-up is capped at 12 ticks/frame; discarded time is displayed.
Single-step advances one entire tick. Paused simulation clears the accumulator.

Lab geometry: boom 5 x 0.35 x 0.35 m, density 800 kg/m³ (490 kg).
Its hinge axis is world +Z. PD controller target 0.6 rad, stiffness 240000
Nm/rad, damping 24000 Nm·s/rad; total torque clipped to ±135000 Nm.
A static test stand receives hinge reactions. It is not a dynamic chassis.
Wall: 24 blocks of side 0.72 m and density 500 kg/m³ (186.624 kg each),
0.735 m center spacing; friction 0.65, restitution 0.05. Chrono PSOR uses
80 iterations. Ball radius 0.65 m, mass 500 kg, normal restitution 0.1.
Cable starts at 3 m. Winch length-rate input is ±0.5 m/s; no massive rope or
drum/source-work model is claimed. Ground-ball normal reflection uses e=0.1,
with no tangential friction. Parameters are a lab example, not calibrated steel.

The strengthened boom controller uses four times the original proportional gain,
twice its damping and three times its torque limit. U/O torque assist is ±40000 Nm.


## GPU Hookean lattice extension

The preferred GPU scene now adds actual 3x3x3 volumetric spring bodies. Its
Lagrangian, first-order state, central Hookean/damping force, mass distribution,
substep order, barycentric contact effective mass and measured checks are in
[gpu_elastic_cubes.md](gpu_elastic_cubes.md). These equations describe the
implemented spring force evaluation, rather than a scale-animation surrogate.
The earlier Chrono/custom-ball derivation above still describes that reference
implementation. GPU contact projections, ideal motor constraints and single
precision are separate approximations and must be identified in the presentation.
Changing a stiffness preset changes stored energy without changing node poses;
that parameter change is external work, not a conservative trajectory.
