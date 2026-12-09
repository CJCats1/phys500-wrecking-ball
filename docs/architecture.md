# Current architecture: tracked crane / custom-ball prototype
The default desktop app is a dynamically coupled tracked crane and rigid wall.
Earlier rigs remain available as scenes; this is not yet the full brief's
massive-rope, detailed suspension, elastic-cube completion.

## Ownership
Project-owned ball: one authoritative double-precision position/velocity state.
The custom ball is not registered as a Chrono body or collision proxy. Project
code evaluates gravity, tension-only cable response, normal contact impulses
and numerical advancement. Chrono never integrates it or adds gravity to it.
It is a frictionless center-attached spherical/particle model with no relevant
independent spin. There is no second advancement or duplicate contact force.

Chrono 9.0.1 owns hull, shoes, wheels, cab, boom and rigid-block states, gravity,
inertia, gyroscopic dynamics, joint/contact solution and numerical advancement.
Project code owns geometry/mass configuration, collision filtering and bounded
actuator controllers. Every motor torque has its opposite reaction on the
receiving hull/cab in the same substep. Tracks are closed dynamic hinge loops,
with collision-driven toothed engagement in twin mode; no vehicle pose update
uses differential-drive kinematics.

Raylib renders actual mechanical poses and the custom ball state. Dear ImGui
provides controls/diagnostics. No Chrono renderer is enabled.

## Coupling boundary
The project-owned ball/OBB contact response uses receiving-body mass and world
inertia, applying equal/opposite linear/angular impulses before the next Chrono
step. Cable impulses similarly react on the boom at its actual moving tip.
This is the brief's project-owned response fallback, not an infinite-mass proxy.

The coupled step is a documented sequential split, not a shared globally
converged cable/hinge/contact solve. Custom impulses enter the same substep;
Chrono resolves machinery constraints afterward, followed by the custom ball
drift. See mounted_crane.md for exact order and measured residuals. The
airborne horizontal center-of-mass check passes to floating-point precision.
Broader angular-energy/timestep/load-envelope studies remain pending.

The earlier ChPhysicsItem extension route was investigated but is not used.
No unsupported external-state contact API is assumed.

## Code map
- src/physics: independent ball state and reference gravity/integration.
- src/coupling: project finite-mass cable and sphere/OBB impulse response.
- src/track/rig.h: base machinery, geometry, drive torques, and separated
  applyDrive/integrate boundaries for same-step mounted-crane reactions.
- src/crane/mounted.h: dynamic cab/boom, custom ball, wall, force-limited
  controllers and coordinated step. No body teleports implement winching.
- src/app/track_main.cpp: current desktop app, model rendering, camera, UI,
  fixed-substep accumulator, explicit slow motion and headless/smoke modes.
- src/scene/lab.h and src/app/main.cpp: original fixed-stand coupling lab,
  retained as coupling_lab rather than replaced.
- tests: reference equations, coupling, fixed track, traction, chassis,
  mounted crane/loaded driving and airborne reaction checks.

Both wrecking_ball and track_rig launch the current app. --chassis, --single and
--bench select earlier rigs. Dependencies, licenses and exact source pins are
in dependencies.md.

## Remaining fidelity
The cable is massless and ideal; a massive segmented cable, rope obstacle
contact, drum inertia/torque and material/momentum transport are pending.
Intermediate rollers and a moving idler tensioner remain pending.
Volumetric elastic cubes, soft collision are pending.
Custom ball/vehicle wheel contacts use enclosing OBB proxies; engine wheel/
track/wall interactions use the actual cylinder/tooth shapes.
Ball tangential friction and CCD are absent. No continuum elasticity, full-system energy accuracy or final-project completion
claim is made.


## Preferred GPU branch and elastic milestone

The user's current preferred executable is `gpu_full_crane`. It uses a
project-owned, single-precision GPU positional rigid/contact solver rather than
the Chrono/custom-ball boundary described above. Those older executables and
their ownership descriptions remain valid as references, not as descriptions
of the GPU implementation. Both pendulum modes, the rigid wall, and GPU
volumetric spring cubes share authoritative GPU buffers. Elastic prediction
uses eight force-based symplectic substeps; four interleaved surface-contact
passes exchange reactions with the rigid bodies during each rigid step.
CPU readback serves rendering/diagnostics, not a second advancement path.
Details and measured checks: [GPU elastic cubes](gpu_elastic_cubes.md).

The original brief's detailed suspension, massive cable, bounded GPU motors,
double precision, complete contact convergence and calibrated-material claims
remain outstanding. The GPU spring-field
implementation is a verified prototype advancement, not completion of the
entire accuracy contract.
