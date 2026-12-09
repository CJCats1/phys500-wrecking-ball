# Current project direction and next steps

The user has selected the fully GPU-based simulation as the preferred working
version. The supplied implementation brief remains the reference specification;
its older Chrono choice does not override the user's newer GPU preference.
The CPU/Chrono and GPU-track hybrid versions remain available for comparison.

The next unfinished numbered feature milestone was volumetric Hookean cubes.
That GPU prototype is now implemented: 3x3x3 spring bodies, node-driven surface
meshes, a twelve-body field, free/anchored variants, two bounded material
presets, body/ball/soft contacts and measured force/material/coupling checks.
See `gpu_elastic_cubes.md`. Both pendulum modes remain available.

Next core work is consolidating settings, diagnostics, mathematical derivations
and a reproducible classroom recording, while resolving/documenting the
remaining numerical limits. In particular, lattice resolution sensitivity,
complete soft-surface/box contacts, high-speed CCD and large-deformation/self-
collision robustness remain unfinished validation work. The supplied brief's
massive rope, bounded GPU actuator dynamics and detailed articulated track
suspension also remain separate fidelity gaps; the working GPU prototype must
not be presented as satisfying those requirements merely because it is stable.

The classroom-demo/settings milestone includes a guided physics-tick schedule,
grouped settings, trail/constraint overlays, screenshot capture, CSV measurements
and a verified twelve-second MP4 export. See `gpu_demo.md`.

The current scope is the wrecking ball: single-ball and double-pendulum modes,
tracked crane controls, rigid wall, elastic targets and the guided recording.
The optional electromagnet work has been removed at the user's request.
Next work should improve and validate these mechanical demonstrations.

## Expanded demolition targets

Selectable panel-house, foam-wall and soft-tower layouts now reuse the GPU
rigid-panel and volumetric-spring solvers. They retain the 24-rigid-target and
12-soft-body budgets. House panels are held by breakable positional/orientation connections; collapse
means disconnected separate pieces, not material fracture. Next fidelity work remains mechanical/contact validation.
