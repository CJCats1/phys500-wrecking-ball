> Current scope: the user has removed the optional electromagnet work and
> selected the GPU wrecking-ball simulation. The original brief below is kept
> as reference; its electromagnet sections are no longer planned requirements.
> See `roadmap.md` for the active direction.

# Codex implementation brief: 3D tracked crane physics sandbox

## Goal and authority
Implement a complete C++ desktop application in Raylib, Dear ImGui, and CMake for CJ Osborne's DigiPen PHYS 500 final project. Read repository instructions first, inspect existing implementation, preserve unrelated work, and adapt incrementally if the older 2D project already exists. Build the app, verify the physics, and write reproducible mathematical documentation. Proceed through ordinary implementation decisions autonomously.

This revision supersedes the earlier 2D fixed-pivot double-pendulum brief. The final app must be genuinely 3D, including dynamics, collisions, deformable targets, camera, and magnetic vectors. Do not keep the old two-angle pendulum as the final physics under a 3D renderer.

## Selected physics stack and ownership (latest decision)
Use Project Chrono as the mechanical physics backend, Raylib for rendering/input, and Dear ImGui for UI. This is the selected library, replacing the earlier open-ended library selection. Check current official documentation and select/pin a tested Chrono release before implementing version-specific APIs. Use Chrono::Vehicle for tracked mechanisms where suitable and core Chrono bodies/joints/contact for the articulated crane and rigid wall. Flexible-body facilities may support machinery/cable components where consistent with the ownership rules below. Enable only required modules; do not introduce Chrono's renderer alongside Raylib. Document license, dependencies, CMake configuration, solver settings, and supported build environment.

The following custom simulation ownership is a project requirement, not an optional later exercise:

| Subsystem | Our implementation | Chrono role |
| --- | --- | --- |
| Wrecking ball | Lagrangian derivation; 3D state; gravity and cable-load force evaluation; numerical state advancement; rotation if relevant | Collision queries/contact infrastructure and coupling to crane machinery |
| Electromagnet | Coil field calculation; material-response model; field gradient or coenergy force/torque evaluation; reaction forces; field-vector visualization | Mechanical advancement of receiving rigid bodies and crane, and physical contact |
| Elastic cubes | Hookean spring forces, damping, stored energy, material parameters, and validation | Supporting solve/contact facilities only with an explicit, documented coupling |
| Crane machinery | Geometry, mass/inertia configuration, controllers, motor limits, drive/winch commands | Tracks, chassis, articulated bodies, joints, collision and constraint solution |
| Acceleration structures | Configuration and profiling | Broadphase, bounding volumes, narrowphase/manifolds, sleeping and contact caching |

### Custom wrecking-ball solver
Implement an independent headless wrecking-ball dynamics module with its own authoritative state, force evaluation, and numerical advancement. Derive its equations from the Lagrangian and explicitly show the first-order state. Its motion must be calculated by this module; merely spawning a stock dynamic sphere and enabling engine gravity does not satisfy this ownership requirement. Calculate gravity m*g directly, cable interaction, and any selected drag/rotational terms. Receiving a contact impulse from a library is allowed, but apply it exactly once through the custom state update and document that boundary. The attachment's mass, inertia, and velocity must affect the crane and struck objects correctly.

### Coupling feasibility gate: implement before detailed tracks
Before committing to the full application, prototype one Chrono-supported moving suspension point, the custom ball solver, and a single dynamic target. Verify an isolated pendulum swing, load reaction, and a ball-target collision. Confirm from the pinned Chrono APIs whether externally advanced states can participate in a consistent contact/constraint solve. Do not assume a particular external-state API exists.

Prefer a shared coupled solve or supported custom physics-item/solver interface that includes the ball's actual mass/inertia in the effective-mass calculation while preserving our dynamics implementation. If using partitioned integration, explicitly define step order, state synchronization, force/impulse exchange, subiterations, tolerances, and convergence. A kinematic collision proxy has infinite-mass contact behavior unless the response is corrected: setting its pose from our solver alone is not valid two-way dynamic coupling. One-way follower bodies are unacceptable.

Maintain exactly one authoritative state and one advancement path per body. Never let Chrono integrate the ball and then integrate it again ourselves, apply gravity twice, double-count support forces, or apply both a contact impulse and an equivalent penalty response. Contact/cable reactions must be passed to the opposite subsystem at the same physics step, with convergence checks. Measure energy/momentum errors in isolated coupling tests and compare timesteps/subiterations.

If the pinned backend cannot support this boundary reliably, report the specific limitation and retain the custom-ownership requirement. Investigate a supported custom coupled-solver extension or project-owned contact response for ball interactions rather than silently handing the ball simulation to Chrono. Do not claim successful coupling until the feasibility tests pass.

### Custom electromagnetic solver boundary
The field and attraction model must be implemented in project code; no canned magnet joint or hidden force-to-center behavior. For a practical model, derive and code the selected coil/material equations, gradients, and reaction torque. If Level B uses an external magnetostatic solver for calibration or reference data, state exactly what it supplies and retain project-owned runtime force evaluation and validation. Do not present externally solved fields as a field solver written by us. Apply the resulting forces/torques through the same coordinated mechanical step. Mechanical gravity integration for Chrono-owned cubes may use Chrono; this does not transfer ownership of the magnetic calculations.

Record these boundaries in docs/architecture.md and the presentation: which equations/code are ours, which collision/joint/integration facilities are provided by Chrono, and how coupling is validated. Add the coupling feasibility gate immediately after the application shell and before the single-track rig in the milestone sequence below.

## Required experience
- Drive a tracked crane with independent left/right tank controls.
- Rotate the upper cab/boom assembly, change boom elevation, and reel the hanging cable in/out.
- Swing a heavy wrecking ball into a stacked wall of individual rigid cubes.
- Place many separate Hookean deformable cubes in the same arena, with visible compression, shear, wobble, and rebound.
- Use ImGui for controls, settings, diagnostics, scene presets, and explanatory vector overlays.
- Bonus: swap the terminal wrecking ball for an electromagnet on the same crane. Pick up, carry, and release magnetically susceptible cubes using magnetic forces. Show the magnetic field and mechanical forces distinctly.

The supplied reference depicts a yellow crawler crane: two dark tracks, a boxy yellow cab with blue windows, a long narrow angled boom, and a dark ball hanging from a cable over the boom tip. Match this silhouette in a procedural low-poly model. The image is visual guidance, not an engineering drawing. Do not add a decorative cable whose path contradicts the simulated suspension. An external model is unnecessary.

## PHYS 500 obligations
Retain the original requirements: interacting massive objects; at least 2D motion (this project uses 3D); equations derived from a Lagrangian or Hamiltonian; explicit first-order state-space representation; a visible collision; a visible external controller event; and explanations of numerical methods, collision response, controller integration, and design choices. Prepare docs and a demonstration suitable for the written submission, animation recording, and class presentation. Do not claim instructor approval or guaranteed grades.

## Accuracy contract
Use SI units, double precision, meaningful mass/inertia/material parameters, and physics-generated motion. List assumptions beside results. A numerically stable approximation is not automatically a calibrated material simulation. Describe the achieved fidelity precisely and validate it with measured checks.

Prioritize mechanical correctness before the magnet bonus. Do not silently implement a fake pickup joint, an inverse-square center attraction, shape-matching animation, or prescribed ball motion and label it physically accurate. If a simplified model is available, expose its name and limits in the UI and docs. Keep higher-fidelity features behind explicit milestones, without blocking a working core crane demo.

## Coordinates and scene
Use right-handed world coordinates with +Y up, and document local forward, track sides, yaw sign, quaternion order, and torque conventions. Keep simulation math independent of Raylib's float rendering types. Use meters, kilograms, seconds, radians, newtons, newton-meters, tesla, and amperes.

Provide a flat arena with a ground plane, crane spawn, rigid cube wall, and a field of separate elastic cubes. Suggested tunable starting counts: a 6-wide by 4-high rigid wall, and 12 elastic cubes arranged away from the wall. These are scene defaults, not hard-coded physics limits. Scale counts after measuring performance. Wall blocks must be separate moving bodies, not one static wall mesh. Do not weld them together unless an explicitly optional mortar mode is selected. Elastic cubes should be free to move by default; offer an anchored elastic-target preset separately.

## Crane model and mechanics
Use procedural cuboids, cylinders, meshes, and cable segments. Track animation follows actual drive motion. Share one crane model, drive train, cab, boom, winch, and camera across attachments.

Preferred physical representation:
1. Dynamic chassis with mass and inertia, supported by physically simulated track links, rollers, idlers, and driven sprockets. A ground-support constraint is only a temporary development fixture and is not acceptable in the final full-physics test.
2. Upper assembly connected by a yaw revolute joint, driven by a bounded motor.
3. Boom connected by an elevation revolute joint, driven by a bounded motor.
4. Hanging attachment with full 3D translation and rotation, connected to the boom tip by a tension-only cable.

Model actuators as forces/torques or bounded motor constraints. Include load reaction on the boom/chassis; do not teleport the crane while claiming dynamic coupling. Report if motor limits prevent maintaining an angle or lifting a load. Include realistic bounds on boom angle, slew rate, winch length/rate, and drive force. Include gravitational and actuator work in energy accounting. Chassis tipping can be physically possible; offer reset and a separate stabilized teaching preset rather than silently freezing it.

### Tank controls
Default independent-track mapping:
- W/S: left track forward/reverse.
- I/K: right track forward/reverse.
- Holding both forward drives straight; opposite directions counter-rotate.
- J/L: upper assembly slew left/right.
- U/O: boom elevation down/up.
- Q/E: cable out/in.
- M: electromagnet power toggle when attached.
- Space: pause; N: single step while paused; R: deterministic reset.

Expose remapping or a clear on-screen legend. Release motor commands when focus is lost. Respect ImGui WantCaptureKeyboard/WantCaptureMouse; interacting with a slider or text box must not drive the crane or camera.

Differential-drive no-slip kinematics may be used to validate track sign conventions: forward speed is (vR+vL)/2 and yaw rate is (vR-vL)/trackSeparation, subject to the stated coordinate convention. These are idealized reference relations, not the motion update. A tracked vehicle executing a skid turn requires lateral slip; calculate motion from track-ground contacts, friction, joint constraints, and drive torques. Detailed track-link simulation is required for the final full-physics test.

### Full-physics test: latest user requirement
All mechanically relevant moving components must participate in the dynamics. Inputs command bounded actuator torques/forces, not transforms or guaranteed velocities. The machine should accelerate, brake, coast, slip, swing, resist loads, and tip according to its mass distribution and contacts. Setting a target angle or speed is allowed only through a force-limited controller. Do not make the base kinematic, freeze its orientation, prescribe track motion, or artificially suppress load reaction in this mode.

Build each track as a closed chain of rigid shoes connected by hinge constraints, with contact against the ground, rollers, idler, and sprocket. Include roller/sprocket rotational inertia and bearing joints, an idler tensioning mechanism, and finite engine/motor torque plus braking. Sprocket teeth can use simplified collision geometry or a documented engagement constraint that transmits consistent force and torque; no conveyor texture or forced shoe position may substitute for propulsion. Ground traction must emerge from contact forces. Resolve the loop and tension without inconsistent hard constraints. Filter adjacent-link collision appropriately, but preserve nonadjacent self-contact where necessary. Validate one track assembly before duplicating it.

Upgrade the idealized cable milestone to a segmented massive flexible cable for the final full-physics scene, with tensile/stretch and bending behavior or explicitly derived inextensibility constraints, gravity, slack, and relevant obstacle contacts. A cable cannot transmit compressive axial force like a rigid bar. Winch payout/retraction must account for cable material entering/leaving the simulated span, momentum and energy transfer, drum radius, torque, and limits; do not remove or insert segments with unexplained energy jumps. An ideal massless unilateral cable remains a useful reference test, not the final detailed rope model. Electrical leads may remain visual if their mechanical effects are explicitly neglected as insignificant.

Use uniform near-Earth gravity F=m*g on every massive component/node, including shoes, rollers, boom, rope, and attachment. Apply the corresponding mass/inertia and moments. Pairwise planetary gravitation is unnecessary at this scale. Magnetic force must come from the documented field/material model and couple reactions into the same dynamics; no hidden attraction or attachment joint. Level A remains an educational approximation; realistic steel pickup requires the Level B validation described below.

Libraries are authorized for broadphase, spatial partitioning, bounding volumes, narrowphase/contact geometry, linear algebra, and robust rigid-body contact/joint solving. AABB/OBB overlap alone is not a full contact response: obtain appropriate contact points, normals, penetration/separation, and manifolds. Use conservative broadphase bounds and CCD candidates so optimization cannot discard real impacts. Spatial hashes, sweep-and-prune, or dynamic AABB trees may be selected based on measured workload.

Prefer a mature rigid-body solver for the numerous closed-loop track constraints if it materially improves reliability. Verify its current documentation, license, precision configuration, supported joints, and extension interfaces. Keep custom spring and magnetic forces under project control, with forces/torques applied before solver steps and reaction/coupling implemented consistently. Document the library's integration/contact method and reproduce its governing equations in the course writeup. Do not call a standard rigid-body solver unphysical merely because it is a library; equally, do not claim physically validated behavior merely because a library runs without exploding.

Add verification for track loop closure and drift, sprocket torque-to-track-force response, traction limits, braking/coasting, obstacle climbing, opposite-track skid turns, load-induced chassis/boom motion, tipping threshold, rope sag/slack/tension, and winch work. Measure constraint error and performance with the full track/rope/body counts. Sleeping, contact islands, cached manifolds, and broadphase acceleration are encouraged; validate that wake-up and timestep choices preserve the observed outcomes. Never silently downgrade to kinematic tracks to meet a framerate target.

Deliver a single-track rig first, then coupled tracked chassis, then boom/winch/load, then rigid wall and elastic cubes, then electromagnet. This is a substantial articulated-mechanics simulation; track, rope, and electromagnetic validation may require separate development iterations. Maintain working milestones and clearly report incomplete fidelity rather than substituting animation.

### Boom and cable
Expose boom angle target and motor torque limits in ImGui. Winch input changes commanded cable length at a finite rate. Never directly set the attachment position. Permit 3D swing caused by driving, turning, boom motion, and impacts.

Begin with a unilateral cable constraint between the boom tip and an attachment point: distance <= commandedLength, nonnegative tension, no compression. Include the commanded length velocity in a taut cable's velocity constraint, and distinguish slack from taut. Document tension solve, winch work, and slack-to-taut energy loss. Implicitly assume negligible cable mass and no cable/obstacle contact for this initial model. Draw this idealized cable straight when taut; slack visualization must be labeled cosmetic if it does not simulate rope segments. A segmented massive rope is optional later and requires its own derivation and collision/stability checks.

Do not reuse the old rigid two-link pendulum as a cable that can push. Attachment offsets require correct torque r cross F. Use a sphere inertia for the ball and an appropriate cylinder/assembly inertia for the magnet.

## Rigid wall and contact
Implement sphere-box, oriented box-box, and ground contact with stable normals, contact points, friction, rotational response, and appropriate restitution. Support crane-ground and crane-cube collision with simplified compound collision shapes. Use a broadphase such as a spatial hash or AABB tree. Adjacent articulated crane pieces need collision filtering.

Use a documented iterative rigid-contact/joint solver with warm starting where appropriate. Explain impulse resolution separately from continuous forces. Set stopping and iteration criteria; expose penetration and joint-error diagnostics. Use swept tests/CCD where needed for the fast ball and thin target surfaces. Do not allow the ball to tunnel through a wall at verified default maximum speeds.

Rigid cubes can fall, rotate, stack, and transfer momentum. Initialize stacking with small consistent tolerances and allow a settling phase. Sleeping may optimize settled objects, but force/torque, collision, cable loading, and magnet actuation must wake relevant bodies.

## Hookean deformable cubes
Each elastic cube is a volumetric 3D mass-spring body, not a rigid cube with a scale animation. Start with a 3x3x3 or 4x4x4 node lattice per cube, depending on measured performance. Include structural, face-diagonal shear, and body-diagonal connections, selected without duplicate springs or unintentional directional bias. Expose stiffness and damping presets and display their units. Distribute a specified total mass across nodes; document boundary/interior weighting and resolution changes.

For spring i-j, let d=rj-ri, ell=|d|, n=d/ell. Force on i is:
F_i = [k*(ell-ell0) + c*((vj-vi) dot n)]*n, and F_j=-F_i.
Guard degenerate lengths. Spring potential is 0.5*k*(ell-ell0)^2. Damping is an explicit nonconservative term.

Surface rendering must follow the actual nodes. Triangulate the boundary consistently and update normals. Use real surface triangle contact or another documented volumetric-contact representation; collision only with sparse node spheres is insufficient if it lets the ball pass between nodes. Distribute surface forces with barycentric weights and conserve resultant force/torque. Support ball-soft, soft-ground, rigid-soft, and soft-soft interactions so cubes can collide rather than overlap. State any remaining self-collision limits.

A spring lattice is a discrete Hookean network, not automatically isotropic continuum elasticity. Do not label a stiffness slider Young's modulus without deriving/calibrating its connection to the lattice. Validate small-deformation response and sensitivity to resolution. Large compression can cause folding/inversion: bound verified operating conditions and show strain diagnostics. If adding an inversion barrier or volume energy, derive it and identify its nonlinear contribution. Do not conceal arbitrary restoration forces. Fracture, permanent dents, and plasticity are out of scope initially.

## Shared attachment modes

### Magnetic attachment visual reference
The second reference shows a yellow circular scrap-lifting electromagnet with a cylindrical upper housing, broad lower pole face, short suspension, and electrical lead. Use this attachment silhouette on the original tracked crane. Retain the first reference's crawler chassis and boom rather than copying the second machine's wheeled excavator base. Keep the variable-length winch cable, adding only a short local hanger and a cosmetic electrical lead. Normal opaque rendering plus an optional transparent/cutaway housing should reveal the coil, core, and internal field arrows. Choose and document an actual coil/pole/core arrangement; do not treat the entire disk as an isolated magnetic pole. Visualize return flux as well as working-gap flux.

Use an attachment interface with geometry, collision shape, mass/inertia, cable anchor, and optional electromagnetic force generation. Wrecking-ball and magnet modes preserve the same crane model and controls.

Switch attachments only when paused or through an explicit reset/reinitialize operation; require release of carried loads first. Explain that an instantaneous mass/inertia substitution is an editing operation, not a physical conservation event. Preserve cab/boom/base pose when practical, clear stale contacts and caches, and resolve overlap before resuming. The magnet bonus must not replace the whole crane.

## Electromagnet bonus: separate fidelity levels
The intended demonstration is an energized suspended lifting electromagnet attracting susceptible cubes, carrying a load, and releasing it when current decays. Mark steel/ferromagnetic cubes clearly; ordinary elastic toy blocks need not be magnetic. Magnetic material assignment and elastic behavior are independent properties. Initial magnet targets should be rigid steel cubes; coupled magnetoelastic solids are a later extension.

### Field visualization
- Draw 3D B-field arrows and optional streamlines inside and around the electromagnet, with clipping/cutaway/transparent housing controls so internal vectors are visible.
- Arrows show local B direction; color/length encode |B| with a labeled tesla scale. Normalizing for readability must be clearly indicated.
- Draw mechanical force arrows in a separate style and legend, labeled newtons. B direction is not generally force direction.
- Show coil current direction, current in amperes, pole orientation, and the selected model.
- Transform field samples through the magnet's moving pose correctly.
- Keep samples/streamlines bounded and cache at a lower update rate if necessary without changing force integration accuracy silently.

### Level A: physically motivated educational approximation
Compute the applied field of an explicit finite coil or set of circular coil turns with Biot-Savart numerical integration. Resolve finite wire geometry or restrict samples outside conductors; do not introduce an unreported singularity clamp. This air-core field is not an iron-core industrial lifting magnet.

For small, weak, isotropic linear magnetic targets in a slowly varying applied field, an induced-dipole model can use an effective polarizability alpha, U=-0.5*alpha*|B_applied|^2 and F=0.5*alpha*grad(|B_applied|^2). Derive alpha, units, validity, and demagnetization approximation. Do not extrapolate this equation into near-contact saturated steel and call the result accurate. Compute gradients consistently and validate finite-difference convergence. Small isotropic induced dipoles have no independent alignment torque in this model; finite/anisotropic bodies need an energy-consistent torque model.

This level may demonstrate field structure and approximate attraction, but must be labeled as limited. Do not quietly increase susceptibility/current until steel lifting appears plausible. Any schematic pickup mode is separate and cannot satisfy the validated physical-lifting milestone.

### Level B: validated steel lifting model (required before claiming realistic steel pickup)
Use a resolved or externally precomputed magnetostatic model of the actual coil/core/load geometry with nonlinear steel B-H behavior, finite air gaps, and saturation. Select and document the solver and material data rather than inventing them. FEMM is a possible source for axisymmetric reference cases, but its 2D/axisymmetric results do not directly solve arbitrary 3D cubes and configurations. An axisymmetric calibration load must match its actual modeled geometry.

Obtain force/torque from magnetic coenergy derivatives at controlled current or Maxwell stress integrated on an appropriate enclosing air surface. Account for relative orientation, gap, load size, and nearby susceptible bodies within the declared validity range. A precomputed table can support real time if interpolation, units, valid ranges, and errors against the reference solver are documented. Arbitrary multi-cube configurations require corresponding modeling; do not sum isolated steel-pickup tables and label interactions accurate.

Couple mechanical reactions to the magnet, cable, boom, and chassis. For isolated pairs, enforce equal/opposite force and consistent moment balance; don't pull only the cube. Physical contact and friction transfer load at the pole face. Do not weld a cube to the magnet to fake holding strength. A clearly labeled optional gameplay latch can exist separately after physical pickup works.

Use either prescribed current with an explicit ideal-source assumption or a documented circuit model V=R*I+d(lambda)/dt; L*dI/dt is only valid under its stated inductance assumptions. With variable gaps and nonlinear cores, a constant L model is an approximation. Show power/current limits and account for source work. Releasing may assume negligible remanence in a simplified soft-magnetic model; label that choice. Validate that magnetic force can exceed weight at the demonstrated gap and that overload causes slip/drop according to contact and field forces.

If a field solver or material dataset is unavailable, finish Level A and report Level B as unverified/incomplete. Do not fabricate force tables, validations, or a physically accurate claim.

## Derivation and state-space documentation
Write docs/physics.md with the implemented coordinate conventions, masses, inertias, springs, constraints, actuator laws, contact method, and exact numerical parameters.

Start from L=T-V with rigid-body kinetic terms 0.5*m*|v|^2 + 0.5*omega^T*I_world*omega, node kinetic terms, gravity, and spring energy. Define generalized coordinates, constraints, and nonconservative forces explicitly. Derive the constrained Euler-Lagrange equations, then give the precise first-order representation and constraint solves used in code.

For each rigid body, provide position, unit orientation quaternion, linear velocity, and world angular velocity; derive quaternion evolution with the stated multiplication convention. Include gyroscopic terms in angular acceleration. For elastic nodes use dr/dt=v and m*dv/dt=sum(F). For joints/cable give constraint Jacobians, complementarity conditions, velocity targets, and stabilization. Explain discrete contact impulses as state jumps, not smooth ODE terms. Distinguish physical spring/contact damping from numerical stabilization. Include commanded winch length and circuit state if dynamic.

For a prescribed crane subsystem used in an early milestone, derive moving-anchor effects and external work explicitly; identify which reactions are excluded. The final dynamically coupled version should not retain that limitation silently.

Write docs/magnetism.md for equations, sources, assumptions, field/force distinctions, material data, fidelity levels, and verification. Include references:
- FEMM manual: https://www.femm.info/doku/lib/exe/fetch.php?media=upload%3Afiles%3Amanual.pdf
- Nonlinear magnetic materials: https://ansyshelp.ansys.com/public/views/secured/electronics/v261/en/subsystems/Maxwell/Content/Maxwell/NonlinearMaterials.htm
- Magnetic stress force reference: https://doc.comsol.com/6.3/doc/com.comsol.help.models.acdc.force_calculation_02_magnetic_force_bem/force_calculation_02_magnetic_force_bem.html

## Integration, performance, and stability
Use a fixed physics step and accumulator, independent of rendering. Choose an integrator/constraint solver suitable for rigid contacts plus stiff elastic networks. An implicit spring step or carefully verified substepping is preferred to blindly using explicit RK4 at an arbitrary step. Document operator splitting, solve order, tolerances, and actual accuracy. Integrate coupled loads consistently; applying each subsystem's reaction a frame late is unacceptable without an explicit error study.

Set maximum catch-up work and show overload/dropped-time diagnostics. Do not hide frame-dependent physics. Bound UI stiffness/current/drive settings to verified ranges. Single step advances exactly one full physics tick including substeps. Pausing freezes simulation time, not camera/UI operation.

Use broadphase, sleeping, bounded trails, and batched/efficient mesh updates. Show timings, body/node/contact counts, constraint errors, maximum strain, peak cable tension, drive effort, and energy/work diagnostics. Disable magnetic visualization independently from magnetic physics.

## ImGui and camera
Use Dear ImGui with a maintained Raylib integration such as rlImGui, pinning compatible dependency revisions after checking current upstream documentation during implementation. Provide CMake dependency/build instructions, including offline-installed options.

Keep the main control panel fixed/docked by default and independently collapsible. Include:
- Attachment selector, magnet toggle/current, boom angle and winch length targets.
- Drive/actuator limits and current track commands.
- Rigid wall and elastic-field counts, reset/rebuild buttons, seed, material presets.
- Spring stiffness/damping, friction/restitution, timestep/substeps within safe bounds.
- B arrows/streamlines, force arrows, wireframe, collision shapes, constraints, trails.
- Pause/reset/step, deterministic demonstration, and diagnostics.

Changing counts, rest geometry, attachment mass, or topology is a paused/rebuild operation with clear feedback. Do not overwrite live node positions when adjusting stiffness.

Provide orbit, pan, zoom, crane-follow, and reset camera. Default view includes crane and target field. Reserve mouse gestures for camera and avoid conflicts with ImGui widgets. Camera input never changes the simulated physical state.

## Implementation milestones
1. Build Raylib/ImGui shell, 3D procedural crane, camera, and a separate headless physics library.
2. Implement rigid bodies, ground support/contact, articulated boom/cab, tracked drive, cable, and wrecking ball. Verify control signs and load response.
3. Add the stacked rigid wall and stable ball impacts.
4. Add one volumetric Hookean cube with surface collision and measured stability; scale to the default elastic-cube field and soft-soft contact.
5. Finish settings, diagnostics, deterministic demo, derivations, and recording instructions. This is the core deliverable.
6. Add shared electromagnet attachment and Level A field visualization/approximate attraction.
7. Implement and validate Level B lifting if resources permit. Report its achieved fidelity separately from the core project.

Do not abandon the working core to implement a full electromagnetic solver first. Do not stop after scaffolding or this plan: implement and verify each deliverable.

## Verification and acceptance
Add meaningful headless physics checks:
- Rigid free fall, inertia, quaternion normalization, and angular response against analytic cases.
- Track commands: straight, reverse, and opposite-track turning with correct signs.
- Joint limits, motor force limits, boom load response, and cable slack/taut behavior. Cable never pushes.
- Winching changes suspended motion through tension and does measurable work; no teleportation.
- Sphere/box and box/box contacts, friction, stable wall settling, collision reaction balance, and fast-ball tunneling checks.
- Springs at rest, equal/opposite forces and moment balance, dissipative damping, free oscillation frequency, static compression response, and resolution sensitivity.
- Ball-soft contact reacts on both objects; cube surfaces prevent obvious pass-through; multiple elastic cubes collide and remain finite.
- Conservative energy/momentum checks only in isolated scenarios with external supports/actuators/contact dissipation disabled as appropriate.
- Compare dt and dt/2 for measurable outputs and replay a fixed input schedule under different render rates.
- Magnet: coil axial field against an analytic loop case, symmetry, field/gradient convergence, zero-current response, correct polarity behavior for induced targets, force/coenergy consistency, and pair reaction balance.
- Level B: reference force-vs-gap/current/orientation comparisons, lift/hold/overload/release cases, and measured interpolation errors. Document the exact validated geometry/material/configurations.
- Mode switching cannot leave stale attachment constraints or hidden carry joints.
- UI capture prevents unintended driving/camera movement.

Run a sustained deterministic crane/wall/elastic collision scene and report duration, step, peak errors, and timings on the available hardware. Inspect visually when possible; state visual limitations if no display is available. Never invent test outcomes or performance numbers.

Suggested layout: src/{app,physics,crane,rigid,softbody,collision,magnetism,rendering,ui}, tests/, docs/, CMakeLists.txt, README.md. Keep architecture compact and adapt to the existing repository. Avoid a black-box physics replacement that makes the required derivation unrelated to the actual animation.

Completion report: summarize implemented core behavior, magnet fidelity achieved, exact configure/build/run commands, measured verification results, limitations, and the short classroom-demo sequence. Supply docs/physics.md, docs/magnetism.md, docs/presentation_outline.md, and screen-recording instructions. Produce an animation only if actually recorded.
