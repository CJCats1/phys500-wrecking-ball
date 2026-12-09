# GPU elastic-cube milestone

The next unfinished numbered milestone in the supplied brief was the volumetric
Hookean cube and elastic field. This implementation extends the preferred
`gpu_full_crane` app; the earlier CPU/hybrid experiments have since been removed from the working tree. It does
not certify the GPU prototype as meeting the brief's separate double-precision,
bounded-actuator, detailed-track, massive-rope, or final accuracy requirements.

## Try it

Run `./build/gpu_full_crane` and press Space. Twelve green elastic cubes fall
and settle beside the rigid wall. Pause and choose **Elastic impact demo** for
a lower-boom, three-cube scene: the ball strikes one free cube while two other
cubes collide and stack. Press Run to see compression, wobble and rebound.
**Full field** restores the twelve-cube arrangement.

While paused, **Elastic cubes** selects 0–12 bodies. **Anchor cube bottoms**
fixes each cube's bottom nine nodes at the floor; free bodies are the default.
These controls rebuild the entire scene and keep it paused. Pendulum switching
and Reset preserve the selected elastic configuration. Both single and double
pendulum modes are supported. **Spring material** changes stiffness/damping
without resetting positions. **Soft** is 2000 N/m and 10 N s/m; **Firm** is
4000 N/m and 18 N s/m. The surface wireframe follows actual node positions.

The panel shows sampled maximum spring strain, spring energy, minimum signed
cell-volume ratio and inverted tetrahedron count. Large folding is outside
the validated small-deformation material regime. No hidden shape restoration,
inversion barrier or plasticity is applied.

## Discrete material model

Each 1.2 m cube contains a 3×3×3 volumetric lattice, including its interior node.
Node spacing is 0.6 m. Total mass is 80 kg, distributed uniformly: 80/27 kg per
node. Anchoring changes mobility, not the stated mass distribution. Neighbor
links include all structural, face-diagonal shear and body-diagonal connections:
54 + 72 + 32 = 158 unique springs. Each endpoint gathers its force independently;
this is not two physical springs. Energy is summed once per unordered pair.

For d=x_j−x_i, l=|d|, n=d/l, rest length L:

F_i = [k(l−L) + c(v_j−v_i)·n] n,  F_j = −F_i.

V_s = ½ Σ_pairs k(l−L)²,  T = ½ Σ_i m_i |v_i|².

The Lagrangian is L=T−V_s−Σ_i m_i g y_i. The first-order state is (x_i,v_i):

ẋ_i=v_i,  m_i v̇_i=m_i g+Σ_j F_ij.

Axial damping is nonconservative. Its isolated power is
−Σ_pairs c[(v_j−v_i)·n]² ≤ 0. Central spring/damping pairs have equal and
opposite forces and zero resultant moment. This discrete network has cubic
symmetry; it is not a calibrated isotropic continuum. The stiffness controls
are spring constants, not Young's modulus. Lattice resolution remains fixed;
a continuum or resolution-convergence claim has not been established.

## Integration and coupling

The rigid timestep remains 1/240 s. Spring prediction uses eight symplectic-Euler
substeps of 1/1920 s: kick velocity from current spring/damping/gravity forces,
then drift position. The two bounded presets have been tested; arbitrary
stiffness is not exposed. Each node has one GPU state and receives gravity once.

Four elastic contact passes are interleaved with the 24 rigid solver iterations.
Contact records are computed from a shared snapshot, then gathered into separate
node output buffers and into the authoritative rigid bodies. Barriers separate
record generation, node updates, and rigid updates. The final crane/cable solve
and velocity reconstruction include the same-step elastic reactions. Elastic
velocity is predicted velocity plus (corrected position−predicted position)/h;
it is not reconstructed from the average of eight spring drifts. This avoids
losing half the gravitational acceleration during substepping.

For a sphere contacting a surface triangle, closest-point barycentric weights
β_i distribute the response to its three nodes. The positional effective
inverse mass is the rigid contact inverse mass plus Σ_i β_i²/m_i. Opposite
corrections are applied to the rigid body and nodes; the receiving rigid body
also receives the contact moment through its world inverse inertia. Barycentric
weights preserve the contact point and resultant moment geometrically. The
measured reaction test checks linear balance; angular balance has not received
a separate measured convergence study.

The surface has 48 consistently wound triangles per cube. Rendering recomputes
face normals from node positions. Ball/soft contact uses these actual triangles,
not isolated node spheres. Rigid box/soft contact uses volumetric node samples
against expanded oriented boxes. Soft/soft contact tests a source node against
the target's triangulated convex envelope and distributes the opposite response
barycentrically. GPU AABBs reject separated cubes. The floor supplies external
normal support and limited sliding friction; soft-body pair contacts currently
have normal response without a calibrated tangential friction model.

## Verification commands

- `./build/gpu_full_crane --soft-spring-check`: isolated GPU material checks.
- `./build/gpu_full_crane --soft-check`: eight-second free cube/ball/rigid/soft contact scene.
- `./build/gpu_full_crane --soft-check --firm`: same scene with the firm preset.
- `./build/gpu_full_crane --soft-soak`: twenty-second sustained contact scene.
- `./build/gpu_full_crane --verify`: original driving/turning/impact check with the full field.
- `./build/gpu_full_crane --double-pendulum --verify`: double-pendulum regression with the field.

The material checks compare a GPU force kick with the force equation, pair
momentum balance, decay of isolated deformation under damping, center-of-mass
drift, one-spring oscillation against 2π/√(2k/m) at two timesteps, and static
compression under 20 N and 40 N. This timestep comparison validates the spring
case, not the entire nonsmooth collision scene.

Measured Soft-preset material results:

- Rest-state speed after one substep: 5.43e−7 m/s.
- Force-kick velocity difference from the reference equation: 4.69e−8 m/s.
- Summed linear momentum error: 1.18e−8 kg m/s.
- Isolated energy: 3.467 J initially, 0.001519 J after 0.5 s; COM drift 1.91e−6 m.
- Oscillation period: 0.098958 s at the coarse step, 0.099479 s at half-step,
  versus 0.099346 s analytically.
- Compression: 0.001049 m under 20 N and 0.002100 m under 40 N; ratio 2.00177.

The coupled eight-second scene passed with measured ball, rigid and soft/soft
contact samples, peak sampled ball/surface penetration 0.00814 m, relative
linear reaction error 5.81e−11, and no sampled inverted tetrahedra. Peak spring
strain reached 80.8%, so this is a large-deformation stability demonstration,
not calibrated Hookean continuum accuracy. Its minimum sampled volume ratio
was 0.1805. Minimum volume is measured using six tetrahedra per lattice cell;
those tetrahedra are diagnostic geometry, not extra elastic forces.

## Limits and remaining work

The solver uses single-precision GPU math. Contacts are iterative positional
projections, not a calibrated material-contact model. Box corners smaller than
the node spacing, highly nonconvex/folded cubes, self-contact and fast crossings
are not robustly covered. There is no soft-body CCD, fracture, plasticity,
self-collision or inversion prevention. Soft-soft contact is intended for
moderate, approximately convex deformations. No claim of continuum elasticity,
full resolution convergence, or arbitrary-impact robustness is made.

Material force evaluation, spring energy and coupling are project-owned GPU
code. CPU reads are for rendering/diagnostics and isolated test comparison;
there is no CPU force solve in normal simulation. Shader files must remain
available at their build-time source paths. Existing GPU/CPU fidelity gaps
remain separate from this milestone.

### Extended and preset checks

The twenty-second Soft-preset collision scene passed with peak sampled strain
0.8082, minimum sampled volume ratio 0.1805, no sampled inverted tetrahedra,
maximum sampled sphere/surface penetration 0.00814 m and relative linear contact
reaction error 5.99e−11. The Firm-preset eight-second impact scene also passed:
peak sampled strain 0.4873, minimum volume ratio 0.5188, no sampled inversions,
and sphere penetration 0.01101 m. Both cases recorded ball/soft, rigid/soft and
soft/soft contacts.

The original driving/wall check and double-pendulum check passed with the full
twelve-cube field. The field itself reached 0.1394 peak sampled strain while
falling and settling. These are automated graphical checks requiring an OpenGL
display, not headless CPU tests. Diagnostics are sampled at readback frames;
absence of sampled inversion is not proof that no substep ever folded.

On the Radeon 680M, the three-cube contact-demo screenshot reached the 60 FPS
cap, while the final twelve-cube single-pendulum screenshot showed 54 FPS.
These are short-run display observations, not a controlled benchmark. Reducing
the cube count or disabling the surface wireframe lowers extra work. The GPU
broadphase also avoids reading contact records for separated cubes/spheres.

The elastic impact demo also passed with the double pendulum: both sphere
paths use triangle-surface contact, maximum sampled cable error was 0.000068 m,
maximum sampled sphere/soft penetration 0.04332 m, and no sampled tetrahedron
inversions. This larger penetration than the single-ball case is another
prototype contact-accuracy limit, not a claim of exact nonpenetration.
The anchored version of the demo places the formerly stacked targets side by
side at the floor so fixed bottom nodes never occupy coincident stacks.
