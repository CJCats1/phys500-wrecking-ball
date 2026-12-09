# GPU track experiments

Build with `./tools/build_app.sh -DWRECKING_GPU_EXPERIMENT=ON`.
This builds the local Raylib with OpenGL 4.3; a graphics driver supporting
OpenGL 4.3 compute shaders and a working display are required.

- `./build/gpu_track`: original single belt on fixed wheels.
- `./build/gpu_track --twin`: two independently driven belts on a moving planar chassis.
- `./build/gpu_track --drive-test`: automated two-track drive/turn acceptance test.
- `./build/gpu_track --smoke`: original 120-frame finite-state smoke test.

Space pauses/runs, W/S drive the left belt, I/K drive the right belt in twin
mode, and R resets. W+I drives forward; W+K pivots. The camera follows the
chassis. The panel reports FPS, skipped time, link error, position, heading,
and forward speed.

Each belt uses 128 point masses, Verlet integration at 600 Hz, and 24 Jacobi
distance-constraint passes per step. Input/output SSBOs and memory barriers
separate passes. GPU invocations handle the two belts together, with neighbor
indices confined to each belt. Gravity, wheel exclusion, and floor projection
run on the GPU. The wheels impose a prescribed surface velocity.

Twin mode also integrates chassis position, heading, forward speed, and yaw
rate on the GPU. Regularized, capped longitudinal ground friction on bottom
belt nodes supplies chassis force and yaw torque. Height, roll, pitch, and
lateral motion are constrained. Belt coordinates are local to the chassis;
rotating-frame inertial terms and wheel reaction dynamics are omitted. Ground
loads and friction caps are approximate. This is an experimental flexible belt
and planar vehicle, not Chrono's rigid-tread machinery model. There is no
self-collision, suspension, crane, or validated energy/convergence claim.

Positions are read back once per rendered frame for Raylib drawing, which
synchronizes the CPU and GPU. It is a known performance cost. FPS is not a fair
direct benchmark against the much more detailed Chrono machine.

The automated drive test executes exactly 3,000 physics steps: one second
settling, two seconds straight, two seconds counter-driving. It checks finite
states, >0.1 m forward motion, <0.15 m lateral drift and <0.1 rad yaw at the end
of straight drive, >0.1 rad turning, and <0.03 m maximum sampled link error.
Closing the test early fails it. These are prototype bounds, not calibrated
physical tolerances. An initial run on the Radeon 680M produced 1.756 m forward
travel, about 0.000007 m lateral drift, 1.551 rad heading change during the turn,
and 0.003521 m maximum sampled link error.

# CPU constraint parallelization

The interactive app requests up to four hardware threads. Override with
`WRECKING_CPU_THREADS=1 ./build/wrecking_ball` or another positive count.
Headless runs default to one thread; explicitly set the variable to exercise
parallel runs. Reset and scene changes retain the setting.

Two-track scenes (including the crane) now install a custom system descriptor
when more than one thread is requested. The existing BB solver uses this for
its repeated Schur-complement products. The descriptor assembles the sparse
constraint Jacobian once per step and computes J-transpose times lambda,
per-body inverse-mass products, and constraint residuals in OpenMP worksharing
loops. Each worker writes distinct state/output elements. Barriers separate
stages. BB's projection, line search, and outer iteration remain sequential.
The solver iteration limit and timestep remain unchanged. The single-track
PSOR solver retains Chrono's original implementation.

The UI identifies the active constraint-product implementation and reports
last-step physics and solve times. To compare the original implementation with
the new one while retaining the same thread setting:

```
WRECKING_CPU_THREADS=4 WRECKING_PARALLEL_SOLVER=0 ./build/wrecking_ball
WRECKING_CPU_THREADS=4 ./build/wrecking_ball
```

Optional masked products and KRM blocks fall back to Chrono's implementation.
The new `parallel_checks` test compares the parallel product with Chrono on a
500-constraint two-track system. Initial relative difference was 1.81e-16;
1,000 products took 7.31 ms in Chrono versus 4.60 ms in the four-thread gather
implementation. This small benchmark excludes Jacobian assembly and other
simulation work, and is not an end-to-end FPS claim.

Final verification: all eight CTest checks passed with
`WRECKING_CPU_THREADS=4` (136.43 s combined), including loaded crane and
two-track straight/turn physics bounds. The final exact-step GPU drive test
and original single-belt smoke test both exited successfully. These runs
establish prototype acceptance; the CPU timings above are not controlled
end-to-end performance comparisons.

The complete crane scene is also available as `./build/gpu_crane`.
See [GPU crane notes](gpu_crane.md) for its hybrid coupling and verification.
