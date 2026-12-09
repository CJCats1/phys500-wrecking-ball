# Fully GPU-based crane experiment

Build with `./tools/build_app.sh -DWRECKING_GPU_EXPERIMENT=ON` and launch
`./build/gpu_full_crane` from FinalProject. Requires OpenGL 4.3 and a working
graphics display. The shader is loaded from `src/gpu/full_scene.glsl` using
its source path embedded at build time; retain that file when running.

This executable does not link Chrono. Simulation runs in compute shaders:
28 rotating rigid bodies (chassis, cab, boom, ball and 24 wall blocks), two
128-node belts, gravity, ground and body contacts, crane joints, motor targets,
a tension-only cable, and chassis traction. The CPU sends controls and dispatches
GPU work; it reads state once per rendered frame for drawing and diagnostics.
There is no CPU contact solve, physics integration, or per-step force readback.
The CPU and hybrid executables remain available separately.

## Controls

Space runs/pauses. W/S drive the left track, I/K the right, J/L slew the cab,
U/O lower/raise the boom, Q/E extend/retract the cable, and R resets. N or
Step advances one frame while paused. Right drag orbits, middle drag pans,
the wheel zooms, and Home resets the camera. The app starts paused at 1x.
The panel displays timing, constraint errors, boom/cab targets and cable length.

## Solver and limitations

The fixed timestep is 1/240 s. Each step integrates position and orientation,
then performs 24 iterations of parallel Jacobi contact corrections and
sequential GPU crane-joint/cable projections. Velocities are reconstructed
from corrected positions and quaternions. Ground contact uses support points;
box/box contacts use 15-axis oriented-box SAT; ball/box contacts use the closest
point. Pair corrections account for inverse mass and rotational inertia.
Collision corrections use separate storage and barriers to avoid concurrent
writes to the same rigid body. Crane joint projections run in a single GPU
invocation because the chain is small and coupled. The belt stage uses
ping-pong buffers with 24 distance-constraint passes after integration.

The chassis uses a single box collision proxy spanning its track footprint.
The tracks are flexible point-mass belts around prescribed wheel surfaces.
Ground traction is a regularized slip-force approximation evaluated from belt
and chassis motion. Normal loads, belt reactions and rotational-frame effects
are simplified. Motor targets are imposed through orientation constraints;
these are not the CPU version's torque-limited motors. Contacts now use positional Coulomb-style static/sliding friction, limited
by the normal contact correction, with rotational effective mass. The static
coefficient is 0.85 and the sliding coefficient is 0.65. This is still an
approximate position-based contact model; restitution is not calibrated, and there is no continuous collision detection or broadphase
acceleration. The wall uses all-pairs contact checks, appropriate for 28 bodies.
It is not intended to scale unchanged to thousands of blocks.

This is an experimental position-based solver, not a port of Chrono's NSC model.
Its mass/inertia response, motor work, momentum/energy behavior, contact detail
and timestep convergence are not validated as physically equivalent. A frame
rate improvement does not establish physical accuracy. All simulation states
remain on the GPU between steps, but drawing still uses a once-per-frame
readback, rather than GPU instancing directly from the simulation buffers.

## Automated checks

`./build/gpu_full_crane --verify` executes exactly 1,920 physics steps (8 s):
initial swing/impact, forward drive, counter-driving, then cab slew, boom raise
and winching. It checks finite body and belt state, >0.05 m forward travel,
>0.05 rad turn, <0.03 m mount error, <0.04 m cable error, <0.03 m belt error,
<0.08 m ground penetration, block movement, cable shortening, and GPU-recorded
ball/block contacts. Early closure fails. A screenshot is saved as
`gpu_full_crane.png`. `--smoke` runs 120 graphical frames.

`./build/gpu_full_crane --rest-check` instead starts the ball vertically under
the boom and leaves controls neutral for eight seconds. It requires <0.02 m
horizontal wall movement, no ball/block contacts, and bounded joint/cable/floor
errors. This distinguishes a wall knocked down by the ball from a wall that
collapses spontaneously. Its screenshot is `gpu_full_rest.png`.

On the Radeon 680M, the driven check passed with 1.504 m forward movement,
0.966 rad turning, 0.000078 m maximum mount error, 0.000011 m cable error,
0.000962 m belt error and 0.000816 m ground penetration. The GPU recorded
ball/block contacts and the wall moved up to 2.19 m horizontally. The short
run reached the 60 FPS cap; this is not a controlled performance comparison
or a long-run stability/convergence claim.

The undisturbed-wall check also passed: zero measured horizontal wall movement
and zero ball/block contact samples over eight seconds. Maximum joint error
was 0.000101 m, cable error 0.000023 m and ground penetration 0.000345 m.
The contact counter counts solver samples, not distinct physical collisions.


## Block friction regression

`./build/gpu_full_crane --friction-check` gives the six top-row blocks an
initial horizontal velocity of 0.25 m/s, with the ball hanging vertically and
controls neutral. It requires the wall to remain standing and maximum horizontal
movement below 0.05 m over eight seconds. With contact friction the run passed
at 0.029772 m maximum movement, with no ball/block contacts. This tests grip
between blocks, rather than only damping blocks resting on the floor.
Friction is applied in each contact projection using relative material-point
motion, including rotation, and bounded by the normal correction. Contacts
separate freely; they are not glued together. GPU friction also handles floor
contacts for blocks and the ball; chassis ground shear remains track-driven.

## Double pendulum option

Pause the app and choose **Double pendulum** in the **Pendulum** selector.
Changing mode resets the scene and keeps it paused. Single ball remains the
default, and Reset retains the selected mode. You can also launch directly:

```
./build/gpu_full_crane --double-pendulum
```

The double mode has a 150 kg, 0.35 m-radius upper mass and a 350 kg,
0.65 m-radius lower mass. Their total mass matches the single 500 kg ball.
The upper cable uses 55% of the total cable length and the lower cable uses
45%; Q/E changes both together. The minimum total length is 2.4 m so the
center-to-center lower segment remains longer than the combined ball radii.
Both links are ideal massless, tension-only cables and can go slack; this is
a cable double pendulum rather than two rigid rods. Both spheres participate
in GPU sphere/box, sphere/sphere and ground contacts, and forces are coupled
through the upper mass to the boom. All simulation remains on the GPU.

`./build/gpu_full_crane --double-pendulum --verify` runs the existing eight-second
integration check in double mode, including both cable errors and contacts
from either sphere. The run passed with 1.515 m forward travel, 0.974 rad turning
and 0.000101 m maximum cable error. Its screenshot is
`gpu_double_pendulum.png`. The single-ball regression is also retained.

The next material milestone is now available in the same app: a twelve-body
volumetric Hookean elastic field, plus a paused **Elastic impact demo** preset.
See [GPU elastic-cube notes](gpu_elastic_cubes.md) for the implementation,
controls, measured material/contact checks and remaining accuracy limits.
