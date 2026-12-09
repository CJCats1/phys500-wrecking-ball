# Crane scene with GPU tracks

Build with `./tools/build_app.sh -DWRECKING_GPU_EXPERIMENT=ON`, then run
`./build/gpu_crane` from FinalProject. Requires OpenGL 4.3 and a working display.
The existing `wrecking_ball` executable remains the CPU-track version.

The GPU crane reuses the same cab, boom, cable, wrecking ball, block wall,
controls, orbit/zoom/pan camera, pause, step and reset interface. It starts
paused at 1x speed. Space runs/pauses; W/S drive the left track and I/K the
right; J/L slew the cab, U/O lower/raise the boom, Q/E extend/retract the
cable, and R resets. The boom and cab also have target sliders.

This is a hybrid simulation. Two 128-node belts and their distance constraints
run in OpenGL compute shaders at 600 Hz. The CPU receives GPU-computed ground
force and torque every belt step and applies them to the free six-degree-of-
freedom chassis. Chassis velocity, orientation and crane mass feed back into
the belt friction calculation. Chrono advances the chassis, crane and debris
at 1200 Hz, with an 80-iteration limit for this reduced system. The existing
CPU-track executable retains its previous timestep and solver configuration.

Four frictionless cylinder shapes attached to the hull carry vertical contact
loads. Their mass and approximate inertia, along with the belt mass, are
lumped into the hull. The individually hinged CPU treads and wheel bodies are
removed before the crane is mounted or the simulation advances. GPU traction
provides the ground shear response; the wheels impose belt surface velocity.
The remaining small CPU system defaults to one thread to avoid threading
overhead, even though the CPU-track version supports a parallel descriptor.

The GPU model supports a flat floor. Track/terrain and lateral friction,
normal-load distribution, wheel drive, and lumped mass/inertia are approximate.
The GPU belts do not independently collide with wall blocks or the ball;
hull-mounted support proxies handle machinery contacts. Rotating-frame belt
inertial terms are omitted. This is not equivalent to the original rigid-shoe
physics and does not establish physical convergence or energy conservation.
The crane, ball and breakable wall retain their existing physics models.

The panel reports CPU physics timings, FPS, skipped simulation time and GPU
link error. GPU force readback synchronizes once per belt step; visible node
positions are read back once per frame. A 60 FPS target does not guarantee
real-time simulation on all hardware.

Run `./build/gpu_crane --verify` for an eight-second scripted check: swing the
ball into the wall, drive straight, counter-drive to turn, then raise and slew
the crane while shortening the cable. It checks finite state, forward travel,
turning, boom response, winch response, cable/mount/link error bounds and a
nonzero collision impulse. It exits nonzero on failure or early closure and
writes `gpu_crane.png`. `--smoke` runs a short graphical check and also writes
the screenshot. `--headless` is unsupported because computation needs a GL
context. The original independent GPU belt modes remain in `gpu_track`.

## Verification

The eight-second GPU crane check passed on the AMD Radeon 680M: 0.720 m
forward travel, 0.277 rad turning, 0.270 rad boom raise, and cable shortened
to 3.000 m. Peak cable error was 0.000244 m, mount error 0.000001 m, GPU link
error 0.000640 m, and impact impulse 167.6 Ns. The check also verifies a
ball/support collision transfers equal and opposite linear momentum to the
actual chassis. All eight CPU regression checks passed after integration.
These are short prototype acceptance checks, not a convergence study.
