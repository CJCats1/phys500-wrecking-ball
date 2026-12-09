# Preferred GPU version

PHYS 500 final project by CJ Osborne. Physics runs in OpenGL 4.3 compute
shaders, with raylib rendering and a custom approximate position-based solver.

## Final submission files

- [Seven-slide presentation](presentation/output/PHYS500_Wrecking_Ball_Seven_Slides.pptx)
- [Writeup PDF](writeup/output/CJ_Osborne_PHYS500_Final_Writeup.pdf)
- [Editable writeup](writeup/output/CJ_Osborne_PHYS500_Final_Writeup.docx)
- [58-second animation](animation/output/CJ_Osborne_PHYS500_Animation.mp4)

Build outputs and third-party dependencies are not committed. Follow
[dependency setup](docs/dependencies.md), then build with
`./tools/build_app.sh -DWRECKING_GPU_EXPERIMENT=ON`.
The current CMake configuration requires Chrono for the reference targets even
though the full GPU executable itself does not link Chrono. Keep the shader
source files available at their build-time locations when running the app.

Run `./build/gpu_full_crane` from FinalProject. The current GPU scene includes
single/double pendulums, the rigid wall, and twelve deformable spring cubes.
Pause and select **Elastic impact demo**, then Run, to try the new milestone.
Cube count, anchoring, material presets and deformation diagnostics are in the
panel. See [elastic-cube notes](docs/gpu_elastic_cubes.md) for equations, checks
and limits. The CPU reference implementation is documented below.

# PHYS 500 — Tracked Wrecking-Ball Crane
Working 3D prototype: independently driven linked tracks, dynamic crawler hull,
slewing cab, torque-limited boom, variable-length ideal cable, a custom-simulated
wrecking ball, and a wall of 24 separate rigid blocks.

## Run
From FinalProject:
    ./build/wrecking_ball

./build/track_rig opens the same scene for compatibility with earlier milestones.
Press Space to start. The ball begins displaced so it naturally swings toward
the wall. The scene starts at explicit 0.10x slow motion; use Simulation speed
to adjust it. Camera and UI continue working while paused.

- W/S: left track forward/reverse.
- I/K: right track forward/reverse.
- W+I drives straight; W+K turns right; S+I turns left.
- J/L: cab slew left/right.
- U/O: boom down/up.
- Q/E: cable out/in.
- Space: pause/resume; N or Step: advance 0.01 simulated seconds.
- Right drag: orbit; wheel: zoom; Follow frame: follow the machine.
- R or Reset: rebuild the scene paused. Home resets the camera; middle-drag pans.

Boom and cab targets also have sliders. Driving and camera controls respect UI
capture; loss of focus releases actuator commands. The paused Scene menu selects
the mounted crane or the older chassis/single-track/fixed-bench models.

## Build and check
The required dependency sources and compiled Chrono backend are already local.
    ./tools/build_app.sh

Equivalent commands:
    cmake -S . -B build -DWRECKING_BUILD_APP=ON -DCMAKE_BUILD_TYPE=Release
    cmake --build build --parallel 2
    ctest --test-dir build --output-on-failure

CMake detects the existing Raylib source in ../hw1/build/_deps. On another machine
set WRECKING_RAYLIB_SOURCE_DIR or install Raylib 5.5. Set Chrono_DIR for a separate
compatible Chrono installation. UI sources must exist under external/.
Dependency versions, source restoration and licenses: docs/dependencies.md.

To rebuild the local Chrono backend without changing the system:
    EIGEN3_INCLUDE_DIR=/home/cj/Downloads/Unreal/Engine/Source/ThirdParty/Eigen tools/build_chrono.sh

Reference-only builds remain available with -DWRECKING_BUILD_APP=OFF.

## Other scenes and verification
    ./build/wrecking_ball --chassis
    ./build/wrecking_ball --single
    ./build/wrecking_ball --bench
    ./build/coupling_lab
    ./build/wrecking_ball --headless
    ./build/wrecking_ball --smoke

The mounted-crane headless mode runs a three-second physics scene. Smoke runs
60 rendered frames and saves mounted_crane.png. Detailed headless checks include
mounted_checks, chassis_checks, traction_checks, track_checks, coupling_checks
and physics_checks, plus the original lab_checks.

## Physics ownership and limits
Chrono 9.0.1 owns machinery, track, joint and rigid-wall dynamics. Project code
owns the ball's state, gravity kick, integration, cable and ball-contact impulses.
The ball receives no duplicate engine integration/gravity. Cable and collision
impulses act on the receiving machinery/blocks in the same substep.

This remains a development prototype, not completion of the entire brief.
The cable is ideal and massless, with no drum/material transport model. Flexible
massive rope, intermediate rollers, moving idler tensioners, volumetric elastic
cubes are still pending. The custom ball is a frictionless
sphere/particle model; its wheel-contact proxies are enclosing oriented boxes.
No CCD or calibrated material/drive-efficiency claim is made.

See docs/mounted_crane.md for the precise controller/coupling method and current
checks, docs/chassis.md for track details, and docs/physics.md for derivations.
The full supplied specification remains in docs/project_brief.md.

## Performance experiments

The CPU app now starts with Performance physics quality and a responsive-display
work limit. Select Reference while paused for the original full solve. The panel
shows actual simulation speed and skipped time when physics cannot keep up.
The benchmarked default is one CPU thread; optional parallel experiments remain.
Headless defaults retain the reference settings.
See [CPU performance notes](docs/cpu_performance.md) for measurements, tradeoffs
and reproduction commands.

A separate compute-shader belt experiment is available with
`./tools/build_app.sh -DWRECKING_GPU_EXPERIMENT=ON`, then `./build/gpu_track`. Use `./build/gpu_track --twin` for the two-track drive
experiment or `./build/gpu_track --drive-test` for its automated drive/turn check.
See [GPU experiment notes](docs/gpu_experiment.md) for controls and model limits.

## Full crane scene with GPU tracks

Run `./build/gpu_crane` for the same crane, ball, wall, controls and camera
with GPU-simulated belts. Space starts the simulation. This hybrid version
keeps the chassis, crane and debris in Chrono and couples GPU traction back
to the chassis. `./build/gpu_crane --verify` runs its scripted integration check.
See [GPU crane notes](docs/gpu_crane.md) for model differences and controls.

## Fully GPU-based crane experiment

Run `./build/gpu_full_crane` for the separate GPU rigid-body crane, ball, wall
and tracks. It uses an experimental position-based solver rather than Chrono.
`--verify` runs the scripted drive/impact check; `--rest-check` checks the
undisturbed wall. See [full GPU notes](docs/full_gpu_crane.md).

In the full GPU app, pause and use the **Pendulum** selector to switch between
one ball and a double pendulum. Switching resets the scene. Launch directly
with `./build/gpu_full_crane --double-pendulum` if desired.

## Guided classroom demo and export

Click **Start guided demo** for a repeatable twelve-second wall/drive/crane
sequence, or run `./build/gpu_full_crane --demo`. Use **Take control** to return
to manual inputs. **Scene and elastic settings** contains pendulum/material
options. Ball-trail and joint/cable overlays are available in the main panel.
`--record-demo` exports `gpu_classroom_demo.mp4` and `gpu_demo_metrics.csv`;
`--demo-check` runs its checks without encoding. See [demo notes](docs/gpu_demo.md).

## More demolition targets

Pause, open **Scene and elastic settings**, and choose **Destroy targets**:

- **Panel house + cushions**: 24 separate wall/roof/frame/chimney pieces and
  four deformable cushions inside. Walls have a door opening; the roof and
  chimney are physical pieces that fall when displaced.
- **Foam wall + block stacks**: twelve deformable cubes stacked across the
  ball's swing path, with two masonry piles behind them.
- **Jelly towers + block stacks**: four three-cube soft towers and masonry piles.
- **Block wall + soft field** preserves the original setup.

Launch directly with `--house`, `--foam-wall`, or `--soft-towers`. Press Space
to start the natural swing and R to rebuild the selected targets. The same
track, cab, boom, winch, Soft/Firm and single/double-pendulum controls apply.
Stacked soft presets start with Firm material to support their three layers;
the Soft setting may fold under stacked loads. Target changes rebuild the scene while paused. **Start guided demo** returns
to the original block-wall layout for its existing recording sequence.

The house uses rigid panels connected by breakable constraints. Connections
release above a 20 J normal-impact energy proxy at the ball contact, or at
4 cm opening / approximately 7 degrees of relative rotation, then
the separated pieces move under gravity and contact. These are illustrative
connection thresholds, not calibrated timber or masonry failure. Normal-impact
energy uses closing velocity and contact effective mass. Connected pieces
ignore internal collisions until their connection graph separates; destruction
dislodges existing pieces rather than generating new fracture surfaces. Colored soft targets
use the existing volumetric spring bodies and retain their deformation limits.
`--house --target-check`, `--foam-wall --target-check` and
`--soft-towers --target-check` exercise impacts and check finite state,
cable/mount errors, floor penetration and cell inversion.
