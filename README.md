# PHYS 500 GPU Wrecking-Ball Simulation

CJ Osborne's interactive 3D demolition project. OpenGL compute shaders run a
custom position-based rigid-body solver, flexible track belts, tension-only
cables, and deformable spring lattices. raylib draws the scene and Dear ImGui
provides controls. The project builds only `gpu_full_crane`; Chrono, Eigen,
OpenMP, and the earlier CPU/hybrid implementations are no longer required.

## Build on Ubuntu / Debian

A GPU and driver supporting OpenGL 4.3 and a graphical desktop session are
required. Install the compiler and system development headers:

```bash
sudo apt update
sudo apt install build-essential cmake git xorg-dev libgl1-mesa-dev libasound2-dev

git clone https://github.com/CJCats1/phys500-wrecking-ball.git
cd phys500-wrecking-ball
./tools/build_app.sh
./build/gpu_full_crane
```

CMake 3.24+ downloads the pinned raylib, Dear ImGui, and rlImGui sources on
first configure. No manual dependency clones are needed. Internet access is
needed for that first download. See [dependencies](docs/dependencies.md) for
versions and local-source overrides.

Equivalent build commands:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target gpu_full_crane --parallel 2
```

If migrating an old CPU build, use a fresh directory (`-B build-gpu`) to avoid
stale targets and cached dependencies, then run `./build-gpu/gpu_full_crane`.
Keep the source tree at its build-time location: compute shaders are loaded
from source paths embedded in the executable. Windows/macOS builds are not
validated; macOS's native OpenGL does not support the required compute shaders.

## Controls and scenes

- Space: run/pause. N: step. R: reset.
- W/S: left track. I/K: right track.
- J/L: cab slew. U/O: boom down/up. Q/E: cable extend/retract.
- Right drag: orbit. Middle drag: pan. Wheel: zoom. Home: reset camera.

The app starts paused. Scene settings select a single ball or double pendulum,
elastic cube count, anchored bottoms, and Soft/Firm material. **Elastic impact
demo** makes the ball strike a deformable cube. **Start guided demo** runs a
repeatable wall-impact, drive, turn, and winch sequence. `--demo` launches it
directly; `--double-pendulum` chooses the two-mass cable configuration.

Additional destruction presets are experimental. The panel house has not passed
its acceptance checks; use the original block wall or elastic impact demo for
the validated classroom sequence.

## Verify on a graphical desktop

```bash
cmake -S . -B build -DWRECKING_GPU_TESTS=ON
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
```

These tests dispatch actual GPU work and require a working OpenGL display.
They include material-force checks, wall impact and control, rest/friction,
elastic contact, and double-pendulum checks. They are disabled by default so
ordinary builds do not require running a graphical app.

## Physics and implementation

- [Solver, cable, controls, and limitations](docs/full_gpu_crane.md)
- [Elastic lattice equations and measured checks](docs/gpu_elastic_cubes.md)
- [GPU architecture](docs/architecture.md)
- [Guided demonstration and video export](docs/gpu_demo.md)

Rigid motion uses a 1/240 s tick, 24 constraint iterations, and four interleaved
elastic contact passes. Springs use eight symplectic-Euler substeps per tick.
Contacts, motors, friction, and tracks are approximate. This is an interactive
single-precision prototype, not a calibrated engineering model.

## Final submission files

- [Seven-slide presentation](presentation/output/PHYS500_Wrecking_Ball_Seven_Slides.pptx)
- [Writeup PDF](writeup/output/CJ_Osborne_PHYS500_Final_Writeup.pdf)
- [Editable writeup](writeup/output/CJ_Osborne_PHYS500_Final_Writeup.docx)
- [58-second animation](animation/output/CJ_Osborne_PHYS500_Animation.mp4)

The submission documents describe the project at presentation time, including
its development history. Build outputs, downloaded dependencies, and intermediate
exports stay local. Older implementations remain available in Git history.
