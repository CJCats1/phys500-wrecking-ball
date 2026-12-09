# GPU build dependencies

The project no longer requires Chrono, Eigen, or OpenMP. CMake downloads these
sources automatically unless local-source overrides are supplied:

- raylib 5.5, zlib license.
- Dear ImGui v1.92.7, commit `dac07199cfd761113d966eb8ad739254e10df2fe`, MIT license.
- rlImGui Raylib_5_5, commit `118221c8a532501a3c2c236b62950877cbefc2b4`, zlib license.

Upstream repositories: https://github.com/raysan5/raylib,
https://github.com/ocornut/imgui, https://github.com/raylib-extras/rlImGui.
Licenses remain in the fetched source directories. Sources are stored under
the build directory's `_deps` folder and are not committed.

Requires CMake 3.24+, a C/C++ compiler with C++17, Git, OpenGL development
headers, X11/audio development headers on Linux, and an OpenGL 4.3 driver.
Optional video export requires ffmpeg with libx264.

For offline/local builds, use `WRECKING_RAYLIB_SOURCE_DIR`,
`WRECKING_IMGUI_SOURCE_DIR`, and `WRECKING_RLIMGUI_SOURCE_DIR` CMake paths.
An existing `external/raylib` checkout is detected automatically; existing
`external/imgui` and `external/rlImGui` are the default local UI paths.
No prebuilt physics libraries are linked.
