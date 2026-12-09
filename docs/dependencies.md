# Dependencies
- Chrono 9.0.1, 2617649bf687456328a122b63dc0bb64df91394a; BSD-3-Clause.
- Eigen 3.4.0, headers from the existing Unreal third-party installation; MPL-2.0.
- Raylib 5.5, existing local source checkout used by homework 1; zlib license.
- rlImGui Raylib_5_5, 118221c8a532501a3c2c236b62950877cbefc2b4; zlib license.
- Dear ImGui v1.92.7, dac07199cfd761113d966eb8ad739254e10df2fe; MIT license.
Original licenses remain in the corresponding dependency source directories.

Compatibility references checked during implementation:
https://github.com/raylib-extras/rlImGui/tree/Raylib_5_5
https://github.com/projectchrono/chrono/releases/tag/9.0.1
The local pinned headers are the API source used for this implementation.
No Chrono rendering module is enabled. Vehicle is disabled for this initial gate.

Restore the UI sources with:
    git clone --depth 1 --branch Raylib_5_5 https://github.com/raylib-extras/rlImGui.git external/rlImGui
    git clone --depth 1 --branch v1.92.7 https://github.com/ocornut/imgui.git external/imgui
