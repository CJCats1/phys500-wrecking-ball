# Recording the mounted crane
Run ./build/wrecking_ball from FinalProject. Press Space to start the natural
ball swing into the wall. Current default is explicit 0.10x slow motion; the
Simulation speed slider changes the rate while preserving the physics substep.

W/S controls the left track, I/K the right. J/L slews the cab, U/O changes boom
target, Q/E pays out/reels in cable. R resets paused; N steps 0.01 simulated
seconds. Right drag orbits, middle drag pans, wheel zooms, Home resets camera.
Active UI widgets capture controls and focus loss releases motor inputs.

Use a desktop recorder to select the application window. Keep the diagnostics
and simulation-speed setting visible. Record reset, natural ball/wall impact,
short straight/turn motion, cab slew, boom elevation and winch response.
Pause to explain the custom ball/Chrono machinery boundary and ideal cable.

./build/wrecking_ball --smoke runs 60 rendered frames and saves mounted_crane.png.
./build/wrecking_ball --headless runs a three-second scene without a window.
--chassis / --single / --bench preserve older rig views. coupling_lab is the
original fixed-stand experiment. A screenshot is provided; no video or animation
recording has been produced.

## Preferred GPU recording workflow

The GPU app now has an actual guided-demo exporter. Use
`./build/gpu_full_crane --record-demo` from FinalProject; the completed example
is `gpu_classroom_demo.mp4` with measurements in `gpu_demo_metrics.csv`.
The in-app **Start guided demo** button plays the same physics-tick schedule.
See [GPU demo instructions](gpu_demo.md) for controls, verification and the
recording's measured duration. The older statement above about no recording
applies to the CPU reference workflow, not this newly recorded GPU example.
