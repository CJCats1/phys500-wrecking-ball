# Guided GPU classroom demonstration

Run `./build/gpu_full_crane` and click **Start guided demo**. This resets to the
full field, retains the selected pendulum, enables a bounded ball trail and
cable/joint markers, and starts at 1x simulation speed. Scene topology and
material controls are locked during playback. Pause freezes physics and the
demo clock; camera controls remain available. **Take control** stops scripted
inputs and returns control to the keyboard. Reset aborts the demo and pauses.

The schedule is indexed by physics tick (240 Hz), rather than render frames:

- 0–3 s: natural pendulum swing and wall impact.
- 3–5 s: both tracks forward.
- 5–7 s: opposite track commands to turn.
- 7–9 s: boom raise, cab slew and cable retraction.
- 9–12 s: release commands and observe the response.

Playback stops paused at tick 2880. A CSV named `gpu_demo_metrics.csv` is
written in the working directory. Columns contain tick, simulation time,
chassis X/Z, sampled mount/cable errors, elastic strain, minimum cell-volume
ratio, and the cumulative ball/block contact-solver sample count. Rows are
sampled at rendered frames, so interactive row counts depend on render rate;
the physics input schedule does not. Starting a new demo overwrites the CSV.

## Exports

From FinalProject:

```
./build/gpu_full_crane --demo
./build/gpu_full_crane --demo-check
./build/gpu_full_crane --record-demo
```

`--demo` launches interactive guided playback. `--demo-check` executes the
fixed schedule with four physics ticks per rendered frame and checks forward
motion, turning, finite state, cable/mount bounds and recorded wall contacts.
`--record-demo` does the same while piping only the application's rendered
frames to ffmpeg. It requires ffmpeg with libx264 and produces
`gpu_classroom_demo.mp4`, H.264, 1280×800, 60 frames/s, no audio. It does not
record other desktop windows. Export is offline: encoder time can lower the
shown FPS without changing simulated/video duration. Do not use exported FPS
as a real-time performance benchmark. Existing output files are overwritten.

The completed export contains 720 frames over exactly 12 seconds and its CSV
contains 720 samples, ending at tick 2880. Motion checks passed: forward travel
1.504 m, turning magnitude 0.966 rad, maximum sampled mount error 0.000068 m,
cable error 0.000010 m, no sampled elastic inversions, and recorded wall
contacts. The first recorded frame begins after the first four physics ticks.
A frame extracted from the MP4 was visually inspected for orientation and
rendering. This is an actual recording, not a proposed animation.

The **Ball trail** and **Cable / joint overlay** toggles are visual only. Trails
retain at most 600 readback samples and never affect forces or constraints.
**Save screenshot** captures a fully drawn frame as `gpu_demo_capture.png`.
Pendulum, cube counts, anchored presets, and material settings are grouped
under **Scene and elastic settings**. The existing **Elastic impact demo**
preset remains the clearest separate demonstration of material deformation.

The guided clip shows the rigid-wall/drive/crane sequence with elastic cubes
settling nearby; it does not claim to show a ball/elastic collision. For class,
follow it with the Elastic impact demo and explain Hookean forces/damping and
contact coupling using `gpu_elastic_cubes.md`. The full GPU approximation and
its outstanding fidelity limits remain those documented in `full_gpu_crane.md`.
