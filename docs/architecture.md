# GPU simulator architecture

`src/gpu/full_scene.cpp` owns the app loop, controls, scene setup, compute
dispatches, readback, rendering, and graphical verification modes.
`full_scene.glsl` holds rigid prediction, contacts, joints, cables, track belts,
and traction. `elastic.h` manages elastic GPU buffers and diagnostics;
`elastic.glsl` evaluates springs and contact coupling. `demo.h` defines the
physics-tick controller schedule and optional ffmpeg recording.

The CPU sends controls and schedules compute work. GPU buffers retain state
between steps. Parallel body/node passes write separate correction or output
buffers, with storage barriers between dependent passes. The short coupled
crane joint chain runs sequentially inside one GPU invocation. Drawing and
diagnostics read state once per rendered frame.

Only `gpu_full_crane` is built. The earlier CPU reference, hybrid crane, and
standalone belt experiments were removed from the working tree. Their history
remains in Git. Final submission artifacts retain their original content.
