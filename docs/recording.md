# GPU animation recording

Build with `./tools/build_app.sh`, then run `./build/gpu_full_crane --record-demo`.
This requires a graphical OpenGL 4.3 session and ffmpeg with libx264. It records
only application frames, not other desktop windows. The export overwrites
`gpu_classroom_demo.mp4` and `gpu_demo_metrics.csv` in the working directory.

The controller schedule covers natural swing/wall contact, forward driving,
turning, boom/cab/winch actuation, and release. See [demo details](gpu_demo.md).
The recording's displayed FPS includes offline encoding overhead and is not
a performance benchmark.

The final Moodle animation is `animation/output/CJ_Osborne_PHYS500_Animation.mp4`.
It combines wall/control, elastic impact, and double-pendulum scenes, with
captions and half-speed playback, over 58 seconds.
