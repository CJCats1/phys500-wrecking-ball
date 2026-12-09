# CPU FPS improvements — November 5, 2026
The CPU app remains a separate executable/model from the GPU experiments.
No rigid shoes, mechanical constraints or load reactions were removed.

## What changed
1. The CPU app now defaults to one thread. In this scene the previous four-thread
   setup/barrier costs offset its parallel constraint-product gains.
2. CachedTrackDescriptor rebuilds J and R=M^-1 J^T once per descriptor insertion/
   physics step. Each BB product computes R*lambda, then J*(R*lambda)+CFM*lambda.
   Exact stored zeros are removed; nonzero coefficients are not thresholded.
   All receiving-variable scratch states are preserved. Optional masked/KRM
   requests fall back to Chrono's existing path. This is a rigid NSC/BB extension,
   not a replacement body/contact integrator or an across-step stale force cache.
3. Performance quality uses BB's existing relative projected-gradient stopping
   criterion, tolerance 3e-4, keeping the maximum at 120 iterations. It can stop
   earlier in easier steps. Reference quality restores the original descriptor
   and zero early-stop tolerance (full solve). Change quality while paused; the
   selection rebuilds the scene. This numerical tradeoff can change exact motion.
4. Keep display responsive caps unpaused CPU physics work at approximately 8 ms/
   rendered frame, with at least one full substep when one is due. No substep is
   interrupted. Excess accumulated catch-up time is discarded and counted in
   Skipped sim time. Actual simulation speed is displayed beside requested speed.
   Overloaded scenes can therefore run slower than requested while the camera/
   controls stay responsive. Disable the checkbox to prioritize catch-up work.
   Paused single-step still completes its entire 0.01-second tick.
5. Physics step sizes, masses, motor limits and all moving mechanical parts remain
   unchanged. GPU experiment defaults and numerical models are separate.

## Measurements
Fixed-step test: 600 steps at h=0.0005 s from the same default mounted scene,
without rendering or constructor time. Single local samples, not universal FPS:
- Original one-thread Chrono: 5.18121 ms/step; 2802.22 of 3108.73 ms in solve.
- Previous four-thread parallel path: 5.6524 ms/step.
- Four threads with original descriptor: 6.37921 ms/step.
- Cached factors, full 120 iterations: 4.31898 ms/step.
- Cached performance tolerance: 1.46675 ms/step, 17.085 mean iterations.
  Peak track gap in this short sample: 0.00102864 m.
The last case is about 3.85 times faster in this short physics benchmark than
the previous four-thread path. It is not a claim of 3.85x rendered FPS everywhere.

cached_checks compares products and per-body scratch states against Chrono for
zero, sinusoidal and large inputs across multiple physical steps:
maximum relative product error 2.00953e-16; scratch-state error 9.06677e-16.

All nine CTest executables passed under the performance environment in 114.84 s.
Mounted checks passed in 14.79 s, compared with a historical 53.05 s reference
run on the same machine (not a controlled thermal/load comparison).
Mounted peak cable stretch was 0.000117508 m, mounting error 0.000345261 m,
track gap 0.00104185 m, and contact impulse 180.158 Ns. Airborne reaction balance,
slew, winch, boom raising and loaded driving still passed.

Straight-drive check: 4.05744 m forward, -0.134734 m lateral, heading -0.00394963
rad, max pin gap 0.00239204 m. Opposite-track turn reached -0.406582 rad versus
the historical reference's -1.01337 rad. That substantial turn difference is why
the profile is explicitly labeled faster/less precise, with Reference available.
These prototype checks do not establish numerical convergence or calibrated
turning behavior. Use Reference for tighter solver comparisons.

## Reproduce and override
Build:
    ./tools/build_app.sh
The CPU app opens with Performance quality and responsive display enabled.
Headless defaults remain the original one-thread reference unless overridden.

Original numerical/reference behavior and uncapped display catch-up:
    WRECKING_CPU_THREADS=1 WRECKING_CACHED_SOLVER=0 WRECKING_SOLVER_TOLERANCE=0 WRECKING_FRAME_BUDGET_MS=0 ./build/wrecking_ball

Explicit performance checks:
    WRECKING_CPU_THREADS=1 WRECKING_CACHED_SOLVER=1 WRECKING_SOLVER_TOLERANCE=.0003 ctest --test-dir build --output-on-failure

Short fixed-step benchmark:
    WRECKING_CPU_THREADS=1 WRECKING_CACHED_SOLVER=1 ./build/physics_bench 600 .0003

Graphical benchmark:
    ./build/wrecking_ball --fps-bench
This warms the default scene for one simulated second, excludes warm-up/window
initialization from frame timing, then drives both tracks over 120 rendered
frames at the default requested speed. It reports average FPS, advanced simulation
time and skipped time. Comparing profiles can produce different final physical
states/time progress; this is a responsiveness test, not identical-trajectory
or long-duration throughput validation. Set WRECKING_FRAME_BUDGET_MS=0 for an
uncapped-work comparison. A single physics tick can still exceed the frame budget.

## Rendered CPU comparison
After excluding startup/warm-up frame timing, the 120-frame driving benchmark
on this machine measured:
- Previous CPU configuration (four threads, parallel descriptor, full solve,
  no work budget): 34.73 average FPS, 3.456 wall seconds, 0.340 simulated seconds,
  zero skipped simulated seconds during the measured frames.
- New Performance profile (one thread, cached factors, tolerance 3e-4, 8 ms
  work budget): 58.98 average FPS, 2.035 wall seconds, 0.200 simulated seconds,
  zero skipped simulated seconds during the measured frames.
Both requested 0.10x speed. The different wall durations advance different amounts
of simulation time as expected; the profiles also have numerical trajectory
differences. This short local result is not a guaranteed minimum FPS for heavy
turns/impacts or a long-duration benchmark. The display work cap remains important
when individual physics steps/contacts become expensive.
