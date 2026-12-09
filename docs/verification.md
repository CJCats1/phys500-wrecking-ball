# Measured development-rig verification — November 5, 2026
Built with GCC 15.2, CMake and Release optimization. Chrono 9.0.1 with Eigen 3.4.0.
Rendering inspected on AMD Radeon 680M, Mesa 26.0.8. All three CTest executables
passed. These measurements validate a limited development rig, not the full brief.

Reference physics: seven checks pass (gravity velocity/position, first-order
timestep behavior, slack/taut/non-pushing cable, paired impulse momentum).

Coupling: eleven checks pass, covering actual sphere/OBB response, finite receiver
mass, linear momentum, elastic central-impact energy, cable reactions, off-center
angular response and isolated-pendulum convergence/energy/stretch.
At h=1/2400 s over five seconds:
- Max relative pendulum energy error: 2.26978e-5 (0.00226978%).
- Max cable stretch: 9.74034e-8 m.
- Final-position difference versus h/2: 8.23881e-5 m.
These isolated checks do not include a motor, ground contact or articulated joint.

Articulated lab before the boom-strength increase (historical measurements):
- Ten simulated seconds, h=1/600 s, 24 wall blocks.
- Peak cable stretch: 0.000868191 m.
- Peak ball/box contact impulse: 243.169 Ns.
- Ball and all block positions stayed finite.
- At three seconds, ball-position difference versus h=1/1200: 0.027246 m.
- Combined runtime for the ten-second run plus a separate three-second finer-step
  comparison: 12780 ms. Entire CTest suite: 12.80 s.

Earlier fine-step run: ten seconds at h=1/2400, maximum cable stretch
0.00018693 m, peak impact impulse 242.349 Ns; runtime 34169 ms. The default
was changed to 1/600 after comparison; no claim of timestep-independent exactness.

The graphical app ran for 120 frames and saved coupling_lab.png. Visual inspection
confirmed the yellow boom/stand, suspended ball, separate wall blocks, diagnostics
and camera framing. The final smoke screenshot showed zero dropped simulation
time. This is a screenshot, not an animation recording. Manual keyboard remapping,
track mechanics, cable drum work, high-speed CCD, elastic cube collisions,
full-system energy/work budgets remain unverified/unimplemented.
