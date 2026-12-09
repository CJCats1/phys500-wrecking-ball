# Presentation outline — current mechanical milestone
1. Show the full tracked crane, ball and separate rigid-block wall.
   Explain SI units and which subsystems are project-owned versus Chrono-owned.
2. Derive T-V for the rigid machinery and custom spherical/particle load.
   State quaternion, velocity and unilateral cable state/constraint conventions.
3. Explain the fixed substep and exact custom/Chrono integration boundary.
   Distinguish continuous gravity/motor torque from discrete contact impulses.
4. Run the initial swing into the wall; show measured tension, impact and error
   diagnostics. Drive both tracks, then use opposite commands to skid turn.
5. Slew the cab, raise/lower the boom and reel the cable. Show how bounded torque
   and tension affect load motion and react into the machine.
6. Report the headless checks and limitations using mounted_crane.md.
   Massive rope, complete track suspension, elastic cubes remain
   later milestones; do not present them as implemented.

Suggested short recording: reset, run the natural wall impact, drive/turn,
slew and winch, pause to explain state/coupling. Explicitly show the selected
slow-motion factor and simulation time. No completed animation is supplied.


## Current GPU elastic milestone demonstration

Use `gpu_full_crane` for the preferred branch. Explain that its GPU rigid-body
solver differs from the CPU/Chrono reference before comparing performance.
Show the green volumetric cubes in the full field, pause, choose **Elastic
impact demo**, and run the ball striking a free spring body while another pair
collides and stacks. Turn on the surface wireframe and explain structural,
face-diagonal and body-diagonal springs, axial damping, and actual node motion.
Show strain/energy/volume diagnostics, then compare Soft and Firm presets.
Finish by switching to Double pendulum while paused and demonstrating the
retained crane/track controls. Quote the measured material/contact checks from
`gpu_elastic_cubes.md` and identify the contact/folding/precision limits.
Massive rope remains future work, not an implemented feature.

Start with **Start guided demo**, or play `gpu_classroom_demo.mp4`, for the
repeatable twelve-second rigid-wall/drive/crane segment. Show the trail and
joint/cable markers and sampled measurements in `gpu_demo_metrics.csv`.
Then run **Elastic impact demo** separately for deformation; the recorded
wall clip does not itself demonstrate ball/elastic impact. Keep the difference
between offline video rate and real-time simulation performance explicit.
