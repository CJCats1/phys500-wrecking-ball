# Single-track bench — first milestone
Run ./build/track_rig from FinalProject. Press Space or Run, then hold W/S for
opposite drive torques. Release keys to remove the drive command. Reset rebuilds
the rig paused. Keyboard capture and focus loss release the command.
./build/track_rig --smoke runs 120 frames and writes track_rig.png.

This is an isolated fixed-bearing bench with no ground contact or moving chassis.
The grid is a visual reference. It is not a complete crawler or a propulsion test.
Both end wheels rotate dynamically about fixed +Z bearings. A closed belt of 48
massive boxes is connected by 48 +Z revolute pins. Adjacent-shoe collision is
filtered by exact model identity, including the closing pair; nonadjacent shoe
self-contact remains enabled. No shoe positions or velocities are prescribed.

The end wheels are currently smooth friction-drive cylinders, not toothed
sprockets. Wheel/track contact transfers force and torque through Chrono NSC.
Positive +Z drive rotates the belt opposite its initial clockwise indexing.
The second wheel is a fixed-location idler, not an active tensioner. Intermediate
rollers, toothed engagement and a moving idler carriage remain to be implemented.

## Geometry, equations and solve
SI units, +Y up. Wheel centers: (±1.6,0.88,0) m. Wheel radius 0.735 m,
width 0.46 m, density 2200 kg/m³. Shoes follow an initial capsule centerline:
straight lengths 3.2 m, end radii 0.8 m, total perimeter 6.4+1.6π m.
Uniform perimeter samples define endpoints. Each shoe is a rigid chord between
consecutive samples, thickness 0.12 m, width 0.65 m, density 7800 kg/m³.
Chord lengths and therefore masses vary slightly at straight/arc transitions.
These are uncalibrated solid-body parameters, not a production track design.

Each rigid body's Lagrangian contribution is
T=m|v|²/2 + ω_local^T I_local ω_local/2, V=m g y.
For box dimensions a,b,c: Ixx=m(b²+c²)/12, with cyclic permutations.
For a Z-axis solid cylinder: Izz=mR²/2, Ixx=Iyy=m(3R²+w²)/12.
Chrono computes these properties from the specified primitive geometry.
Its first-order rigid state is (r,q,v,ω_local), scalar-first unit quaternion.
q'=q⊗(0,ω_local)/2; I ω'=τ_local-ω cross (Iω).
The revolute constraints require coincident pin points and aligned local Z axes.
Their velocity Jacobians enforce matching point velocities and two transverse
angular-velocity components; relative spin about Z remains free. Constraint
reactions come from Chrono, not manually forced poses. NSC contact impulses are
discrete velocity jumps with unilateral normal response and Coulomb friction.

Chrono PSOR: 120 iterations; h=1/600 s; gravity (0,-9.81,0) on all dynamic parts.
Friction 0.8, restitution zero. The drive law is
τ=clip(450u-12ω_z,-500,+500) Nm, u∈{-1,0,+1}.
The -12ω term models bearing drag and remains present at zero command.
Reported motor work accumulates τω_z h. This is a drive-work diagnostic, not a
complete energy audit. Fixed bearing reactions do no ideal mechanical work.

## Historical measured checks, before the later bench contact correction
Initial pin closure is below 1e-10 m.
After two seconds with positive drive:
- Peak pin separation: 0.00361502 m.
- Mean belt tangential speed: -0.922524 m/s.
- Driven wheel speed: +1.1673 rad/s.
- Integrated drive work: 506.843 J.
After one second with zero command, belt speed was -0.970904 m/s; gravity/settling
still affects the loop, so this is not a monotonic braking validation.
After a further five seconds of reverse drive, belt speed was +2.0471 m/s.
Peak pin separation over the full eight seconds: 0.00918781 m; all shoe states
remained finite. This drift is substantial relative to a physical pin and needs
refinement/timestep convergence before mounting the assembly on a dynamic chassis.

The 120-frame graphical smoke run was visually inspected. The linked loop and
wheel markers follow simulated poses. No animation recording was produced.
Next gates: improve loop drift; validate dt/2; add physical idler tensioning,
toothed engagement and rollers; validate ground traction with a moving frame;
then duplicate onto a full dynamic chassis and couple the boom/load.

## Ground-drive prototype (new default)
The track_rig app now starts in ground-drive mode. ./build/track_rig --bench
retains the original fixed-bearing test. While paused, the UI can switch modes,
rebuilding all state. Both modes pause/reset independently from the crane lab.

Ground mode adds a massive free frame (900 kg; diagonal local inertia
100,800,800 kg·m²) at (0,0.88,0) m. Both wheel bearings connect to this frame
rather than a world support. There is no constraint fixing its translation,
orientation, yaw or roll. A single-track machine can tip. Frame collision
geometry is omitted in this prototype; its loads reach the ground through
wheels and shoes. Its yellow beam is a visual representation of that body.

The fixed ground is a 100 x 1 x 30 m box centered at (0,-0.5,0) m.
Normal and tangential contact forces from Chrono drive the frame. No differential
drive position update, imposed base velocity or shoe pose update is used.

The ground motor law is τ=clip(4500u-120ω_relative,-5000,+5000) Nm.
The torque axis follows the frame's local +Z. The frame receives exactly
the opposite motor torque in the same substep. Drive work uses relative
wheel/frame angular velocity: τ(ω_wheel-ω_frame)·axis h.
W commands u=-1 for positive world-X travel from the default initial pose.
S commands u=+1. These are torque requests, not guaranteed speed commands.

Contact envelope and inward margin are each 0.001 m on ground-mode shoes,
wheels and floor. Maximum penetration recovery speed is 0.05 m/s.
The earlier larger-default-envelope configuration was rejected: it produced
excessive movement/energy from contact stabilization. Smaller explicit margins
and limited recovery reduce that artifact; unpowered drift remains measurable.
The fixed-bearing mode was later updated to these same small contact margins
and recovery cap after its energy check exposed excessive stabilization work;
see chassis.md for the corrected results.

The follow camera, orbit and zoom do not affect simulation. Dropped wall-clock
time from the maximum catch-up cap is displayed. This remains a smooth friction
wheel drive, with no intermediate rollers, toothed engagement or moving tensioner.
The next machine milestone requires those facilities plus a second track and
dynamic chassis before mounting the crane/ball.

### Ground-drive verification — November 5, 2026
At h=1/600 s, after one second settling and four seconds forward drive:
- Center-of-mass forward displacement: 1.30158 m.
- Frame speed X: 0.586109 m/s.
- Peak pin gap: 0.015083 m.
- Mechanical energy change: +3812.73 J versus motor work +7051.19 J.
- After four further seconds of reverse command: frame speed X = -0.404351 m/s,
  total peak pin gap = 0.0167174 m.

A separate five-second unpowered run drifted 0.0179591 m horizontally and lost
2561.86 J of mechanical energy while settling. A one-second airborne driven run
changed total center-of-mass X by -9.33401e-16 m, supporting the internal
equal/opposite torque boundary.

Repeating the forward run at h=1/1200 s gave 1.46518 m displacement: a 0.1636 m
difference, about 12.6% of the coarse-step result. This is significant timestep
sensitivity, not a converged accuracy claim. The prototype acceptance bound is
0.25 m for this specific four-second comparison, with pin gaps below 0.03 m.
Tighter joint/contact convergence remains necessary before the full machine.

The checks also require >0.1 m powered forward motion, negative speed after
reverse, <0.05 m unpowered drift, energy gain no more than source work +500 J
(numerical allowance), finite states and airborne horizontal COM conservation
within 1e-6 m. These are declared numerical prototype bounds, not calibrated
physical tolerances or blanket acceptance of arbitrary drive commands.

Final regression run: all five CTest executables passed in 43.28 s on this
machine. The extended traction executable took 24.08 s including forward,
reverse, finer-step, unpowered and airborne cases. These are total batch-test
runtimes, not graphical framerate claims. The UI displays FPS and dropped time;
this articulated prototype has a substantial CPU cost.
