# Two-track chassis prototype
Run ./build/track_rig. The default scene now has two independently driven
track loops on one fully dynamic, colliding central hull.
- Space or Run: pause/resume; N or Step: advance one 0.01-second tick.
- W/S: left track forward/reverse.
- I/K: right track forward/reverse.
- W+I: forward; S+K: reverse.
- W+K: turn right; S+I: turn left.
- Release commands: passive bearing drag, no velocity reset.
- Right drag: orbit; wheel: zoom; Follow frame: camera follows the hull.
- While paused, Scene selects two-track chassis, single-track ground drive,
  or the original fixed-bearing bench. Switching rebuilds the scene paused.
- --single and --bench preserve direct launch of the previous prototypes.

Simulation speed is explicitly shown and adjustable. The twin-track scene
starts at 0.10x slow motion because of the larger articulated solve. The physics
substep stays fixed at 1/2000 s regardless of render rate or speed setting.
N advances 20 substeps in twin mode or six in the earlier 1/600 s scenes.
Camera, UI and speed setting do not overwrite any body pose or velocity.

## Mechanical model
World +X is initial forward, +Y up, +Z right. Left/right track centers are
Z=-1.3/+1.3 m, giving 2.6 m separation. Hull local +X defines its heading.
Positive yaw about +Y turns +X toward -Z (left). The UI commands negative
wheel rotation about local +Z for forward travel.

Hull: 3 x 0.45 x 1.8 m box, 1700 kg, initialized at (0,1.35,0).
Chrono calculates box inertia, ground contacts and all six free-body DOFs.
There is no world support joint, imposed chassis velocity or yaw update.
Both tracks attach their rotating end wheels through revolute bearings.
Every motor applies equal/opposite torque to its wheel and the shared hull
in the same substep. Yaw arises from ground contact and lateral slip.

Each loop has 48 shoes with uniform hinge pitch p=3.2/13=0.246153846 m.
Thirteen straight edges at top and bottom plus eleven polygon edges per end
close each loop. The pitch-circle radius is R=p/[2 sin(pi/22)]=0.864821438 m.
End centers: X=±1.6 m, Y=0.08+R. Each shoe's massive box is 0.73p x 0.12 x
0.65 m, density 7800 kg/m³, mass 109.3248 kg. Hinges connect at pitch points
outside the short pad ends; these connectors are ideal massless constraints.
There are 96 massive shoes and 96 hinge pins across both loops.

All wheel support cylinders have radius R cos(pi/22)-0.065=0.791018803 m,
width 0.46 m, density 2200 kg/m³, mass about 1989.317 kg.
Each rear drive wheel has 22 box teeth, 0.16 x 0.035 x 0.46 m, centered at
radius R-0.065 and angles pi/2 + j*2pi/22. These collision boxes enter the
gaps between shoe pads. No prescribed shoe motion or invisible carry/drive
constraint substitutes for engagement. Tooth-root collision shapes overlap
the cylinder for a robust compound representation. Assigned assembly mass
adds a full box mass per tooth (5.6672 kg) and its parallel-axis inertia; this
is a declared approximate assembly mass model, not a CAD union-volume model.
Total initial dynamic mass is approximately 20401.806 kg.

Collision filtering rejects only adjacent shoes within the same loop, including
the closing pair. Other self-contact and cross-loop contact remain enabled.
The hull fits between the two belts. Frame-ground and other hull contacts are
now physical, unlike the collision-free single-track frame prototype.

Intermediate rollers, a moving idler tensioner, shoe pin collision solids,
obstacles and the crane superstructure remain pending. This prototype is not
the final full-mechanics acceptance scene.

## Controllers and numerical method
Each twin-track input u is -1,0,+1 (negative is forward).
For u!=0:
    torque = clip(20000*(5*u - omega_relative), -100000, +100000) Nm.
For u==0:
    torque = clip(-2000*omega_relative, -100000, +100000) Nm.
The 5 rad/s command is a force-limited speed-controller target, not a guaranteed
wheel speed. Stalling/slipping are possible. The larger torque is required for
the approximately 20-ton assembly to overcome skid-turn friction.
Power/work diagnostics use torque times wheel/hull relative angular speed.

Gravity is applied by Chrono to all moving masses. NSC contacts use friction
0.8, restitution zero, 0.001 m envelope/margin and 0.05 m/s recovery speed.
Twin mode uses Chrono's BB solver, 120 iterations, omega 0.8, sharpness 1,
without explicitly enabling warm start; h=0.0005 s. The pinned upstream
demo_VEH_Marder.cpp provided a reference for BB settings and substep size.
The larger PSOR/coarser-step experiments did not meet the pin-drift checks and
were rejected. This does not establish universal solver accuracy.
The single-track ground settings remain unchanged. The original fixed-bearing
bench now also uses 0.001 m contact margins and the 0.05 m/s recovery cap;
the new energy check exposed excessive stabilization energy with its earlier
default contact settings.

The implemented equations are the rigid-body Lagrangian and constraint/impulse
equations documented in physics.md and track_rig.md. The motor law is external
nonconservative torque; friction is dissipative; constraint stabilization is
numerical. The energy diagnostic includes every massive shoe, wheel, tooth
assembly and hull. A source-work sanity bound is tested; no conservative-energy
claim is made for driven/skidding ground contact.

## Measured prototype checks — November 5, 2026
After one second settling, equal forward commands for two seconds:
- Forward center-of-mass travel: 4.11802 m.
- Lateral travel: -0.197037 m.
- Final heading: +0.0277698 rad (about 1.59 degrees).
- Peak pin separation: 0.00427529 m.
- Hull local up projected onto world up: 1.000000 (rounded).
- Mechanical energy gain: 80615.5 J; motor source work: 394785 J.

A separate settled scene with opposite commands for three seconds:
- Final heading: -1.01337 rad (about 58.1 degrees right).
- Final yaw rate: -0.0145175 rad/s; turn rate is not constant/guaranteed.
- Peak pin separation: 0.00160657 m.
- All shoe positions stayed finite.

Declared test bounds: >0.15 m forward travel, <0.2 m lateral travel and
<0.15 rad heading departure for this straight-drive schedule; pin separation
<0.035 m; energy gain no more than source work +1000 J numerical allowance.
Opposite-track commands must produce <-0.03 rad heading change. These are
limited prototype checks. The noticeable straight-drive drift, variable turning,
quantitative timestep convergence, longer-duration runs, slope/tipping limits,
drive efficiency and loaded crane response still need refinement/validation.


The earlier fixed-bench coast-speed assertion was replaced with a physically
relevant source-work/energy check: releasing the motor must do nonpositive
bearing-drag work, with mechanical energy gain bounded by work +500 J numerical
allowance. Gravity can increase belt speed during settling, so monotonic speed
was not a valid criterion. The original default contact settings produced
+2690.74 J during a one-second coast and were rejected. With the corrected small
margins/recovery cap, the same check measured +18.5027 J versus -0.111021 J
bearing work, within the declared prototype allowance. The fixed bench's full
eight-second pin-gap peak was 0.0154711 m. These residuals remain numerical
error, not physical energy production.

Regression status: all six test executables passed after correction. In the
full regression run, chassis_checks passed in 65.98 s; the subsequently corrected
fixed-bearing energy check passed on rerun in 5.96 s. No real-time framerate is
inferred from these batch-test durations. ./build/track_rig --smoke captures
60 twin-track rendered frames into chassis.png; earlier single/bench smoke modes
retain 120 frames. No video recording is supplied.
