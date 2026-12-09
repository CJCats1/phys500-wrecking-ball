# Coupled tracked crane / rigid-wall milestone
Run ./build/wrecking_ball (./build/track_rig is an equivalent compatibility
entry). Default scene: tracked crane, custom wrecking ball and 24 rigid blocks.
Earlier modes remain in the paused Scene menu and --chassis / --single / --bench.
The original fixed-stand experiment is preserved as ./build/coupling_lab.

Controls: W/S left track; I/K right track; J/L upper-cab slew; U/O boom down/up;
Q/E cable payout/retraction. Space pauses and N advances 0.01 simulated seconds
(20 substeps). Boom/cab target sliders command bounded motors. Reset rebuilds
all state paused. Camera follows/orbits independently of simulation. Middle-drag pans; Home resets
the camera. R rebuilds the scene paused. Active UI widgets release drive inputs.
The default explicit slow-motion factor is 0.10; the physics substep is still
0.0005 s. --headless runs three simulated seconds; --smoke renders 60 frames
and saves mounted_crane.png. These commands do not record a video.

## Geometry, mass and constraints
The twin-track machinery from chassis.md remains fully dynamic. No base pose,
orientation or track speed is prescribed. Added parts:
- Cab: 2.2 x 1.2 x 1.5 m box, 2200 kg, initial COM (-0.3,2.3,0).
  Box inertia from Chrono. A revolute bearing at (-0.3,1.7,0) permits relative
  cab/hull rotation about their common Y axis.
- Boom: 5 x 0.35 x 0.35 m box, density 800 kg/m³, mass 490 kg, initial elevation
  0.75 rad. Hinge at cab-local (0.8,0.25,0), axis cab-local +Z.
  Hard hinge limits correspond to elevation [0.25,1.25] rad about the initial
  symmetric ±0.5 rad reference. Cable anchor: boom-local (2.5,0,0).
- Ball: project-owned frictionless sphere/particle, mass 500 kg, radius 0.65 m.
  Cable acts at its center, as do gravity and normal sphere-contact impulses,
  so independent sphere spin is omitted rather than cosmetically animated.
- Initial cable length 3.5 m; ball offset from tip
  (-1.6,-sqrt(3.5²-1.6²),0). This initial displacement produces a real swing.
- Wall: 6 x 4 separate 0.72 m cubes at X=5.8 m, density 500 kg/m³,
  0.735 m center spacing; friction 0.65 and restitution 0.05 for engine contacts.

The cab/hull and boom/cab are adjacent joint pairs with collision filtered.
Other relevant engine contacts remain enabled. Turntable/windows are visual
details within the stated lumped assembly masses. The boom box is both its
mass/inertia model and mechanical collision proxy, not a separate prescribed
rendering object.

## Controller equations
Let theta be the boom's local-X elevation relative to the cab, and psi the
cab's local-X yaw relative to the hull. Targets evolve from held inputs:
theta_target' = 0.3*(O-U) rad/s, clamped to [0.25,1.25].
psi_target' = 0.4*(J-L) rad/s, wrapped periodically.
Let omega_b=(omega_boom-omega_cab)·cab_Z and
omega_s=(omega_cab-omega_hull)·hull_Y.

Slew torque:
    clip(90000*wrap(psi_target-psi)-18000*omega_s, -60000,60000) Nm.
Boom torque:
    clip(240000*(theta_target-theta)-24000*omega_b + tau_ff,
         -135000,135000) Nm.
tau_ff compensates the known boom gravity moment and measured current cable
reaction moment about the hinge:
    tau_ff = -cab_Z · [(r_COM-r_hinge) cross (m_boom*g)
                    + (r_tip-r_hinge) cross F_cable].
This is actuator feedforward under the same torque limit, not cancellation of
gravity or deletion of the cable load. Both motors apply exact opposite torques
to their receiving cab/hull bodies before the same Chrono step. Their source
work is accumulated as torque times relative angular speed times h.

Length rate is 0.5*(Q-E) m/s; length is bounded to [2,5] m. The effective rate
uses the actual clamped length difference / h. No attachment position is set
when winching. Diagnostic ideal-source winch work is -sum(T*length_rate*h).
This is still an ideal massless unilateral cable. Drum inertia/torque limits,
rope mass/material transport and obstacle contact remain unimplemented.

## Ownership and exact split
The ball has exactly one authoritative project-owned position/velocity state
and is absent from the Chrono body/collision/integration list. Project code
evaluates its gravity, cable/contact impulses and drift. It never receives
engine gravity or an additional engine integration step.

For each h=0.0005 s:
1. Advance bounded motor targets and commanded length.
2. Kick ball velocity by g*h.
3. Select conservative bounding-sphere candidates, then perform eight alternating
   unilateral cable and sphere/OBB impulse passes at current geometry.
   Cable and contact impulses update both bodies' velocities/moments immediately
   using actual receiving mass/inertia. No equivalent penalty force is added.
4. Resolve the ball's normal ground interaction against the fixed plane if present.
5. Clear/apply drivetrain actuator torques and apply cab/boom motor pairs.
6. Chrono advances all machinery/wall bodies, hinge and track/ground contacts once.
7. Drift the project ball once. Record cable, mounting-pin and track-pin residuals.

Ball targets include actual hull/cab/boom/shoe and wall OBBs. For custom-ball
contact only, wheel cylinders use enclosing OBB proxies; the small gear teeth
are not separately resolved against the ball. Engine machinery contact still
uses the actual cylinder/tooth compound shapes. This mismatch is explicit:
near-wheel ball contact is approximate. Ball normal restitution is 0.1, without
tangential friction or CCD. Ground corrective velocity is numerical contact
stabilization, not continuous spring force.

The same-step split provides two-way reactions but does not jointly iterate
Chrono's hinge/contact solve with the custom cable solve. The limited measured
errors below are not proof of arbitrary loaded-machine accuracy. Full-system
work/energy convergence, overload/tipping envelope and detailed rope are pending.

## Current verification
See the measured results appended after the current build/test run. The core
check exercises a naturally swinging ball and visible block impact, finite
states, boom angle holding, cable/mount/track errors, bounded actuator response,
slew, winch work and loaded driving. An isolated airborne case exchanges equal/
opposite ball/hull impulses and checks total horizontal center-of-mass drift.
No classroom grade, calibrated material response or full brief completion is claimed.

### Measured run, November 5, 2026
All seven CTest executables passed in 159.11 s. The new mounted executable took
53.05 s for its combined scenarios; these are batch durations, not FPS claims.
After three seconds at h=0.0005 s with the displaced ball swinging into the wall:
- Boom elevation: 0.750405 rad for a 0.75 rad target.
- Maximum cable stretch: 0.000106189 m.
- Maximum cab/boom mounting-point separation: 1.96144e-6 m.
- Maximum track pin gap: 0.000155046 m.
- Peak cable impulse/h: 142837 N (transient impulse-based tension, not a static load).
- Peak ball contact impulse: 183.243 Ns.

After a further 0.5 s commanding slew, boom elevation and winch retraction:
- Cab yaw: 0.0807864 rad.
- Boom elevation: 0.867853 rad.
- Cable length: 3.25 m (from 3.5 m).
- Accumulated cab/boom actuator work: 3131.95 J.
- Ideal winch-source work: 1658.64 J.

After a further 0.5 s with both tracks driven forward and the load attached:
- Hull forward travel: 0.577625 m.
- Peak cable, mount and track errors remained within the preceding maxima.

In a separate 0.5 s airborne scene without ground/wall, equal/opposite 300 Ns
ball/hull kicks were exchanged before stepping. Total horizontal center-of-mass
position change was dx=-7.63278e-16 m, dz=1.09906e-16 m. This checks the linear
reaction boundary; it is not a complete angular-energy convergence study.

Bounds used: finite ball state, <0.04 m cable stretch, <0.03 m mounting separation,
<0.035 m track-pin gap, boom within 0.15 rad of its initial target in the swing
case, nonzero impact, correct slew/raise/retraction signs, loaded drive >0.02 m,
actuator effort within stated limits, and airborne horizontal COM drift <1e-5 m.
