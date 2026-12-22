# Aerial transducer contact task

The intended system is ICON's camera-free Fast-Drone-250, retaining its cased
NUC, with a three-joint manipulator mounted underneath. The end effector is a
fixed transducer that must remain against a vertical target surface. It does
not grasp objects or carry a separate payload. The transducer, its mount,
actuators and wiring must all be included in the manipulator's mass budget.

This is a task specification for an approximate prototype. The drone and arm
CAD are unfinished, and the prototype cannot yet establish hardware contact
performance. The drone assumptions are recorded in
[the vehicle model notes](drone_250_model.md), and the launcher setup is in
[the Isaac Sim guide](isaac_sim.md).

## Implemented prototype

The launcher can attach an opt-in arm to `fast250`. Its configuration is
[`simulation/isaac/models/planar_arm.json`](../simulation/isaac/models/planar_arm.json).
The three link lengths are **0.09, 0.08 and 0.06 m**, followed by a **0.02 m**
transducer surrogate. The estimated arm assembly adds **0.230 kg**, giving
**1.755 kg** for the combined default vehicle. These are editable development
placeholders. Joint limits, torque limits, speed limits, drive stiffness and
damping are also provisional.

The physical articulation has three Y-axis revolute joints with torque-limited
position drives, allowing arm reactions to act on the drone. The initial joint
angles are `[0, 0, 0]`, extending the arm horizontally forward along +X. This
is an initial development pose, not a finalized folded landing configuration.
The actual mechanism and landing-clearance requirements remain unresolved.

```bash
cd ~/ICON
# Inspect the combined physical model without starting Isaac:
python3 simulation/isaac/run.py --arm --check
# Hold the arm at its initial joint targets:
bash simulation/isaac/run.sh --arm
# Add the joint-motion demonstration and a vertical target wall:
bash simulation/isaac/run.sh --arm --arm-demo --contact-wall
```

All arm options apply only to Fast250. `--arm-demo`, `--contact-wall` and
`--arm-config /path/to/arm.json` require `--arm`. Flight still requires PX4
commands through QGroundControl or the configured control interface.

The optional motion demonstration uses a six-second cosine cycle from the
initial angles to offsets `[0.18, -0.32, 0.14]` radians and back. It activates
above a drone world Z position of 1 m and returns toward the initial pose
below 0.8 m. These thresholds use the Isaac world frame, not QGC's
home-relative altitude. Joint targets are rate limited; this demonstration
does not command flight or approach the wall.

The wall's front plane is at world X = 1 m, with outward normal `[-1, 0, 0]`
and a marked target at `[1, 0, 1]` m. The diagnostics filter contacts to the
transducer/wall pair and report compressive normal force, face position, gap
and alignment error. They do not provide a complete force/torque sensor or
measure friction force. A normal shutdown writes arm statistics and, when
enabled, wall diagnostics to `build/isaac/fast250_arm_run.json` (or the selected
`--output-dir`). This is a summary, not a full flight/contact time series.

There is no contact-force controller, autonomous approach, RL environment or
trained policy yet. `desired_normal_force_n` remains `null`; the run report
does not declare contact-hold success. The original drone-only flight check
does not validate this new arm assembly. Ground stability, flight with the
arm and sustained contact require their own runtime validation.

## Confirmed geometry and conventions

Use the drone's forward-left-up (FLU) body frame: +X forward, +Y left and +Z up.
The three revolute joints have parallel Y axes at separate joint locations.
They swing the arm forward and backward in the vertical X-Z plane. They are
not three joints on one coincident shaft. The transducer is rigidly attached
to the final link, with its sensing/contact face defined explicitly in that
link's frame.

At a nonsingular configuration, this planar 3R chain can control two planar
position coordinates and one in-plane orientation. It cannot independently
correct a sideways target offset or arbitrary out-of-plane orientation.
Drone translation and attitude must supply the remaining motion. In
particular, lateral positioning and yaw must align the arm's plane with the
target, while flight stabilization remains coupled to the contact reaction.

For the initial task, define a vertical wall in world coordinates with a
target patch, a target point and a unit normal pointing from the wall toward
the drone. The transducer face normal points toward the wall at contact.
Record the wall transform independently of the drone so that contact and
alignment errors are measured in a consistent frame.

## Parameters still to establish

| Quantity | Current knowledge | Prototype treatment |
| --- | --- | --- |
| Mount location | Underside of the drone | Explicit estimated translation and orientation |
| Link lengths and joint offsets | Unknown | Editable geometric placeholders |
| Link, actuator, mount and transducer masses | Unknown | Explicit component estimates; recompute mass, center of mass and inertia |
| Joint travel, speed and torque limits | Unknown | Finite provisional limits, identified as unmeasured |
| Joint control and transmission | Unknown | Provisional position control with effort and speed limits |
| Transducer dimensions and face orientation | Fixed end effector; exact geometry unknown | Simple contact pad with a defined face frame |
| Desired normal contact force | Not decided | Configurable experimental value; no hardware requirement inferred |
| Contact compliance and friction | Unknown | Explicit simulation assumptions to be calibrated |
| Force and target sensing on the aircraft | Not decided | Keep simulator diagnostics distinct from deployable observations |

Approximate values are for developing interfaces, resets and metrics. They
are not measurements, safe hardware operating limits or final design targets.
Mass and inertia must change together when varying the prototype. Do not add
a generic carried-object payload on top of the NUC and complete manipulator.

Check arm clearance against the frame, propellers, landing supports and
ground throughout the intended joint range. Define a folded configuration
for spawning, takeoff and landing. The final mechanism may require different
landing supports or a different folded pose; the current frame cannot be
assumed to provide enough clearance.

## Staged development and evaluation

1. **Hover with the arm held in fixed poses.** Establish trim, motor headroom,
   attitude error and position error as the arm changes the center of mass.
   Use physical joint actuation to hold each pose so its loads are represented.
2. **Hover while the arm moves.** Use bounded joint trajectories and measure
   drone disturbance, joint tracking, actuator saturation and recovery.
3. **Approach a vertical surface.** Move the transducer to a standoff pose and
   align its face with the target patch. Limit approach speed before contact.
4. **Establish and maintain contact.** Increase contact demand gradually, then
   maintain the target position, face alignment and normal force within
   configured tolerances for a configured continuous dwell time.
5. **Withdraw and land.** Release contact smoothly, retreat to a standoff pose,
   fold the arm and land without using the transducer as a landing support.

Advance after repeatable evaluation of the preceding stage. Log failures as
well as successful episodes. A policy that succeeds in hover has not yet
demonstrated stable contact.

## Contact objective and measurements

Treat normal force as positive in compression. Report the force component
along the wall's outward normal, the tangential component, and the frame in
which each is expressed. Use contact impulse divided by the relevant physics
step only when the chosen API supplies impulse rather than force; do not
confuse a per-step impulse with a force measurement.

Contact-hold success requires all of the following continuously over the
configured dwell interval:

- Contact occurs at the transducer face inside the target patch.
- Normal force remains in the chosen force band.
- Face alignment and target-position errors stay within their tolerances.
- Tangential motion stays below the allowed sliding tolerance.
- The drone remains controllable and no forbidden body contact occurs.

The force band, dwell time and tolerances are task parameters still to be
chosen. Until the intended force is known, use provisional values to test
measurement and control behavior and label the results accordingly. A
position-only reward must not count penetration or a high-speed impact as
successful contact.

Record peak normal force, contact-loss count and duration, sliding distance,
approach speed at first contact, normal-force tracking error, joint tracking
error, motor and joint saturation, and drone attitude/position error. Require
continuous dwell rather than accumulating disconnected touches. Configure
termination conditions for excessive impact, loss of flight control,
unrecoverable saturation, joint-limit violations and wall contact by parts
other than the transducer. Separate physical collision geometry from visual
detail so decorative features do not define the contact task accidentally.

Begin with a rigid, stationary, vertical target and a simple transducer pad.
Target motion, uncertain wall pose and more detailed compliance can follow
once the contact loop and its measurements are verified. Contact timestep,
solver settings and material parameters must be checked for stable and
consistent measured forces before interpreting policy performance.

## Controller and policy boundary

The initial recommendation is a policy producing bounded drone-motion
commands together with joint-position targets, while an inner controller
stabilizes flight. The exact drone command interface, action rate and joint
control mode remain design choices. Specify frames, units, limits and command
timeouts before training; avoid an ambiguous action called simply “throttle”
or “move forward.”

PX4 is the current flight-validation controller. A scalable Isaac Lab
training controller may approximate that behavior, but it must be compared
with the PX4 simulation on hover, setpoint tracking, moving-arm disturbances
and sustained contact loads. Policy success with an idealized training
controller does not establish success through PX4. Keep the policy interface
stable enough to make that comparison possible.

The eventual actor observations should reflect sensors and estimates that
will exist on the aircraft: drone state estimates, joint measurements, and
target information from a defined source. Removing the camera means target
pose sensing needs an explicit plan; do not assume onboard vision remains
available. Force sensing is also undecided. Simulator contact forces and
exact target state may be used for diagnostics, rewards and a privileged
critic; they must not silently become actor inputs unless equivalent
deployment sensing or estimation is planned and modeled.

## Replacing the approximation

Keep geometry, inertial properties, joint definitions, actuation, contact
parameters and task tolerances in identifiable configuration fields. Preserve
stable body, joint and transducer-frame names where the final mechanism
allows it. Replace the physical specification from CAD and measurements,
then repeat the staged evaluation above.

Recheck total mass, pose-dependent center of mass, inertia, rotor thrust
headroom, joint torque margins, collision clearance and contact behavior.
CAD can improve geometry and inertial estimates; motor thrust curves,
actuator response, friction and transducer compliance still require their own
evidence. Update parameter ranges using that evidence rather than retaining
arbitrary uncertainty ranges. Policy retraining or fine-tuning may be needed,
especially after changes to joint placement, available torque or contact
properties.
