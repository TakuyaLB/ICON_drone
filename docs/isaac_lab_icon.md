> **Historical task:** This page describes the earlier contact-only task. The
> current recommended run is the [probe-equipped contact-and-return policy](isaac_lab_probe.md),
> documented in the [current architecture and policy report](ICON_probe_policy_architecture.pdf).

# ICON drone-arm screw-contact task

This Isaac Lab task uses the CAD-based drone, its measured mass properties, and
one revolute arm. A fixed vertical wall carries a cylindrical **10 mm diameter
screw-head proxy**. The missing probe is represented by a 4.5 mm radius
collision sphere on the end of the arm; it adds no mass. The detailed distal
servo visual is taken from the STEP assembly and adds no mass or collision.
The actual probe and screw dimensions can replace these placeholders later.

## Run

On the current installation:

```bash
cd ~/ICON
bash simulation/isaac_lab/run.sh smoke.py --headless --device cuda:0
bash simulation/isaac_lab/run.sh contact_smoke.py --headless --device cuda:0
bash simulation/isaac_lab/run.sh controller_smoke.py --headless --device cuda:0
bash simulation/isaac_lab/run.sh controller_axes_smoke.py --headless --device cuda:0
bash simulation/isaac_lab/run.sh train.py --headless --device cuda:0 --num_envs 4 --max_iterations 500
```

The contact check verifies that separated objects have no filtered force and
that a controlled collision reports force in the expected direction. The two
controller checks exercise hover, arm movement, velocity and yaw commands.
The final command starts PPO training from scratch. Check GPU memory before
increasing parallelism: the CAD visual is large. Logs and checkpoints are placed under
`logs/rsl_rl/icon_screw_velocity/<timestamp>/`. Task parameters are saved beside
each checkpoint. The USD is regenerated at `build/isaac/icon_cad_r_lab.usdc`
from the CAD and mass data on each run.

To inspect the evaluated checkpoint in the Isaac window:

```bash
bash simulation/isaac_lab/run.sh play.py --device cuda:0 --checkpoint simulation/isaac_lab/checkpoints/screw_contact_v1/model.pt
```

Use `--headless --steps 750` for a bounded playback without a window. Playback
starts at the original distance by default; set `--near_fraction` to change it.
A checkpoint from a smoke run is not necessarily a capable policy.

Force and duration values are **provisional training parameters**, not probe
requirements. For example:

```bash
bash simulation/isaac_lab/run.sh train.py --headless --device cuda:0 --num_envs 4 --max_iterations 500 --force_min 0.2 --force_max 3.0 --hold_time 0.5 --tip_tolerance 0.012
```

The force arguments are in newtons, time in seconds and distance in metres.
The current excessive-force termination threshold is 10 N. Playback reads the
saved settings when available. The trained force band should be reconsidered
when the transducer and surface requirements are known.

The tested local Python dependencies live in `build/isaac_lab_deps`, a generated
folder that is not tracked in Git. If it is cleared, reinstall compatible
Isaac Lab/RSL-RL dependencies or adapt `run.sh`. This setup used Isaac Lab
2.3.1, Isaac Sim 5.1, RSL-RL 3.0.1, and TensorDict 0.7.2.


## Demonstrations and evaluation

`imitate.py` trains a neural policy from a pose-based scripted demonstrator and
adds examples from its own rollouts. The demonstrator does not use measured
contact force. This is imitation learning, and does not by itself demonstrate
that PPO improved the policy. To seed and then fine-tune with PPO:

```bash
bash simulation/isaac_lab/run.sh imitate.py --headless --device cuda:0 --num_envs 64 --rounds 10
bash simulation/isaac_lab/run.sh train.py --headless --device cuda:0 --num_envs 64 --max_iterations 100 --near_fraction 0.3 --initial_noise 0.005 --learning_rate 0.000001 --freeze_observation_stats --resume logs/rsl_rl/icon_screw_velocity/YOUR_IMITATION_RUN/model_9.pt
```

Test the resulting checkpoint on fresh, full-distance episodes (the default):

```bash
bash simulation/isaac_lab/run.sh evaluate.py --headless --device cuda:0 --num_envs 16 --seed 123 --checkpoint logs/rsl_rl/icon_screw_velocity/YOUR_RUN/model_199.pt
```

`--near_fraction 1` evaluates near-target starts instead. The packaged policy
was seeded from the pose-only reference and fine-tuned with PPO; it succeeded
in 16/16 full-distance episodes at seed 123 and 64/64 at seed 456. These tests
vary the initial horizontal position by up to 3 cm; they do not test a range
of target locations, masses or real-world sensor and actuator error. The
maximum sampled forces were 7.06 N and 7.65 N, respectively, exceeding the
provisional 3 N upper bound briefly even in successful episodes. The success
criterion requires a continuous 0.5 s inside the provisional 0.2–3 N band; it
does not require the force to remain below 3 N throughout the entire approach.
The reference demonstrations hold the arm at its starting position; in the
16-episode test the largest policy-commanded arm angle was 0.0027 rad. This
checkpoint has not learned coordinated arm repositioning across target heights.
 The result prints
success and termination counts, closest distance and peak sampled force. A
success means the temporary force, distance, alignment and dwell conditions
were met; it is not evidence of hardware performance.

## Task contract

* Each environment starts in the air. The screw face is at local environment
  coordinates `(0.635, 0, 1.5)` m and faces the drone. The drone starts near
  `(0, 0, 1.5)` m with small horizontal randomization in full-distance tests.
  Training can also start closer to the target (`--near_fraction`, default 0.7).
  Evaluation defaults to full-distance starts. The local x axis points forward. There is no learned takeoff or landing.
* Five normalized actions command forward and left velocity in the drone's
  heading frame (up to 0.5 m/s), world vertical velocity (up to 0.3 m/s),
  yaw rate (up to 0.6 rad/s), and arm position (up to +/-0.5 rad). Zero
  velocity commands slow the drone but do not hold an exact position. A
  simulated velocity and attitude controller allocates bounded rotor thrusts,
  accounting for the moving arm's simulated center of mass. Motor lag, rigid
  body dynamics and contact remain active. The arm position drive approximates
  an LX-16A; motor thrust, lag, torque and servo response remain estimates.
  The simulated controller has access to exact simulator state and has not been
  calibrated to the real aircraft. It is intended to make RL training easier,
  not to represent a validated onboard controller.
* Observations contain body velocity, gravity, relative target and arm-tip
  position, joint position and velocity, last servo command and simulated motor
  speeds. Pose and motor speeds are simulator state; availability on the real
  system must be checked. Contact force is used to score the task, and is not
  assumed to be available as a policy observation.
* Reward favors reaching and aligning the arm tip, then contact within the
  configurable force band; sustained valid contact is rewarded and ends the
  episode. Force is measured by a filtered PhysX contact sensor against the
  screw only. Episodes also terminate for a large contact force, extreme tilt,
  height limits or timeout. Contact durations and force limits are placeholders.
* The batched environment applies an aggregate wrench calculated from the
  individual rotors. Its simulated controller does not run PX4 or INDI in each
  environment. It should not be treated as a validated real-flight controller;
  any learned policy needs evaluation against the PX4/Pegasus setup and the
  measured hardware before deployment.
* The existing mass properties describe the current CAD; they do not account
  for a future probe. The proxy's contact dynamics, motor limits, torque,
  friction and actuator response have not been calibrated to hardware.

Checkpoints from the earlier motor-command task are incompatible with this
velocity-command interface. Playback rejects checkpoints without a matching
interface marker in `task_parameters.json`.
