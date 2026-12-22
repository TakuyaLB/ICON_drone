# Probe-equipped ICON model

**Current recommended run:** `probe_return_v1`, the probe-equipped stable
contact-and-return policy. Its checkpoint is
[`model.pt`](../simulation/isaac_lab/checkpoints/probe_return_v1/model.pt), its
recording is [here](../artifacts/probe_policy/ICON_probe_contact_return.mp4),
and the [architecture and policy report](ICON_probe_policy_architecture.pdf)
describes the current setup. The earlier contact-only and contact-return
checkpoints and their PDFs are historical, pre-probe results.

The `ICON_with_probe.step` export adds the probe assembly and contains an arm
in a different pose and with different visible dimensions from the earlier
export. The probe-equipped Isaac Lab task is separate from the prior
contact-and-return task and checkpoint. It uses the updated moving-arm and
probe visuals from the STEP file, attached to the existing arm joint. Its zero
joint position matches the pose in the new export; the arm points down by
approximately 22.5 degrees in that pose.

The presumed contact point is the center of the small outward-facing circular
end visible in the CAD. It is inferred from the exported geometry and should be
checked against the actual probe's active face. The point is approximately
`(0.23902, 0.023125, -0.10066)` m in the existing arm-joint frame, with outward
axis `(0.92388, 0, -0.38268)`. Source-file hash, frame and assumptions are in
`simulation/isaac/assets/drone_rr/probe_geometry.json`.

The existing mass, center of mass and inertia parameters remain unchanged, as
requested. No probe mass or inertia has been added; the resulting dynamics do
not represent the eventual real probe. The collision model uses a simplified
arm box and a 4.5 mm radius sphere whose outer point matches the inferred
contact face. The rest of the probe housing is visual only, so collisions with
its sides are not modeled. The contact force, surface compliance and probe
behavior are not calibrated.

## Open and check the model

```bash
cd ~/ICON
bash simulation/isaac_lab/run.sh probe_preview.py --device cuda:0
```

This displays the drone and target, with zero velocity/arm commands; it does
not load a trained policy. The script rebuilds the separate USD at
`build/isaac/icon_cad_probe_lab.usdc`. A screenshot from the placement check is
at `artifacts/probe_update/probe_preview.png`.

The contact and mass smoke check can be rerun with:

```bash
bash simulation/isaac_lab/run.sh probe_smoke.py --headless --device cuda:0
```

It checks the original arm mass and USD mass attributes, and verifies that a
forced probe-to-target contact is reported. It is not a flight or policy test.
The original CAD USD, contact-only and return tasks, and checkpoints remain
available separately.

## Training

A new policy has been trained for task `Isaac-ICON-Probe-Return-v0`. It was
seeded using 20 rounds of contact-weighted imitation, then fine-tuned with 20
small PPO updates. The prior contact-and-return checkpoint is not compatible
with the new geometry. To retrain and evaluate the new task:

```bash
bash simulation/isaac_lab/run.sh probe_imitate.py --headless --device cuda:0 \
  --num_envs 64 --rounds 20
bash simulation/isaac_lab/run.sh probe_train.py --headless --device cuda:0 \
  --num_envs 64 --max_iterations 20 --near_fraction 0.3 \
  --initial_noise 0.002 --learning_rate 0.00000001 \
  --freeze_observation_stats \
  --resume logs/rsl_rl/icon_probe_return/YOUR_IMITATION_RUN/model_19.pt
bash simulation/isaac_lab/run.sh probe_evaluate.py --headless --device cuda:0 \
  --num_envs 64 --seed 456 \
  --checkpoint logs/rsl_rl/icon_probe_return/YOUR_PPO_RUN/model_19.pt
```

The probe-return environment inherits the simulated contact-force-based
attitude compensation and phase logic from the previous task. That feedback is
idealized and would need an equivalent sensor or estimator on the real drone.

## Evaluated policy

The packaged policy completed the full stable-contact-and-return task in
16/16 episodes at seed 123 and 64/64 at seed 789. In the 64-episode test,
maximum sampled tilt during valid contact holds was 1.37 degrees; maximum
linear speed was 1.58 cm/s and maximum displacement from the start of a valid
hold was 1.64 mm. The largest final position error was 1.11 cm. The policy
moved the arm from its exported pose by about 0.38 rad to align the probe.
The maximum sampled normal force over the whole test was 6.16 N: the 3 N
upper bound applies only during the one-second qualifying hold. Force and
motion were sampled at 50 Hz, so faster peaks may be missed.

These tests use a fixed target, small randomized horizontal starting offsets,
the old mass and inertia values, simplified probe collision and idealized
simulated contact feedback; they do not establish real-flight performance.
To watch the packaged checkpoint:

```bash
bash simulation/isaac_lab/run.sh probe_play.py --device cuda:0 \
  --checkpoint simulation/isaac_lab/checkpoints/probe_return_v1/model.pt
```

Re-evaluate it on 64 full-distance starts:

```bash
bash simulation/isaac_lab/run.sh probe_evaluate.py --headless --device cuda:0 \
  --num_envs 64 --seed 789 \
  --checkpoint simulation/isaac_lab/checkpoints/probe_return_v1/model.pt
```

A recorded full-cycle run is available at
`artifacts/probe_policy/ICON_probe_contact_return.mp4`. It completed after
14.8 seconds of simulated time and returned within about 4.7 mm of the starting
position. The accompanying CSV contains the video's 25 Hz telemetry; it can
miss faster changes. The contact face, force band and duration remain
provisional.
