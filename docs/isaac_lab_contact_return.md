# Stable contact and return task

> **Historical task:** This page, its checkpoint and its PDF describe the
> earlier arm geometry without the current probe. For the latest recommended
> probe-equipped policy, see the [probe guide](isaac_lab_probe.md) and
> [architecture and policy report](ICON_probe_policy_architecture.pdf).

This task extends the original contact-only simulation. The drone approaches
the screw, holds contact while remaining steady, returns to the exact position
at which the episode started and settles into a hover. The original task and
checkpoint remain available separately.

The default, provisional success conditions are:

- Contact force between 0.2 and 3 N, tip within 12 mm of the target, tip axis
  within 25 degrees of its normal, and continuously below 0.06 m/s linear
  speed, 0.20 rad/s angular speed and 5 degrees tilt for **1 second**.
- After contact, return within 6 cm of the starting body position and remain
  within the same speed, angular speed and tilt limits for **1 second**.

A hold timer resets when any of its conditions is broken. The contact reward
also penalizes linear and angular motion, tilt and displacement from the point
where a valid hold started. The return reward favors reaching the starting
point and settling. An episode still terminates if the sampled contact force
exceeds 10 N, the drone exceeds the broad altitude or tilt limits, or 30 seconds
elapse. The provisional 3 N upper band applies during the qualifying hold; it
is not a hard limit for the entire approach.

The simulated controller includes an **idealized contact-disturbance
compensation**: it uses filtered simulated screw-contact force and the known
contact point to cancel the disturbance moment. The policy also receives the
hold progress and phase, which are computed from simulated force and stability.
A physical implementation would need equivalent contact feedback or an
appropriate estimator; the simulation does not establish that the real
hardware has one. This controller is not PX4 or INDI.

## Run

```bash
cd ~/ICON
bash simulation/isaac_lab/run.sh return_play.py --device cuda:0 \
  --checkpoint simulation/isaac_lab/checkpoints/contact_return_v1/model.pt
```

To evaluate one episode per environment from full-distance starts:

```bash
bash simulation/isaac_lab/run.sh return_evaluate.py --headless --device cuda:0 \
  --num_envs 64 --seed 456 \
  --checkpoint simulation/isaac_lab/checkpoints/contact_return_v1/model.pt
```

`return_evaluate.py` reports full-cycle success and maximum tilt, speed,
angular speed and drift across sampled valid contact holds. It also reports
return error and sampled force. Full-distance evaluation varies the initial
horizontal position by up to 3 cm per axis; it does not establish robustness to
different target heights, probe geometry, mass, sensing errors or hardware.

To train from pose-based demonstrations and fine-tune with PPO:

```bash
bash simulation/isaac_lab/run.sh return_imitate.py --headless --device cuda:0 \
  --num_envs 64 --rounds 10

bash simulation/isaac_lab/run.sh return_train.py --headless --device cuda:0 \
  --num_envs 64 --max_iterations 100 --near_fraction 0.3 \
  --initial_noise 0.005 --learning_rate 0.000001 \
  --freeze_observation_stats \
  --resume logs/rsl_rl/icon_contact_return/YOUR_IMITATION_RUN/model_9.pt
```

`--hold_time`, `--return_hold`, `--return_tolerance`, `--stable_speed`,
`--stable_rate` and `--stable_tilt` control the provisional training criteria.
They are saved alongside checkpoints and restored at playback/evaluation.
A checkpoint trained for another set of criteria should be re-evaluated or
retrained when the task requirements change.

The phase-aware environment is `icon_tasks/return_env.py`. Its observation
includes the original 22 values, the start position relative to the body, the
phase flag, contact hold progress and return hold progress (28 total). The
policy outputs the same five velocity, yaw-rate and arm-position commands as the
contact-only task. It is seeded by a pose-based reference and then fine-tuned
using PPO. The reference holds the arm near its initial angle; the policy has
not been validated for coordinated arm repositioning across target heights.

## Tested checkpoint and recording

The packaged policy completed both phases in 16/16 evaluation episodes at
seed 123 and 64/64 at seed 456. In the 64-episode batch, across sampled valid
contact-hold segments, maximum tilt was 1.65 degrees, maximum linear speed
1.73 cm/s and maximum displacement from the beginning of a valid hold 5.6 mm.
The largest final position error among successful episodes was 1.94 cm. The
maximum sampled normal force over the batch was 8.43 N, which can occur outside
the 0.2–3 N hold band. These metrics are sampled at 50 Hz and do not prove
that faster peaks were absent.

The recorded episode in `artifacts/contact_return/ICON_stable_contact_return.mp4`
completed after 20.5 seconds and returned within 1.95 cm of its start. The
video's telemetry is sampled at 25 Hz; the plot-ready data and full CSV live
beside it. `ICON_stable_contact_return.pdf` in the same directory explains
the updated reward, controller assumptions and tests. These results use a
fixed target and provisional geometry and do not represent a physical flight.
