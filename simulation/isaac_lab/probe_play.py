"""Run a saved PPO policy on the screw-contact scene."""
import argparse
import json
from pathlib import Path
from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument('--checkpoint', required=True, help='Path to a model_*.pt produced by train.py')
parser.add_argument('--steps', type=int, default=1500, help='Maximum number of 50 Hz policy steps')
parser.add_argument('--near_fraction', type=float, default=0., help='Fraction of starts near the screw (default: all full-distance)')
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
if args.steps < 1 or not 0 <= args.near_fraction <= 1:
    parser.error('--steps must be positive and --near_fraction must be in [0, 1]')
app = AppLauncher(args).app
try:
    import gymnasium as gym
    import torch
    from rsl_rl.runners import OnPolicyRunner
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from probe_asset import prepare_probe_asset as prepare_asset
    prepare_asset()
    import icon_tasks
    from icon_tasks.probe_env import IconProbeReturnEnvCfg
    from icon_tasks.agents import IconPpoCfg
    checkpoint = Path(args.checkpoint).resolve()
    if not checkpoint.is_file():
        raise FileNotFoundError(checkpoint)
    cfg = IconProbeReturnEnvCfg()
    cfg.scene.num_envs = 1
    cfg.sim.device = args.device
    params = checkpoint.parent / 'task_parameters.json'
    if params.exists():
        saved = json.loads(params.read_text())
        if saved.get('controller_interface') != 'probe_return_v1':
            raise ValueError('Checkpoint uses an incompatible controller interface')
        for name, value in saved.items():
            if hasattr(cfg, name):
                setattr(cfg, name, value)
    else:
        raise ValueError('Checkpoint is missing task parameters and controller interface')
    cfg.near_start_fraction = args.near_fraction
    env = RslRlVecEnvWrapper(gym.make('Isaac-ICON-Probe-Return-v0', cfg=cfg))
    agent = IconPpoCfg()
    agent.device = args.device
    runner = OnPolicyRunner(env, agent.to_dict(), log_dir=None, device=agent.device)
    runner.load(str(checkpoint))
    policy = runner.get_inference_policy(device=env.unwrapped.device)
    obs = env.get_observations()
    successes = 0
    for step in range(args.steps):
        if not app.is_running():
            break
        with torch.inference_mode():
            obs, _, _, info = env.step(policy(obs))
        successes += int(info.get('log', {}).get('Metrics/success_fraction', 0))
    print(f'PLAY COMPLETED: {step + 1} steps, successful contact-and-return episodes: {successes}', flush=True)
    env.close()
except BaseException:
    import traceback, sys, os
    traceback.print_exc()
    sys.stdout.flush(); sys.stderr.flush()
    os._exit(1)
finally:
    app.close()
