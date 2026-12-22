"""Run PPO on the experimental ICON stable-contact and return task."""
import argparse
from datetime import datetime
from pathlib import Path
from isaaclab.app import AppLauncher
parser=argparse.ArgumentParser()
parser.add_argument('--num_envs',type=int,default=4)
parser.add_argument('--max_iterations',type=int,default=500)
parser.add_argument('--seed',type=int,default=42)
parser.add_argument('--force_min',type=float,default=0.2,help='Provisional minimum contact force in N')
parser.add_argument('--force_max',type=float,default=3.0,help='Provisional maximum contact force in N')
parser.add_argument('--hold_time',type=float,default=1.0,help='Provisional continuous contact duration in seconds')
parser.add_argument('--tip_tolerance',type=float,default=0.012,help='Maximum tip-to-target distance in meters')
parser.add_argument('--near_fraction',type=float,default=0.7,help='Fraction of resets initialized near the target')
parser.add_argument('--return_hold',type=float,default=1.,help='Stable hover duration at the start point')
parser.add_argument('--return_tolerance',type=float,default=.06,help='Allowed position error in metres')
parser.add_argument('--stable_speed',type=float,default=.06,help='Maximum linear speed during holds')
parser.add_argument('--stable_rate',type=float,default=.20,help='Maximum angular speed during holds')
parser.add_argument('--stable_tilt',type=float,default=5.,help='Maximum tilt during holds in degrees')
parser.add_argument('--resume',default=None,help='Initialize policy weights from a compatible checkpoint')
parser.add_argument('--initial_noise',type=float,default=.15,help='PPO action exploration standard deviation')
parser.add_argument('--learning_rate',type=float,default=.0003)
parser.add_argument('--freeze_observation_stats',action='store_true',help='Keep checkpoint observation normalization fixed')
AppLauncher.add_app_launcher_args(parser)
args=parser.parse_args()
if not (0 <= args.force_min < args.force_max < 10 and args.hold_time > 0 and args.tip_tolerance > 0 and 0 <= args.near_fraction <= 1 and args.initial_noise > 0 and args.learning_rate > 0 and args.return_hold > 0 and args.return_tolerance > 0 and args.stable_speed > 0 and args.stable_rate > 0 and 0 < args.stable_tilt < 90):
 parser.error('Require 0 <= force_min < force_max < 10 N and positive hold_time and tip_tolerance')
if args.freeze_observation_stats and not args.resume:parser.error('--freeze_observation_stats requires --resume')
launcher=AppLauncher(args);app=launcher.app
try:
 import gymnasium as gym
 import json
 from rsl_rl.runners import OnPolicyRunner
 from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
 from probe_asset import prepare_probe_asset as prepare_asset
 print("Prepared asset:",prepare_asset(),flush=True)
 import icon_tasks
 from icon_tasks.probe_env import IconProbeReturnEnvCfg
 from icon_tasks.agents import IconPpoCfg
 env_cfg=IconProbeReturnEnvCfg();env_cfg.scene.num_envs=args.num_envs;env_cfg.sim.device=args.device;env_cfg.seed=args.seed
 env_cfg.force_min_n=args.force_min;env_cfg.force_max_n=args.force_max;env_cfg.hold_time_s=args.hold_time;env_cfg.tip_tolerance_m=args.tip_tolerance;env_cfg.near_start_fraction=args.near_fraction
 env_cfg.return_hold_time_s=args.return_hold;env_cfg.return_tolerance_m=args.return_tolerance;env_cfg.stable_speed_m_s=args.stable_speed;env_cfg.stable_angular_speed_rad_s=args.stable_rate;env_cfg.stable_tilt_deg=args.stable_tilt
 agent=IconPpoCfg();agent.device=args.device;agent.seed=args.seed;agent.max_iterations=args.max_iterations;agent.policy.init_noise_std=args.initial_noise
 agent.algorithm.learning_rate=args.learning_rate
 if args.freeze_observation_stats:agent.algorithm.schedule='fixed'
 logdir=Path('logs/rsl_rl/icon_probe_return')/datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
 logdir.mkdir(parents=True,exist_ok=True)
 (logdir/'task_parameters.json').write_text(json.dumps({'controller_interface':'probe_return_v1','force_min_n':env_cfg.force_min_n,'force_max_n':env_cfg.force_max_n,'hold_time_s':env_cfg.hold_time_s,'tip_tolerance_m':env_cfg.tip_tolerance_m,'return_hold_time_s':env_cfg.return_hold_time_s,'return_tolerance_m':env_cfg.return_tolerance_m,'stable_speed_m_s':env_cfg.stable_speed_m_s,'stable_angular_speed_rad_s':env_cfg.stable_angular_speed_rad_s,'stable_tilt_deg':env_cfg.stable_tilt_deg,'contact_torque_compensation':env_cfg.contact_torque_compensation,'near_start_fraction':env_cfg.near_start_fraction,'seed':args.seed,'resume_checkpoint':args.resume,'initial_noise':args.initial_noise,'learning_rate':args.learning_rate,'freeze_observation_stats':args.freeze_observation_stats},indent=2)+'\n')
 env=gym.make('Isaac-ICON-Probe-Return-v0',cfg=env_cfg)
 env=RslRlVecEnvWrapper(env,clip_actions=agent.clip_actions)
 runner=OnPolicyRunner(env,agent.to_dict(),log_dir=str(logdir),device=agent.device)
 if args.resume:
  import torch
  resume=Path(args.resume).resolve();previous=json.loads((resume.parent/'task_parameters.json').read_text())
  if previous.get('controller_interface')!='probe_return_v1':raise ValueError('Incompatible controller interface')
  runner.load(str(resume),load_optimizer=False)
  with torch.no_grad():runner.alg.policy.std.fill_(args.initial_noise)
  if args.freeze_observation_stats:runner.alg.policy.update_normalization=lambda obs:None
 runner.learn(num_learning_iterations=args.max_iterations,init_at_random_ep_len=True)
 print("TRAINING COMPLETED",args.max_iterations,"iteration(s); log:",logdir,flush=True)
 env.close()
except BaseException:
 import traceback
 traceback.print_exc()
 import sys, os
 sys.stdout.flush();sys.stderr.flush()
 os._exit(1)
finally:app.close()
