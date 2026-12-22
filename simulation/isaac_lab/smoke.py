"""Bounded reset/step smoke test for the ICON Isaac Lab environment."""
import argparse
from isaaclab.app import AppLauncher
parser=argparse.ArgumentParser();AppLauncher.add_app_launcher_args(parser);args=parser.parse_args()
app=AppLauncher(args).app
try:
 import gymnasium as gym
 import torch
 from prepare_asset import prepare_asset
 print("Prepared asset:",prepare_asset(),flush=True)
 import icon_tasks
 from icon_tasks.env import IconArmEnvCfg
 cfg=IconArmEnvCfg();cfg.scene.num_envs=2;cfg.sim.device=args.device
 env=gym.make('Isaac-ICON-Screw-Velocity-v0',cfg=cfg)
 obs,_=env.reset();print('RESET OBS',obs['policy'].shape,flush=True)
 action=torch.zeros((env.unwrapped.num_envs,5),device=env.unwrapped.device)
 for i in range(30):
  obs,reward,terminated,truncated,info=env.step(action)
  if i % 10 == 0 or terminated.any(): print('STEP',i,'pos',env.unwrapped.robot.data.root_pos_w.tolist(),'gravity',env.unwrapped.robot.data.projected_gravity_b.tolist(),'done',terminated.tolist(),flush=True)
  if not torch.isfinite(obs['policy']).all() or not torch.isfinite(reward).all():raise RuntimeError('Nonfinite observation or reward')
 print('SMOKE OK',obs['policy'].shape,'done',int(terminated.sum()),flush=True)
 env.close()
except BaseException:
 import traceback
 traceback.print_exc()
 import sys, os
 sys.stdout.flush();sys.stderr.flush()
 os._exit(1)
finally:app.close()
