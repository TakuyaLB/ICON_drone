"""Evaluate first episodes from independent full-distance or near-target starts."""
import argparse, json
from pathlib import Path
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser()
p.add_argument('--checkpoint',required=True)
p.add_argument('--num_envs',type=int,default=16)
p.add_argument('--near_fraction',type=float,default=0.)
p.add_argument('--seed',type=int,default=123)
AppLauncher.add_app_launcher_args(p);args=p.parse_args()
if args.num_envs<1 or not 0<=args.near_fraction<=1:p.error('Invalid evaluation settings')
app=AppLauncher(args).app
try:
 import gymnasium as gym
 import torch
 from rsl_rl.runners import OnPolicyRunner
 from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
 from prepare_asset import prepare_asset
 prepare_asset()
 import icon_tasks
 from icon_tasks.env import IconArmEnvCfg
 from icon_tasks.agents import IconPpoCfg
 checkpoint=Path(args.checkpoint).resolve()
 saved=json.loads((checkpoint.parent/'task_parameters.json').read_text())
 if saved.get('controller_interface')!='heading_velocity_v1':raise ValueError('Incompatible controller interface')
 cfg=IconArmEnvCfg();cfg.scene.num_envs=args.num_envs;cfg.sim.device=args.device;cfg.seed=args.seed
 for name in ('force_min_n','force_max_n','hold_time_s','tip_tolerance_m'):
  setattr(cfg,name,saved[name])
 cfg.near_start_fraction=args.near_fraction
 env=RslRlVecEnvWrapper(gym.make('Isaac-ICON-Screw-Velocity-v0',cfg=cfg))
 e=env.unwrapped
 agent=IconPpoCfg();agent.device=args.device
 runner=OnPolicyRunner(env,agent.to_dict(),log_dir=None,device=args.device);runner.load(str(checkpoint))
 policy=runner.get_inference_policy(device=e.device);obs=env.get_observations()
 finished=torch.zeros(args.num_envs,dtype=torch.bool,device=e.device)
 successes=torch.zeros_like(finished)
 reasons={name:torch.zeros_like(finished) for name in ('altitude','tilt','force','timeout')}
 closest=torch.full((args.num_envs,),float('inf'),device=e.device)
 peak_force=torch.zeros(args.num_envs,device=e.device)
 max_hold=torch.zeros(args.num_envs,device=e.device)
 min_z=torch.full((args.num_envs,),float('inf'),device=e.device)
 max_z=torch.full((args.num_envs,),-float('inf'),device=e.device)
 max_arm_angle=torch.zeros(args.num_envs,device=e.device)
 max_arm_command=torch.zeros(args.num_envs,device=e.device)
 for step in range(e.max_episode_length+1):
  with torch.inference_mode():
   _,_,distance,_,normal=e._metrics()
   closest=torch.where(~finished,torch.minimum(closest,distance),closest)
   peak_force=torch.where(~finished,torch.maximum(peak_force,normal),peak_force)
   max_hold=torch.where(~finished,torch.maximum(max_hold,e.hold),max_hold)
   min_z=torch.where(~finished,torch.minimum(min_z,e.robot.data.root_pos_w[:,2]),min_z)
   max_z=torch.where(~finished,torch.maximum(max_z,e.robot.data.root_pos_w[:,2]),max_z)
   action=policy(obs)
   max_arm_command=torch.where(~finished,torch.maximum(max_arm_command,action[:,4].abs()*.5),max_arm_command)
   max_arm_angle=torch.where(~finished,torch.maximum(max_arm_angle,e.robot.data.joint_pos[:,e.joint_ids[0]].abs()),max_arm_angle)
   obs,_,done,_=env.step(action)
  first=done.bool() & ~finished
  successes |= first & e.last_success
  for name in reasons:reasons[name] |= first & e.last_done_reasons[name]
  finished |= first
  if finished.all():break
 print('EVALUATION',json.dumps({'episodes':int(finished.sum()),'successes':int(successes.sum()),'reasons':{k:int(v.sum()) for k,v in reasons.items()},'near_fraction':args.near_fraction,'mean_closest_m':float(closest.mean()),'min_closest_m':float(closest.min()),'max_closest_m':float(closest.max()),'peak_force_max_n':float(peak_force.max()),'altitude_min_m':float(min_z.min()),'altitude_max_m':float(max_z.max()),'max_hold_s':float(max_hold.max()),'max_arm_angle_rad':float(max_arm_angle.max()),'max_arm_command_rad':float(max_arm_command.max()),'steps':step+1}),flush=True)
 env.close()
except BaseException:
 import traceback,sys,os
 traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
