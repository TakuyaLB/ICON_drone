"""Evaluate a pose-only reference on full-distance starts; no force observation."""
import argparse,json
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser();p.add_argument('--num_envs',type=int,default=16);p.add_argument('--speed',type=float,default=.08);p.add_argument('--push',type=float,default=.035);p.add_argument('--seed',type=int,default=123)
AppLauncher.add_app_launcher_args(p);args=p.parse_args();app=AppLauncher(args).app
try:
 import torch,gymnasium as gym
 from prepare_asset import prepare_asset
 prepare_asset()
 import icon_tasks
 from icon_tasks.env import IconArmEnvCfg
 cfg=IconArmEnvCfg();cfg.scene.num_envs=args.num_envs;cfg.sim.device=args.device;cfg.seed=args.seed
 env=gym.make('Isaac-ICON-Screw-Velocity-v0',cfg=cfg);env.reset();e=env.unwrapped
 finished=torch.zeros(args.num_envs,dtype=torch.bool,device=e.device);successes=finished.clone();reasons={k:finished.clone() for k in ('altitude','tilt','force','timeout')}
 for step in range(e.max_episode_length+1):
  tip,_,_,_,_=e._metrics();err=e.target-tip
  vel=2.*err;vel[:,0]=torch.where(err[:,0]>.03,(1.2*err[:,0]).clamp(0.,args.speed),torch.full_like(err[:,0],args.push));vel[:,1:]=vel[:,1:].clamp(-.1,.1)
  q=e.robot.data.root_quat_w;yaw=torch.atan2(2*(q[:,0]*q[:,3]+q[:,1]*q[:,2]),1-2*(q[:,2]**2+q[:,3]**2));c=torch.cos(yaw);s=torch.sin(yaw)
  action=torch.zeros((args.num_envs,5),device=e.device);action[:,0]=(c*vel[:,0]+s*vel[:,1])/.5;action[:,1]=(-s*vel[:,0]+c*vel[:,1])/.5;action[:,2]=vel[:,2]/.3
  _,_,done,timeout,_=env.step(action);first=(done|timeout)&~finished
  successes|=first&e.last_success
  for name in reasons:reasons[name]|=first&e.last_done_reasons[name]
  finished|=first
  if finished.all():break
 print('REFERENCE EVALUATION',json.dumps({'episodes':int(finished.sum()),'successes':int(successes.sum()),'reasons':{k:int(v.sum()) for k,v in reasons.items()},'speed':args.speed,'push':args.push,'steps':step+1}),flush=True)
 env.close()
except BaseException:
 import traceback,sys,os
 traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
