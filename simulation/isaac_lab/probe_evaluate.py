"""Evaluate stable-contact and return policy, one full episode per environment."""
import argparse,json
from pathlib import Path
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser();p.add_argument('--checkpoint',required=True);p.add_argument('--num_envs',type=int,default=16);p.add_argument('--seed',type=int,default=123);AppLauncher.add_app_launcher_args(p);args=p.parse_args();app=AppLauncher(args).app
try:
 import gymnasium as gym,torch
 from rsl_rl.runners import OnPolicyRunner
 from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
 from probe_asset import prepare_probe_asset as prepare_asset
 prepare_asset();import icon_tasks
 from icon_tasks.probe_env import IconProbeReturnEnvCfg
 from icon_tasks.agents import IconPpoCfg
 checkpoint=Path(args.checkpoint).resolve();saved=json.loads((checkpoint.parent/'task_parameters.json').read_text())
 if saved.get('controller_interface')!='probe_return_v1':raise ValueError('Incompatible task checkpoint')
 cfg=IconProbeReturnEnvCfg();cfg.scene.num_envs=args.num_envs;cfg.sim.device=args.device;cfg.seed=args.seed;cfg.near_start_fraction=0.
 for name in ('force_min_n','force_max_n','hold_time_s','tip_tolerance_m','return_hold_time_s','return_tolerance_m','stable_speed_m_s','stable_angular_speed_rad_s','stable_tilt_deg','contact_torque_compensation'):
  if name in saved:setattr(cfg,name,saved[name])
 env=RslRlVecEnvWrapper(gym.make('Isaac-ICON-Probe-Return-v0',cfg=cfg));e=env.unwrapped
 agent=IconPpoCfg();agent.device=args.device
 runner=OnPolicyRunner(env,agent.to_dict(),log_dir=None,device=e.device);runner.load(str(checkpoint));policy=runner.get_inference_policy(device=e.device);obs=env.get_observations()
 finished=torch.zeros(args.num_envs,dtype=torch.bool,device=e.device);success=finished.clone();contact=finished.clone();reasons={k:finished.clone() for k in ('altitude','tilt','force','timeout')}
 maxspeed=torch.zeros(args.num_envs,device=e.device);maxangular=maxspeed.clone();maxtilt=maxspeed.clone();maxdrift=maxspeed.clone();peakforce=maxspeed.clone();finalerror=maxspeed.clone()
 arm_min=torch.full_like(maxspeed,float('inf'));arm_max=torch.full_like(maxspeed,-float('inf'))
 for step in range(e.max_episode_length+1):
  with torch.inference_mode():
   speed,angular,cosine,_=e._stability();_,_,_,_,force=e._metrics()
   holding=(~e.returning)&(e.hold>0)&~finished
   maxspeed=torch.where(holding,torch.maximum(maxspeed,speed),maxspeed)
   maxangular=torch.where(holding,torch.maximum(maxangular,angular),maxangular)
   maxtilt=torch.where(holding,torch.maximum(maxtilt,torch.rad2deg(torch.acos(cosine))),maxtilt)
   drift=torch.linalg.norm(e.robot.data.root_pos_w-e.contact_anchor,dim=-1)
   maxdrift=torch.where(holding,torch.maximum(maxdrift,drift),maxdrift)
   peakforce=torch.where(~finished,torch.maximum(peakforce,force),peakforce)
   error=torch.linalg.norm(e.robot.data.root_pos_w-e.start_pos,dim=-1)
   angle=e.robot.data.joint_pos[:,e.joint_ids[0]]
   arm_min=torch.where(~finished,torch.minimum(arm_min,angle),arm_min)
   arm_max=torch.where(~finished,torch.maximum(arm_max,angle),arm_max)
   obs,_,done,_=env.step(policy(obs))
  contact|=e.contact_done&~finished
  first=done.bool()&~finished;success|=first&e.last_success;finalerror=torch.where(first,error,finalerror)
  for k in reasons:reasons[k]|=first&e.last_done_reasons[k]
  finished|=first
  if finished.all():break
 print('RETURN EVALUATION',json.dumps({'episodes':int(finished.sum()),'contact_completed':int(contact.sum()),'successes':int(success.sum()),'reasons':{k:int(v.sum()) for k,v in reasons.items()},'max_contact_speed_m_s':float(maxspeed.max()),'max_contact_angular_speed_rad_s':float(maxangular.max()),'max_contact_tilt_deg':float(maxtilt.max()),'max_contact_drift_m':float(maxdrift.max()),'max_success_return_error_m':float(finalerror[success].max()) if success.any() else None,'max_sampled_force_n':float(peakforce.max()),'min_arm_angle_rad':float(arm_min.min()),'max_arm_angle_rad':float(arm_max.max()),'steps':step+1}),flush=True)
 env.close()
except BaseException:
 import traceback,sys,os
 traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
