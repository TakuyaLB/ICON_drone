"""Test the return-task reference across full-distance starts."""
import argparse,json
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser();p.add_argument('--num_envs',type=int,default=16);p.add_argument('--seed',type=int,default=123);p.add_argument('--push',type=float,default=.035);p.add_argument('--hold_time',type=float,default=1.);AppLauncher.add_app_launcher_args(p);args=p.parse_args();app=AppLauncher(args).app
try:
 import gymnasium as gym,torch
 from probe_asset import prepare_probe_asset as prepare_asset
 prepare_asset();import icon_tasks
 from icon_tasks.probe_env import IconProbeReturnEnvCfg
 from probe_reference import reference
 cfg=IconProbeReturnEnvCfg();cfg.scene.num_envs=args.num_envs;cfg.sim.device=args.device;cfg.seed=args.seed;cfg.hold_time_s=args.hold_time
 env=gym.make('Isaac-ICON-Probe-Return-v0',cfg=cfg);env.reset();e=env.unwrapped
 finished=torch.zeros(args.num_envs,dtype=torch.bool,device=e.device);success=finished.clone();contact=finished.clone();reasons={k:finished.clone() for k in ('altitude','tilt','force','timeout')}
 maxhold=torch.zeros(args.num_envs,device=e.device);finalerror=torch.zeros_like(maxhold)
 for step in range(e.max_episode_length+1):
  contact|=e.contact_done&~finished
  maxhold=torch.maximum(maxhold,e.hold)
  dist=torch.linalg.norm(e.robot.data.root_pos_w-e.start_pos,dim=-1)
  _,_,done,timeout,info=env.step(reference(e,push_speed=args.push))
  first=(done|timeout)&~finished;success|=first&e.last_success
  finalerror=torch.where(first,dist,finalerror)
  for k in reasons:reasons[k]|=first&e.last_done_reasons[k]
  finished|=first
  if step%250==0:print('REFERENCE STEP',step,'contact',int(contact.sum()),'success',int(success.sum()),'maxhold',float(maxhold.max()),flush=True)
  if finished.all():break
 print('REFERENCE RESULT',json.dumps({'episodes':int(finished.sum()),'contact_completed':int(contact.sum()),'successes':int(success.sum()),'reasons':{k:int(v.sum()) for k,v in reasons.items()},'max_hold_s':float(maxhold.max()),'max_final_error_m':float(finalerror.max()),'steps':step+1}),flush=True)
 env.close()
except BaseException:
 import traceback,sys,os
 traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
