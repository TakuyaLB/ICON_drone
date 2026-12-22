"""Compare saved probe policies on repeatable full-distance starts."""
import argparse,json
from pathlib import Path
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser();p.add_argument('--checkpoints',nargs='+',required=True);p.add_argument('--num_envs',type=int,default=16);p.add_argument('--seed',type=int,default=123);AppLauncher.add_app_launcher_args(p);args=p.parse_args();app=AppLauncher(args).app
try:
 import gymnasium as gym,torch
 from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
 from rsl_rl.runners import OnPolicyRunner
 from probe_asset import prepare_probe_asset
 prepare_probe_asset();import icon_tasks
 from icon_tasks.probe_env import IconProbeReturnEnvCfg
 from icon_tasks.agents import IconPpoCfg
 cfg=IconProbeReturnEnvCfg();cfg.scene.num_envs=args.num_envs;cfg.sim.device=args.device;cfg.seed=args.seed;cfg.near_start_fraction=0.
 env=RslRlVecEnvWrapper(gym.make('Isaac-ICON-Probe-Return-v0',cfg=cfg));e=env.unwrapped
 agent=IconPpoCfg();agent.device=args.device
 runner=OnPolicyRunner(env,agent.to_dict(),log_dir=None,device=e.device)
 for file in args.checkpoints:
  path=Path(file).resolve();settings=json.loads((path.parent/'task_parameters.json').read_text())
  if settings.get('controller_interface')!='probe_return_v1':raise ValueError('Incompatible checkpoint')
  for key in ('force_min_n','force_max_n','hold_time_s','tip_tolerance_m','return_hold_time_s','return_tolerance_m','stable_speed_m_s','stable_angular_speed_rad_s','stable_tilt_deg','contact_torque_compensation'):
   if key in settings and getattr(cfg,key)!=settings[key]:raise ValueError('Mismatched evaluation criteria: '+key)
  runner.load(str(path));policy=runner.get_inference_policy(device=e.device);e.seed(args.seed);obs,_=env.reset()
  finished=torch.zeros(e.num_envs,device=e.device,dtype=torch.bool);success=finished.clone();contact=finished.clone();reason={k:finished.clone() for k in ('altitude','tilt','force','timeout')}
  for step in range(e.max_episode_length+1):
   with torch.no_grad():obs,_,done,_=env.step(policy(obs))
   contact|=e.contact_done&~finished
   first=done.bool()&~finished;success|=first&e.last_success
   for k in reason:reason[k]|=first&e.last_done_reasons[k]
   finished|=first
   if finished.all():break
  print('SWEEP',json.dumps({'checkpoint':str(path),'episodes':int(finished.sum()),'contact':int(contact.sum()),'successes':int(success.sum()),'reasons':{k:int(v.sum()) for k,v in reason.items()}}),flush=True)
 env.close()
except BaseException:
 import traceback,sys,os
 traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
