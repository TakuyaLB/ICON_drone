"""Seed the velocity policy from a pose-based approach demonstrator (no force input)."""
import argparse, json
from datetime import datetime
from pathlib import Path
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser();p.add_argument('--num_envs',type=int,default=64);p.add_argument('--rounds',type=int,default=10);p.add_argument('--seed',type=int,default=42);p.add_argument('--speed',type=float,default=.08)
AppLauncher.add_app_launcher_args(p);args=p.parse_args();app=AppLauncher(args).app
try:
 import gymnasium as gym
 import torch
 from isaaclab.utils.math import quat_apply
 from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
 from rsl_rl.runners import OnPolicyRunner
 from probe_asset import prepare_probe_asset as prepare_asset
 prepare_asset()
 import icon_tasks
 from icon_tasks.probe_env import IconProbeReturnEnvCfg
 from probe_reference import reference
 from icon_tasks.agents import IconPpoCfg
 cfg=IconProbeReturnEnvCfg();cfg.scene.num_envs=args.num_envs;cfg.sim.device=args.device;cfg.seed=args.seed;cfg.near_start_fraction=.5
 env=RslRlVecEnvWrapper(gym.make('Isaac-ICON-Probe-Return-v0',cfg=cfg));e=env.unwrapped
 agent=IconPpoCfg();agent.device=args.device;agent.seed=args.seed
 logdir=Path('logs/rsl_rl/icon_probe_return')/('imitate_'+datetime.now().strftime('%Y-%m-%d_%H-%M-%S'));logdir.mkdir(parents=True)
 (logdir/'task_parameters.json').write_text(json.dumps({'controller_interface':'probe_return_v1','force_min_n':cfg.force_min_n,'force_max_n':cfg.force_max_n,'hold_time_s':cfg.hold_time_s,'tip_tolerance_m':cfg.tip_tolerance_m,'near_start_fraction':cfg.near_start_fraction,'seed':args.seed,'return_hold_time_s':cfg.return_hold_time_s,'return_tolerance_m':cfg.return_tolerance_m,'stable_speed_m_s':cfg.stable_speed_m_s,'stable_angular_speed_rad_s':cfg.stable_angular_speed_rad_s,'stable_tilt_deg':cfg.stable_tilt_deg,'contact_torque_compensation':cfg.contact_torque_compensation,'demonstrator_max_speed_m_s':args.speed},indent=2)+'\n')
 runner=OnPolicyRunner(env,agent.to_dict(),log_dir=None,device=args.device);net=runner.alg.policy
 runner.logger_type='tensorboard'
 optimizer=torch.optim.Adam(net.actor.parameters(),lr=0.0003)
 obs=env.get_observations();samples=[];labels=[]
 for round_idx in range(args.rounds):
  use_teacher=(torch.rand((args.num_envs,1),device=e.device)<max(.2,1.-round_idx*.1))
  batch_states=[];batch_targets=[];successes=0
  for step in range(400):
   with torch.no_grad():
    teacher=reference(e,approach_speed=args.speed)
    state=obs['policy'].clone();student=net.act_inference(obs).clamp(-1.,1.)
    batch_states.append(state);batch_targets.append(teacher.clone())
    obs,_,done,info=env.step(torch.where(use_teacher,teacher,student))
    successes+=int((done.bool() & e.last_success).sum())
  batch_states=torch.cat(batch_states);batch_targets=torch.cat(batch_targets)
  samples.append(batch_states);labels.append(batch_targets)
  net.actor_obs_normalizer.update(batch_states);net.critic_obs_normalizer.update(batch_states)
  # Keep the last 6 rounds to limit memory while including student rollouts.
  samples=samples[-6:];labels=labels[-6:]
  x=torch.cat(samples);y=torch.cat(labels)
  for epoch in range(18):
   order=torch.randperm(len(x),device=e.device)
   for ids in order.split(4096):
    pred=net.actor(net.actor_obs_normalizer(x[ids]))
    # Close-to-contact actions need substantially higher accuracy than transit.
    distance=torch.linalg.norm(x[ids,9:12]-x[ids,12:15],dim=-1)
    weight=1.+4.*torch.exp(-30.*distance)
    loss=((pred-y[ids]).square().mean(dim=-1)*weight).mean()
    optimizer.zero_grad();loss.backward();optimizer.step()
  print('IMITATION',round_idx,'samples',len(x),'loss',float(loss),'teacher_fraction',float(use_teacher.float().mean()),'successful_episodes',successes,flush=True)
  runner.save(str(logdir/f'model_{round_idx}.pt'))
 print('IMITATION COMPLETED',logdir,flush=True)
 env.close()
except BaseException:
 import traceback,sys,os
 traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
