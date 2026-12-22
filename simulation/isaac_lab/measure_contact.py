"""Measure vehicle motion while the existing contact policy holds the target."""
import argparse,math,json
from pathlib import Path
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser();AppLauncher.add_app_launcher_args(p);args=p.parse_args();app=AppLauncher(args).app
try:
 import gymnasium as gym,torch
 from rsl_rl.runners import OnPolicyRunner
 from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
 from prepare_asset import prepare_asset
 prepare_asset();import icon_tasks
 from icon_tasks.env import IconArmEnvCfg
 from icon_tasks.agents import IconPpoCfg
 cfg=IconArmEnvCfg();cfg.scene.num_envs=1;cfg.sim.device=args.device;cfg.seed=123
 env=RslRlVecEnvWrapper(gym.make('Isaac-ICON-Screw-Velocity-v0',cfg=cfg));e=env.unwrapped
 agent=IconPpoCfg();agent.device=args.device
 runner=OnPolicyRunner(env,agent.to_dict(),log_dir=None,device=e.device);runner.load('simulation/isaac_lab/checkpoints/screw_contact_v1/model.pt');policy=runner.get_inference_policy(device=e.device);obs=env.get_observations()
 rows=[]
 for step in range(750):
  with torch.inference_mode():obs,_,done,info=env.step(policy(obs))
  if e.hold[0]>.001:
   vel=e.robot.data.root_lin_vel_w[0];omega=e.robot.data.root_ang_vel_b[0];g=e.robot.data.projected_gravity_b[0]
   rows.append({'speed':float(vel.norm()),'angular_speed':float(omega.norm()),'tilt_deg':math.degrees(math.acos(max(-1.,min(1.,float(-g[2]))))),'hold':float(e.hold[0])})
  if float(info['log']['Metrics/success_fraction']):break
 print('CONTACT MOTION',json.dumps({'samples':len(rows),'max_speed':max(r['speed'] for r in rows),'max_angular_speed':max(r['angular_speed'] for r in rows),'max_tilt_deg':max(r['tilt_deg'] for r in rows),'samples_data':rows}),flush=True)
 env.close()
except BaseException:
 import traceback,sys,os
 traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
