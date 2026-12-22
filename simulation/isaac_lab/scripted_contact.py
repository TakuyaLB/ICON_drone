"""Reference approach using simulated tip pose and contact force, not a learned policy."""
import argparse
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser();p.add_argument('--no_force',action='store_true');AppLauncher.add_app_launcher_args(p);args=p.parse_args();app=AppLauncher(args).app
try:
 import gymnasium as gym
 import torch
 from prepare_asset import prepare_asset
 prepare_asset()
 import icon_tasks
 from icon_tasks.env import IconArmEnvCfg
 cfg=IconArmEnvCfg();cfg.scene.num_envs=1;cfg.sim.device=args.device
 env=gym.make('Isaac-ICON-Screw-Velocity-v0',cfg=cfg);env.reset();e=env.unwrapped
 best=10.;maxf=0.;successes=0;resets=0
 for step in range(750):
  tip,axis,d,alignment,normal=e._metrics()
  best=min(best,float(d[0]));maxf=max(maxf,float(normal[0]))
  err=e.target-tip
  # Oracle force-based reference: lateral/vertical position servo, slow axial approach.
  v=2.0*err
  v[:,0]=torch.where(err[:,0]>.02,(1.2*err[:,0]).clamp(0.,.12),((1.-normal)*.035).clamp(-.08,.04))
  if args.no_force:v[:,0]=torch.where(err[:,0]>.03,(1.2*err[:,0]).clamp(0.,.12),torch.full_like(err[:,0],.035))
  v[:,1:]=v[:,1:].clamp(-.1,.1)
  q=e.robot.data.root_quat_w
  yaw=torch.atan2(2*(q[:,0]*q[:,3]+q[:,1]*q[:,2]),1-2*(q[:,2]**2+q[:,3]**2));c=torch.cos(yaw);s=torch.sin(yaw)
  action=torch.zeros((1,5),device=e.device)
  action[:,0]=(c*v[:,0]+s*v[:,1])/.5;action[:,1]=(-s*v[:,0]+c*v[:,1])/.5;action[:,2]=v[:,2]/.3
  obs,reward,done,truncated,info=env.step(action)
  successes+=int(info.get('log',{}).get('Metrics/success_fraction',0));resets+=int(done.sum()+truncated.sum())
  if step%50==0 or done.any():print('REF',step,'tip_error',err.tolist(),'force',normal.tolist(),'hold',e.hold.tolist(),'done',done.tolist(),flush=True)
  if successes:break
 print('REFERENCE RESULT', 'successes',successes,'resets',resets,'closest_m',best,'max_force_n',maxf,flush=True)
 env.close()
except BaseException:
 import traceback,sys,os
 traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
