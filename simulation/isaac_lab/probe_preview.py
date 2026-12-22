"""Open the new CAD-probe vehicle in the contact scene without loading a policy."""
import argparse,subprocess
from pathlib import Path
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser();p.add_argument('--steps',type=int,default=500);p.add_argument('--snapshot',default=None);AppLauncher.add_app_launcher_args(p);args=p.parse_args()
if args.steps<1:p.error('--steps must be positive')
if args.snapshot and not args.enable_cameras:p.error('--snapshot requires --enable_cameras')
app=AppLauncher(args).app
try:
 import gymnasium as gym,torch
 from probe_asset import prepare_probe_asset
 prepare_probe_asset();import icon_tasks
 from icon_tasks.probe_env import IconProbeReturnEnvCfg
 cfg=IconProbeReturnEnvCfg();cfg.scene.num_envs=1;cfg.sim.device=args.device
 cfg.viewer.eye=(.34,-1.28,1.90);cfg.viewer.lookat=(.32,0.,1.48);cfg.viewer.resolution=(1280,720)
 env=gym.make('Isaac-ICON-Probe-Return-v0',cfg=cfg,render_mode='rgb_array' if args.snapshot else None)
 env.reset();e=env.unwrapped;action=torch.zeros((1,5),device=e.device)
 if args.snapshot:
  e.render()
  for _ in range(12):e.sim.render()
 for step in range(args.steps):
  if not app.is_running():break
  _,_,terminated,truncated,_=env.step(action)
  if terminated.any() or truncated.any():print('PREVIEW RESET',step,flush=True)
  if args.snapshot and step==min(20,args.steps-1):
   import numpy as np
   frame=np.ascontiguousarray(e.render(),dtype=np.uint8);out=Path(args.snapshot);out.parent.mkdir(parents=True,exist_ok=True)
   subprocess.run(['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-video_size','1280x720','-i','-','-frames:v','1',str(out)],input=frame.tobytes(),check=True)
 print('PROBE PREVIEW COMPLETED',step+1,'steps',flush=True);env.close()
except BaseException:
 import traceback,sys,os
 traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
