"""Record one stable-contact-and-return episode and matching telemetry."""
import argparse, csv, json, subprocess
from pathlib import Path
from isaaclab.app import AppLauncher

parser=argparse.ArgumentParser()
parser.add_argument('--checkpoint',required=True)
parser.add_argument('--video',required=True)
parser.add_argument('--telemetry',required=True)
parser.add_argument('--seed',type=int,default=123)
parser.add_argument('--steps',type=int,default=1500)
AppLauncher.add_app_launcher_args(parser)
args=parser.parse_args()
if not args.enable_cameras:parser.error('Recording requires --enable_cameras')
app=AppLauncher(args).app
encoder=None
try:
 import gymnasium as gym
 import numpy as np
 import torch
 from rsl_rl.runners import OnPolicyRunner
 from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
 from probe_asset import prepare_probe_asset as prepare_asset
 prepare_asset()
 import icon_tasks
 from icon_tasks.probe_env import IconProbeReturnEnvCfg
 from icon_tasks.agents import IconPpoCfg
 checkpoint=Path(args.checkpoint).resolve()
 settings=json.loads((checkpoint.parent/'task_parameters.json').read_text())
 if settings.get('controller_interface')!='probe_return_v1':raise ValueError('Incompatible policy')
 cfg=IconProbeReturnEnvCfg();cfg.scene.num_envs=1;cfg.sim.device=args.device;cfg.seed=args.seed
 for key in ('force_min_n','force_max_n','hold_time_s','tip_tolerance_m','return_hold_time_s','return_tolerance_m','stable_speed_m_s','stable_angular_speed_rad_s','stable_tilt_deg','contact_torque_compensation'):
  if key in settings:setattr(cfg,key,settings[key])
 cfg.near_start_fraction=0.
 cfg.viewer.eye=(.34,-1.28,1.90);cfg.viewer.lookat=(.32,0.,1.48);cfg.viewer.resolution=(1280,720)
 base=gym.make('Isaac-ICON-Probe-Return-v0',cfg=cfg,render_mode='rgb_array')
 env=RslRlVecEnvWrapper(base);e=env.unwrapped
 agent=IconPpoCfg();agent.device=args.device
 runner=OnPolicyRunner(env,agent.to_dict(),log_dir=None,device=e.device);runner.load(str(checkpoint));policy=runner.get_inference_policy(device=e.device)
 obs=env.get_observations()
 output=Path(args.video);output.parent.mkdir(parents=True,exist_ok=True)
 telemetry=Path(args.telemetry);telemetry.parent.mkdir(parents=True,exist_ok=True)
 encoder=subprocess.Popen(['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-video_size','1280x720','-framerate','25','-i','-','-an','-c:v','libx264','-preset','fast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(output)],stdin=subprocess.PIPE)
 fields=['frame','simulation_time_s','tip_distance_m','normal_force_n','contact_hold_s','return_hold_s','home_distance_m','speed_m_s','angular_speed_rad_s','tilt_deg','returning','body_x_m','body_y_m','body_z_m','arm_angle_rad','success']
 rows=[];success=False;frames=0
 for _ in range(12):e.sim.render()
 for step in range(args.steps):
  with torch.inference_mode():obs,reward,done,info=env.step(policy(obs))
  success=bool(float(info['log']['Metrics/success_fraction']))
  if done.any() and not success:raise RuntimeError(f'Episode terminated before success at step {step}; reasons={e.last_done_reasons}')
  if step%2==0 or success:
   frame=np.ascontiguousarray(e.render(),dtype=np.uint8)
   if frame.shape!=(720,1280,3):raise RuntimeError(f'Unexpected frame shape {frame.shape}')
   encoder.stdin.write(frame.tobytes());frames+=1
   tip,axis,distance,alignment,force=e._metrics();pos=e.robot.data.root_pos_w[0];arm=e.robot.data.joint_pos[0,e.joint_ids[0]]
   speed,angular,tilt_cos,_=e._stability();home=torch.linalg.norm(e.robot.data.root_pos_w-e.start_pos,dim=-1)
   tilt=torch.rad2deg(torch.acos(tilt_cos))
   rows.append([frames-1,(step+1)*e.step_dt,float(distance[0]),float(force[0]),float(e.hold[0]),float(e.return_hold[0]),float(home[0]),float(speed[0]),float(angular[0]),float(tilt[0]),int(e.returning[0]),float(pos[0]),float(pos[1]),float(pos[2]),float(arm),int(success)])
  if success:
   for _ in range(25):encoder.stdin.write(frame.tobytes());frames+=1
   break
  if step%100==0:print('RECORD',step,'distance',float(e._metrics()[2][0]),flush=True)
 if not success:raise RuntimeError(f'No successful contact within {args.steps} steps')
 encoder.stdin.close();status=encoder.wait(timeout=60);encoder=None
 if status:raise RuntimeError(f'ffmpeg failed: {status}')
 with telemetry.open('w',newline='') as f:
  writer=csv.writer(f);writer.writerow(fields);writer.writerows(rows)
 print('RECORD SUCCESS',json.dumps({'frames':frames,'simulation_steps':step+1,'simulation_time_s':(step+1)*e.step_dt,'hold_s':float(e.hold[0]),'return_hold_s':float(e.return_hold[0]),'return_error_m':float(torch.linalg.norm(e.robot.data.root_pos_w-e.start_pos)),'video':str(output),'telemetry':str(telemetry)}),flush=True)
 env.close()
except BaseException:
 import traceback,sys,os
 traceback.print_exc()
 if encoder is not None:
  try:encoder.stdin.close();encoder.wait(timeout=10)
  except Exception:encoder.kill()
 sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
