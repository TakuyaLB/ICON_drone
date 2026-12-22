"""Validate probe-equipped CAD geometry, preserved mass, and filtered contact."""
import argparse
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser();AppLauncher.add_app_launcher_args(p);args=p.parse_args();app=AppLauncher(args).app
try:
 import gymnasium as gym,torch
 from pxr import Usd,UsdPhysics
 from probe_asset import prepare_probe_asset,TIP_LOCAL,TIP_AXIS_LOCAL
 path=prepare_probe_asset();s=Usd.Stage.Open(str(path));arm=s.GetPrimAtPath('/Drone/arm')
 assert s.GetPrimAtPath('/Drone/arm/probe_visual') and s.GetPrimAtPath('/Drone/arm/probe_tip_collision')
 assert abs(UsdPhysics.MassAPI(arm).GetMassAttr().Get()-.144611)<1e-6
 print('PROBE USD',path,'tip_local',TIP_LOCAL,'axis',TIP_AXIS_LOCAL,'arm_mass_kg',UsdPhysics.MassAPI(arm).GetMassAttr().Get(),flush=True)
 import icon_tasks
 from icon_tasks.probe_env import IconProbeReturnEnvCfg
 cfg=IconProbeReturnEnvCfg();cfg.scene.num_envs=1;cfg.sim.device=args.device;cfg.fail_force_n=1e6
 env=gym.make('Isaac-ICON-Probe-Return-v0',cfg=cfg);env.reset();e=env.unwrapped
 action=torch.zeros((1,5),device=e.device)
 for _ in range(5):env.step(action)
 if e.contact.data.force_matrix_w.abs().max()>.01:raise RuntimeError('Unexpected contact before approach')
 tip,_,_,_,_=e._metrics();root=e.robot.data.root_state_w.clone();root[:,:3]+=e.target-tip+torch.tensor([[.001,0.,0.]],device=e.device);root[:,7:]=0
 e.robot.write_root_pose_to_sim(root[:,:7]);e.robot.write_root_velocity_to_sim(root[:,7:]);e.robot.write_joint_state_to_sim(torch.zeros_like(e.robot.data.joint_pos),torch.zeros_like(e.robot.data.joint_vel))
 readings=[]
 for _ in range(5):
  env.step(action);readings.append(e.contact.data.force_matrix_w.clone())
 force=torch.stack(readings);print('PROBE CONTACT FORCES',force.tolist(),flush=True)
 if force[...,0].min()>=-.001:raise RuntimeError('Probe did not register target contact')
 print('PROBE SMOKE OK',flush=True);env.close()
except BaseException:
 import traceback,sys,os
 traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
