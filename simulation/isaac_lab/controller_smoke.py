"""Exercise the low-level controller with hover, translation and arm motion."""
import argparse
from isaaclab.app import AppLauncher
parser = argparse.ArgumentParser()
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app
try:
    import gymnasium as gym
    import torch
    from prepare_asset import prepare_asset
    prepare_asset()
    import icon_tasks
    from icon_tasks.env import IconArmEnvCfg
    cfg = IconArmEnvCfg(); cfg.scene.num_envs = 1; cfg.sim.device = args.device
    env = gym.make('Isaac-ICON-Screw-Velocity-v0', cfg=cfg)
    env.reset(); e = env.unwrapped
    action = torch.zeros((1, 5), device=e.device)
    initial=e.robot.data.root_pos_w.clone()
    resets=0
    hover_displacement=None
    motion_displacement=None
    for step in range(450):
        # Move away from the wall, then hold and move the arm.
        action[:,0] = -.4 if 200 <= step < 300 else 0.
        action[:,4] = .6 if step >= 300 else 0.
        obs, reward, done, truncated, info = env.step(action)
        resets += int(done.sum()+truncated.sum())
        if step == 199: hover_displacement=(e.robot.data.root_pos_w-initial).clone()
        if step == 299: motion_displacement=(e.robot.data.root_pos_w-initial).clone()
        if step < 100 and step % 10 == 0 or step in (199, 299, 449):
            print('CONTROL',step,'displacement', (e.robot.data.root_pos_w-initial).tolist(), 'velocity',e.robot.data.root_lin_vel_w.tolist(), 'gravity',e.robot.data.projected_gravity_b.tolist(), 'angvel',e.robot.data.root_ang_vel_b.tolist(),'motor',e.motor.tolist(),'arm',e.robot.data.joint_pos.tolist(),'resets',resets,flush=True)
    if resets:
        raise RuntimeError(f'Unexpected termination during controller test: {resets}')
    if hover_displacement[0,:2].norm() > .2 or abs(hover_displacement[0,2]) > .1:
        raise RuntimeError('Hover drift exceeded the smoke-test bound')
    if motion_displacement[0,0]-hover_displacement[0,0] > -.15:
        raise RuntimeError('Drone did not move in the commanded direction')
    if e.robot.data.joint_pos[0,0] < .2:
        raise RuntimeError('Arm did not reach the commanded range')
    print('CONTROLLER TEST OK',flush=True)
    env.close()
except BaseException:
    import traceback, sys, os
    traceback.print_exc(); sys.stdout.flush(); sys.stderr.flush(); os._exit(1)
finally: app.close()
