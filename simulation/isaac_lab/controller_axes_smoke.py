"""Check command directions for all four flight-controller axes."""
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
    cfg = IconArmEnvCfg(); cfg.scene.num_envs = 4; cfg.sim.device = args.device
    env = gym.make('Isaac-ICON-Screw-Velocity-v0', cfg=cfg)
    env.reset(); e = env.unwrapped
    initial = e.robot.data.root_pos_w.clone()
    action = torch.zeros((4, 5), device=e.device)
    action[0,0] = -.4; action[1,1] = .4; action[2,2] = .4; action[3,3] = .4
    resets = 0
    for _ in range(150):
        _, _, done, timeout, _ = env.step(action)
        resets += int(done.sum() + timeout.sum())
    displacement = e.robot.data.root_pos_w-initial
    q = e.robot.data.root_quat_w[3]
    yaw = torch.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))
    print('AXES displacement:', displacement.tolist(), 'yaw:', float(yaw), 'resets:', resets, flush=True)
    if resets or displacement[0,0] > -.1 or displacement[1,1] < .1 or displacement[2,2] < .1 or yaw < .1:
        raise RuntimeError('Controller axis test did not meet the direction checks')
    print('CONTROLLER AXES OK', flush=True)
    env.close()
except BaseException:
    import traceback, sys, os
    traceback.print_exc(); sys.stdout.flush(); sys.stderr.flush(); os._exit(1)
finally: app.close()
