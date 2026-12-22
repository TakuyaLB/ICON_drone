"""Check separated and controlled penetrating tip contact in PhysX."""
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
    cfg = IconArmEnvCfg()
    cfg.scene.num_envs = 1
    cfg.sim.device = args.device
    cfg.fail_force_n = 1e6
    env = gym.make('Isaac-ICON-Screw-Velocity-v0', cfg=cfg)
    env.reset()
    e = env.unwrapped
    action = torch.zeros((1, 5), device=e.device)
    for _ in range(5):
        env.step(action)
    before = e.contact.data.force_matrix_w.clone()
    tip, _, _, _, _ = e._metrics()
    root = e.robot.data.root_state_w.clone()
    root[:, :3] += e.target - tip + torch.tensor([[.001, 0., 0.]], device=e.device)
    root[:, 7:] = 0
    e.robot.write_root_pose_to_sim(root[:, :7])
    e.robot.write_root_velocity_to_sim(root[:, 7:])
    e.robot.write_joint_state_to_sim(torch.zeros_like(e.robot.data.joint_pos), torch.zeros_like(e.robot.data.joint_vel))
    readings = []
    for _ in range(5):
        env.step(action)
        readings.append(e.contact.data.force_matrix_w.clone())
    forces = torch.stack(readings)
    print('CONTACT CHECK separated:', before.tolist(), 'contact:', forces.tolist(), flush=True)
    if before.abs().max() > .01 or forces[..., 0].min() >= -.001:
        raise RuntimeError('Filtered screw contact did not produce the expected negative X force')
    print('CONTACT SENSOR OK', flush=True)
    env.close()
except BaseException:
    import traceback, sys, os
    traceback.print_exc()
    sys.stdout.flush(); sys.stderr.flush()
    os._exit(1)
finally:
    app.close()
