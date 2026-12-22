"""Register the experimental ICON aerial-manipulation task."""
import gymnasium as gym

gym.register(id='Isaac-ICON-Screw-Velocity-v0', entry_point='icon_tasks.env:IconArmEnv', disable_env_checker=True,
             kwargs={'env_cfg_entry_point':'icon_tasks.env:IconArmEnvCfg',
                     'rsl_rl_cfg_entry_point':'icon_tasks.agents:IconPpoCfg'})

gym.register(id='Isaac-ICON-Contact-Return-v0', entry_point='icon_tasks.return_env:IconContactReturnEnv', disable_env_checker=True,
             kwargs={'env_cfg_entry_point':'icon_tasks.return_env:IconContactReturnEnvCfg',
                     'rsl_rl_cfg_entry_point':'icon_tasks.agents:IconPpoCfg'})

gym.register(id='Isaac-ICON-Probe-Return-v0',entry_point='icon_tasks.probe_env:IconProbeReturnEnv',disable_env_checker=True,
             kwargs={'env_cfg_entry_point':'icon_tasks.probe_env:IconProbeReturnEnvCfg',
                     'rsl_rl_cfg_entry_point':'icon_tasks.agents:IconPpoCfg'})
