"""Separate task using updated CAD geometry and an approximate probe collider."""
import torch
from isaaclab.utils import configclass
from .return_env import IconContactReturnEnv, IconContactReturnEnvCfg
from probe_asset import OUTPUT,TIP_LOCAL,TIP_AXIS_LOCAL

@configclass
class IconProbeReturnEnvCfg(IconContactReturnEnvCfg):
    pass

class IconProbeReturnEnv(IconContactReturnEnv):
    def __init__(self,cfg,render_mode=None,**kwargs):
        cfg.robot.spawn.usd_path=str(OUTPUT)
        super().__init__(cfg,render_mode,**kwargs)
        self.tip_offset=torch.tensor(TIP_LOCAL,device=self.device).repeat(self.num_envs,1)
        self.tip_axis=torch.tensor(TIP_AXIS_LOCAL,device=self.device).repeat(self.num_envs,1)
