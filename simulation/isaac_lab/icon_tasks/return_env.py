"""Stable screw contact followed by a return to the episode's starting hover."""
import math
import torch
from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply_inverse
from .env import IconArmEnv, IconArmEnvCfg

@configclass
class IconContactReturnEnvCfg(IconArmEnvCfg):
    episode_length_s=30.
    observation_space=28
    # Provisional, configurable acceptance criteria.
    hold_time_s=1.0
    return_hold_time_s=1.0
    return_tolerance_m=.06
    stable_speed_m_s=.06
    stable_angular_speed_rad_s=.20
    stable_tilt_deg=5.0
    attitude_kp=(.75,.75,.15)
    attitude_kd=(.065,.065,.035)
    attitude_ki=(.15,.15,0.)
    contact_torque_compensation=True

class IconContactReturnEnv(IconArmEnv):
    cfg: IconContactReturnEnvCfg
    def __init__(self,cfg,render_mode=None,**kwargs):
        super().__init__(cfg,render_mode,**kwargs)
        self.returning=torch.zeros(self.num_envs,dtype=torch.bool,device=self.device)
        self.start_pos=torch.zeros((self.num_envs,3),device=self.device)
        self.contact_anchor=torch.zeros_like(self.start_pos)
        self.return_hold=torch.zeros(self.num_envs,device=self.device)
        self.contact_done=torch.zeros(self.num_envs,dtype=torch.bool,device=self.device)
        self.filtered_contact_force=torch.zeros((self.num_envs,3),device=self.device)

    def _additional_attitude_compensation(self,torque,quat,combined_com):
        if not self.cfg.contact_torque_compensation:
            return torque
        # Idealized disturbance observer: use simulator contact force, filtered
        # and converted into a moment around the moving system COM.
        measured=self.contact.data.force_matrix_w[:,0,0,:]
        alpha=self.physics_dt/(.02+self.physics_dt)
        self.filtered_contact_force+=alpha*(measured-self.filtered_contact_force)
        force_body=quat_apply_inverse(quat,self.filtered_contact_force)
        contact_point=quat_apply_inverse(quat,self.target-self.robot.data.root_pos_w)-combined_com
        return torque-torch.linalg.cross(contact_point,force_body,dim=-1)

    def _reset_idx(self,env_ids):
        if env_ids is None:env_ids=self.robot._ALL_INDICES
        super()._reset_idx(env_ids)
        self.start_pos[env_ids]=self.robot.data.root_pos_w[env_ids]
        self.contact_anchor[env_ids]=self.start_pos[env_ids]
        self.returning[env_ids]=False
        self.contact_done[env_ids]=False
        self.return_hold[env_ids]=0.
        self.filtered_contact_force[env_ids]=0.

    def _get_observations(self):
        obs=super()._get_observations()['policy']
        home_b=quat_apply_inverse(self.robot.data.root_quat_w,self.start_pos-self.robot.data.root_pos_w)
        contact_progress=(self.hold/self.cfg.hold_time_s).clamp(0.,1.).unsqueeze(-1)
        return_progress=(self.return_hold/self.cfg.return_hold_time_s).clamp(0.,1.).unsqueeze(-1)
        return {'policy':torch.cat((obs,home_b,self.returning.float().unsqueeze(-1),contact_progress,return_progress),dim=-1)}

    def _stability(self):
        speed=torch.linalg.norm(self.robot.data.root_lin_vel_w,dim=-1)
        angular=torch.linalg.norm(self.robot.data.root_ang_vel_b,dim=-1)
        tilt_cos=(-self.robot.data.projected_gravity_b[:,2]).clamp(-1.,1.)
        stable=(speed<=self.cfg.stable_speed_m_s)&(angular<=self.cfg.stable_angular_speed_rad_s)&(tilt_cos>=math.cos(math.radians(self.cfg.stable_tilt_deg)))
        return speed,angular,tilt_cos,stable

    def _get_rewards(self):
        _,_,distance,alignment,normal=self._metrics()
        speed,angular,tilt_cos,stable=self._stability()
        on_target=(normal>=self.cfg.force_min_n)&(normal<=self.cfg.force_max_n)&(distance<=self.cfg.tip_tolerance_m)&(alignment>=math.cos(math.radians(self.cfg.alignment_tolerance_deg)))
        contact_valid=on_target&stable&~self.returning
        start_contact=contact_valid&(self.hold<=0.)
        self.contact_anchor[start_contact]=self.robot.data.root_pos_w[start_contact]
        anchor_error=torch.linalg.norm(self.robot.data.root_pos_w-self.contact_anchor,dim=-1)
        self.hold=torch.where(contact_valid,self.hold+self.step_dt,torch.where(self.returning,self.hold,torch.zeros_like(self.hold)))
        completed_contact=(~self.returning)&(self.hold>=self.cfg.hold_time_s)
        self.returning|=completed_contact
        self.contact_done|=completed_contact
        home_distance=torch.linalg.norm(self.robot.data.root_pos_w-self.start_pos,dim=-1)
        return_valid=self.returning & ~completed_contact & (home_distance<=self.cfg.return_tolerance_m) & stable
        self.return_hold=torch.where(return_valid,self.return_hold+self.step_dt,torch.zeros_like(self.return_hold))
        completed_return=return_valid & (self.return_hold>=self.cfg.return_hold_time_s) & ((self.return_hold-self.step_dt)<self.cfg.return_hold_time_s)
        # Near contact, heavily penalize movement and tilt; return phase favors home and settling.
        proximity=torch.exp(-20.*distance)
        motion_cost=(3.*speed.square()+.7*angular.square()+12.*(1.-tilt_cos))
        approach_reward=-2.*distance-.1+1.5*contact_valid.float()-motion_cost*(.2+2.*proximity)
        approach_reward-=4.*anchor_error*contact_valid.float()+.2*(normal-self.cfg.force_max_n).clamp(min=0.)
        return_reward=-2.*home_distance-.1-motion_cost+1.0*return_valid.float()
        reward=torch.where(self.returning,return_reward,approach_reward)-.01*self.actions.square().sum(-1)
        self.extras['log']={'Metrics/contact_distance_m':distance.mean(),'Metrics/home_distance_m':home_distance.mean(),'Metrics/normal_force_n':normal.mean(),'Metrics/contact_hold_s':self.hold.mean(),'Metrics/return_hold_s':self.return_hold.mean(),'Metrics/speed_m_s':speed.mean(),'Metrics/angular_speed_rad_s':angular.mean(),'Metrics/tilt_deg':torch.rad2deg(torch.acos(tilt_cos)).mean(),'Metrics/contact_completed':completed_contact.float().mean(),'Metrics/success_fraction':completed_return.float().mean(),**self.done_metrics}
        return reward*self.step_dt+5.*completed_contact.float()+15.*completed_return.float()-5.*self.last_failure.float()

    def _get_dones(self):
        _,_,_,_,normal=self._metrics();z=self.robot.data.root_pos_w[:,2]
        altitude=(z<.15)|(z>4.);tilt=self.robot.data.projected_gravity_b[:,2]>-.2
        excessive_force=normal>self.cfg.fail_force_n
        success=self.return_hold>=self.cfg.return_hold_time_s
        timeout=self.episode_length_buf>=self.max_episode_length-1
        self.last_success=success.clone();self.last_failure=altitude|tilt|excessive_force
        self.last_done_reasons={'altitude':altitude.clone(),'tilt':tilt.clone(),'force':excessive_force.clone(),'timeout':timeout.clone()}
        self.done_metrics={'Resets/altitude':altitude.float().mean(),'Resets/tilt':tilt.float().mean(),'Resets/force':excessive_force.float().mean(),'Resets/success':success.float().mean(),'Resets/timeout':timeout.float().mean()}
        return self.last_failure|success,timeout
