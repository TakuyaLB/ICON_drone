"""Batched drone/arm contact task with a provisional arm-end probe surrogate."""
from pathlib import Path
import math
import torch
import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensor, ContactSensorCfg
from isaaclab.sim import SimulationCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply, quat_apply_inverse

ASSET=Path(__file__).resolve().parents[3]/'build'/'isaac'/'icon_cad_r_lab.usdc'

@configclass
class IconArmEnvCfg(DirectRLEnvCfg):
    episode_length_s=15.
    decimation=5
    action_space=5
    observation_space=22
    state_space=0
    # These are training placeholders, not agreed probe requirements.
    force_min_n=.2
    force_max_n=3.
    fail_force_n=10.
    hold_time_s=.5
    tip_tolerance_m=.012
    alignment_tolerance_deg=25.
    attitude_kp=(.30,.30,.15)
    attitude_kd=(.045,.045,.035)
    attitude_ki=(.08,.08,0.)
    # Some training episodes begin near the screw to provide contact experience.
    near_start_fraction=0.
    sim=SimulationCfg(dt=1/250,render_interval=5)
    scene=InteractiveSceneCfg(num_envs=4,env_spacing=4.,replicate_physics=True)
    terrain=TerrainImporterCfg(prim_path='/World/ground',terrain_type='plane',collision_group=-1)
    robot=ArticulationCfg(prim_path='/World/envs/env_.*/Robot',
        spawn=sim_utils.UsdFileCfg(usd_path=str(ASSET),activate_contact_sensors=True,
          articulation_props=sim_utils.ArticulationRootPropertiesCfg(enabled_self_collisions=False)),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.,0.,1.5)),
        actuators={'arm':ImplicitActuatorCfg(joint_names_expr=['arm_joint'],stiffness=10.,damping=.16,effort_limit_sim=1.)})
    tip_sensor=ContactSensorCfg(prim_path='/World/envs/env_.*/Robot/arm',
        filter_prim_paths_expr=['/World/envs/env_.*/Screw'],update_period=0.0,history_length=1)

class IconArmEnv(DirectRLEnv):
    cfg: IconArmEnvCfg
    def __init__(self,cfg,render_mode=None,**kwargs):
        super().__init__(cfg,render_mode,**kwargs)
        self.actions=torch.zeros((self.num_envs,5),device=self.device)
        self.motor=torch.zeros((self.num_envs,4),device=self.device)
        self.force=torch.zeros((self.num_envs,1,3),device=self.device);self.torque=torch.zeros_like(self.force)
        self.servo_target=torch.zeros((self.num_envs,1),device=self.device)
        self.hold=torch.zeros(self.num_envs,device=self.device)
        self.target=self.scene.env_origins+torch.tensor([.635,0.,1.5],device=self.device)
        self.tip_offset=torch.tensor([.2785,.024925,-.028],device=self.device).repeat(self.num_envs,1)
        self.tip_axis=torch.tensor([1.,0.,0.],device=self.device).repeat(self.num_envs,1)
        self.body_ids=self.robot.find_bodies('body')[0];self.arm_ids=self.robot.find_bodies('arm')[0];self.joint_ids=self.robot.find_joints('arm_joint')[0]
        if len(self.body_ids)!=1 or len(self.arm_ids)!=1 or len(self.joint_ids)!=1:raise RuntimeError('CAD articulation body/joint mapping is invalid')
        self.rotor_pos=torch.tensor([[.0894,-.091419,.03862],[-.089232,.087341,.03862],[.089463,.087278,.039755],[-.089294,-.091356,.039755]],device=self.device)
        self.base_com=torch.tensor([-.002567,-.000987,.041199],device=self.device)
        self.sign=torch.tensor([-1.,-1.,1.,1.],device=self.device)
        # Rotor allocation and initial trim; the attitude loop compensates moving-arm moments.
        aggregate_com=torch.tensor([.020603348,-.000961495,.030749868],device=self.device)
        lever=self.rotor_pos-aggregate_com
        allocation=torch.stack((torch.ones(4,device=self.device),lever[:,1],-lever[:,0],self.sign*.010))
        trim=torch.linalg.solve(allocation,torch.tensor([1.27805*9.80665,0.,0.,0.],device=self.device))
        if torch.any(trim<=0):raise RuntimeError('Invalid hover motor allocation')
        self.hover_motor=torch.sqrt(trim/9.61346)
        lever=self.rotor_pos-self.base_com
        self.allocation_inv=torch.linalg.inv(torch.stack((torch.ones(4,device=self.device),lever[:,1],-lever[:,0],self.sign*.010)))
        initial_arm_com=torch.tensor([.201769,-.000587,-.050815],device=self.device)
        self.fixed_com=(1.27805*aggregate_com-.144611*initial_arm_com)/(1.27805-.144611)
        self.attitude_integral=torch.zeros((self.num_envs,3),device=self.device)
        self.velocity_integral=torch.zeros((self.num_envs,3),device=self.device)
    def _setup_scene(self):
        self.robot=Articulation(self.cfg.robot);self.scene.articulations['robot']=self.robot
        wall=sim_utils.CuboidCfg(size=(.02,1.5,2.),collision_props=sim_utils.CollisionPropertiesCfg(),visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.45,.48,.50)))
        wall.func('/World/envs/env_0/Wall',wall,translation=(.66,0.,1.5))
        # M10-size head is a geometric proxy; front face is x=0.635 m.
        screw=sim_utils.CylinderCfg(radius=.005,height=.010,rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),mass_props=sim_utils.MassPropertiesCfg(mass=.01),collision_props=sim_utils.CollisionPropertiesCfg(),visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(.8,.5,.12)))
        screw.func('/World/envs/env_0/Screw',screw,translation=(.640,0.,1.5),orientation=(math.sqrt(.5),0.,math.sqrt(.5),0.))
        self.contact=ContactSensor(self.cfg.tip_sensor);self.scene.sensors['tip_contact']=self.contact
        self.cfg.terrain.num_envs=self.scene.cfg.num_envs;self.cfg.terrain.env_spacing=self.scene.cfg.env_spacing
        self.terrain=self.cfg.terrain.class_type(self.cfg.terrain)
        self.scene.clone_environments(copy_from_source=False)
        if self.device=='cpu':self.scene.filter_collisions(global_prim_paths=[self.cfg.terrain.prim_path])
        light=sim_utils.DomeLightCfg(intensity=2000.);light.func('/World/Light',light)
    def _pre_physics_step(self,actions):
        self.actions=actions.clamp(-1.,1.)
        quantum=math.radians(240)/1000
        requested=torch.round((self.actions[:,4:5]*.5)/quantum)*quantum
        max_step=(math.radians(60)/.19)*self.step_dt
        self.servo_target+=(requested-self.servo_target).clamp(-max_step,max_step)
    def _apply_action(self):
        # Actions: heading-frame forward/left velocity, vertical velocity, yaw rate,
        # and arm position. Forces and torques still pass through the rotor model.
        quat=self.robot.data.root_quat_w
        ex=torch.zeros((self.num_envs,3),device=self.device);ex[:,0]=1.
        ez=torch.zeros_like(ex);ez[:,2]=1.
        body_x=quat_apply(quat,ex)
        yaw=torch.atan2(body_x[:,1],body_x[:,0])
        c=torch.cos(yaw);s=torch.sin(yaw)
        cmd=self.actions
        velocity_des=torch.stack((.5*(c*cmd[:,0]-s*cmd[:,1]),.5*(s*cmd[:,0]+c*cmd[:,1]),.3*cmd[:,2]),dim=-1)
        velocity_error=velocity_des-self.robot.data.root_lin_vel_w
        self.velocity_integral=(self.velocity_integral+velocity_error*self.physics_dt).clamp(-.5,.5)
        acceleration=(2.5*velocity_error+.3*self.velocity_integral).clamp(-3.,3.)
        acceleration[:,2]+=9.80665
        desired_z=torch.nn.functional.normalize(acceleration,dim=-1)
        heading=torch.stack((c,s,torch.zeros_like(c)),dim=-1)
        desired_y=torch.nn.functional.normalize(torch.linalg.cross(desired_z,heading,dim=-1),dim=-1)
        desired_x=torch.linalg.cross(desired_y,desired_z,dim=-1)
        dx=quat_apply_inverse(quat,desired_x);dy=quat_apply_inverse(quat,desired_y);dz=quat_apply_inverse(quat,desired_z)
        ey=torch.zeros_like(ex);ey[:,1]=1.
        attitude_error=.5*(torch.linalg.cross(ex,dx,dim=-1)+torch.linalg.cross(ey,dy,dim=-1)+torch.linalg.cross(ez,dz,dim=-1))
        self.attitude_integral=(self.attitude_integral+attitude_error*self.physics_dt).clamp(-.5,.5)
        angular_error=-self.robot.data.root_ang_vel_b.clone()
        angular_error[:,2]+=.6*cmd[:,3]
        torque=attitude_error*torch.tensor(self.cfg.attitude_kp,device=self.device)+angular_error*torch.tensor(self.cfg.attitude_kd,device=self.device)+self.attitude_integral*torch.tensor(self.cfg.attitude_ki,device=self.device)
        # Compensate for tilt when converting world acceleration to collective force.
        body_z=quat_apply(quat,ez)
        collective=1.27805*(acceleration*body_z).sum(dim=-1).clamp(min=0.)
        arm_com=quat_apply_inverse(quat,self.robot.data.body_com_pos_w[:,self.arm_ids[0],:]-self.robot.data.root_pos_w)
        combined_com=((1.27805-.144611)*self.fixed_com+.144611*arm_com)/1.27805
        com_lever=combined_com-self.base_com
        torque[:,0]+=com_lever[:,1]*collective
        torque[:,1]-=com_lever[:,0]*collective
        torque=self._additional_attitude_compensation(torque,quat,combined_com)
        wrench=torch.cat((collective.unsqueeze(-1),torque),dim=-1)
        thrust_target=(wrench@self.allocation_inv.T).clamp(0.,9.61346)
        target=torch.sqrt(thrust_target/9.61346)
        tau=torch.where(target>self.motor,.020,.035)
        self.motor+=(target-self.motor)*(1-torch.exp(-self.physics_dt/tau))
        thrust=9.61346*self.motor.square()
        self.force.zero_();self.torque.zero_();self.force[:,0,2]=thrust.sum(dim=1)
        lever=self.rotor_pos-self.base_com
        self.torque[:,0,0]=(thrust*lever[:,1]).sum(dim=1);self.torque[:,0,1]=-(thrust*lever[:,0]).sum(dim=1)
        self.torque[:,0,2]=(thrust*self.sign*.010).sum(dim=1)
        self.robot.set_external_force_and_torque(self.force,self.torque,body_ids=self.body_ids)
        self.robot.set_joint_position_target(self.servo_target,joint_ids=self.joint_ids)
    def _additional_attitude_compensation(self,torque,quat,combined_com):
        return torque
    def _metrics(self):
        pos=self.robot.data.body_pos_w[:,self.arm_ids[0],:];quat=self.robot.data.body_quat_w[:,self.arm_ids[0],:]
        tip=pos+quat_apply(quat,self.tip_offset)
        axis=quat_apply(quat,self.tip_axis)
        distance=torch.linalg.norm(self.target-tip,dim=-1)
        alignment=axis[:,0]
        forces=self.contact.data.force_matrix_w
        normal=(-forces[:,0,0,0]).clamp(min=0.)
        return tip,axis,distance,alignment,normal
    def _get_observations(self):
        tip,axis,_,_,_=self._metrics();rootq=self.robot.data.root_quat_w
        target_b=quat_apply_inverse(rootq,self.target-self.robot.data.root_pos_w)
        tip_b=quat_apply_inverse(rootq,tip-self.robot.data.root_pos_w)
        return {'policy':torch.cat((self.robot.data.root_lin_vel_b,self.robot.data.root_ang_vel_b,self.robot.data.projected_gravity_b,target_b,tip_b,self.robot.data.joint_pos[:,self.joint_ids],self.robot.data.joint_vel[:,self.joint_ids],self.servo_target,self.motor),dim=-1)}
    def _get_rewards(self):
        _,_,distance,alignment,normal=self._metrics()
        in_band=(normal>=self.cfg.force_min_n)&(normal<=self.cfg.force_max_n)
        aligned=alignment>=math.cos(math.radians(self.cfg.alignment_tolerance_deg))
        valid=in_band&aligned&(distance<=self.cfg.tip_tolerance_m)
        completed=valid&(self.hold<self.cfg.hold_time_s)&(self.hold+self.step_dt>=self.cfg.hold_time_s)
        self.hold=torch.where(valid,self.hold+self.step_dt,torch.zeros_like(self.hold))
        # A per-step distance cost avoids rewarding indefinite loitering near the target.
        reward=-2.*distance-.1+1.5*valid.float()-.1*(1.-alignment.clamp(-1.,1.))
        reward-=.1*self.robot.data.root_lin_vel_b.square().sum(-1)+.02*self.robot.data.root_ang_vel_b.square().sum(-1)+.01*self.actions.square().sum(-1)
        reward-=.2*(normal-self.cfg.force_max_n).clamp(min=0.)
        self.extras['log']={'Metrics/distance_m':distance.mean(),'Metrics/normal_force_n':normal.mean(),'Metrics/valid_contact_fraction':valid.float().mean(),'Metrics/hold_s':self.hold.mean(),'Metrics/success_fraction':completed.float().mean(),**self.done_metrics}
        return reward*self.step_dt+10.*completed.float()-5.*self.last_failure.float()
    def _get_dones(self):
        _,_,_,_,normal=self._metrics();z=self.robot.data.root_pos_w[:,2]
        altitude=(z<.15)|(z>4.);tilt=self.robot.data.projected_gravity_b[:,2]>-.2
        excessive_force=normal>self.cfg.fail_force_n;success=self.hold>=self.cfg.hold_time_s
        self.last_success=success.clone()
        self.last_failure=altitude|tilt|excessive_force
        timeout=self.episode_length_buf>=self.max_episode_length-1
        self.last_done_reasons={'altitude':altitude.clone(),'tilt':tilt.clone(),'force':excessive_force.clone(),'timeout':timeout.clone()}
        self.done_metrics={'Resets/altitude':altitude.float().mean(),'Resets/tilt':tilt.float().mean(),'Resets/force':excessive_force.float().mean(),'Resets/success':success.float().mean(),'Resets/timeout':timeout.float().mean()}
        return altitude|tilt|excessive_force|success,timeout
    def _reset_idx(self,env_ids):
        if env_ids is None:env_ids=self.robot._ALL_INDICES
        self.robot.reset(env_ids);super()._reset_idx(env_ids)
        self.actions[env_ids]=0.;self.motor[env_ids]=self.hover_motor;self.servo_target[env_ids]=0.;self.hold[env_ids]=0.
        self.attitude_integral[env_ids]=0.;self.velocity_integral[env_ids]=0.
        root=self.robot.data.default_root_state[env_ids].clone();root[:,:3]+=self.scene.env_origins[env_ids]
        root[:,:2]+=torch.empty((len(env_ids),2),device=self.device).uniform_(-.03,.03)
        near=torch.rand(len(env_ids),device=self.device)<self.cfg.near_start_fraction
        # Tip is initially about 0.3075 m ahead and 0.06 m below the body origin.
        gap=torch.empty(len(env_ids),device=self.device).uniform_(.025,.12)
        root[near,0]=self.scene.env_origins[env_ids[near],0]+.635-.3075-gap[near]
        root[near,1]=self.scene.env_origins[env_ids[near],1]+torch.empty(int(near.sum()),device=self.device).uniform_(-.008,.008)
        root[near,2]=1.56+torch.empty(int(near.sum()),device=self.device).uniform_(-.008,.008)
        self.robot.write_root_pose_to_sim(root[:,:7],env_ids);self.robot.write_root_velocity_to_sim(root[:,7:],env_ids)
        self.robot.write_joint_state_to_sim(self.robot.data.default_joint_pos[env_ids],self.robot.data.default_joint_vel[env_ids],env_ids=env_ids)
