"""Reference velocity commands for the contact-and-return task."""
import torch

def reference(e,approach_speed=.08,push_speed=.035):
    tip,_,_,_,_=e._metrics()
    error=e.target-tip
    vel=2.*error
    vel[:,0]=torch.where(error[:,0]>.03,(1.2*error[:,0]).clamp(0.,approach_speed),torch.full_like(error[:,0],push_speed))
    vel[:,1:]=vel[:,1:].clamp(-.1,.1)
    home=e.start_pos-e.robot.data.root_pos_w
    return_velocity=(1.3*home).clamp(-.16,.16)
    vel=torch.where(e.returning.unsqueeze(-1),return_velocity,vel)
    q=e.robot.data.root_quat_w
    yaw=torch.atan2(2*(q[:,0]*q[:,3]+q[:,1]*q[:,2]),1-2*(q[:,2]**2+q[:,3]**2))
    c=torch.cos(yaw);s=torch.sin(yaw)
    action=torch.zeros((e.num_envs,5),device=e.device)
    action[:,0]=(c*vel[:,0]+s*vel[:,1])/.5
    action[:,1]=(-s*vel[:,0]+c*vel[:,1])/.5
    action[:,2]=vel[:,2]/.3
    return action.clamp(-1.,1.)
