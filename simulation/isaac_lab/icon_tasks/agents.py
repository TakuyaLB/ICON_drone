from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg

@configclass
class IconPpoCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env=24
    max_iterations=500
    save_interval=50
    experiment_name='icon_screw_velocity'
    policy=RslRlPpoActorCriticCfg(init_noise_std=.5, actor_obs_normalization=True, critic_obs_normalization=True,
        actor_hidden_dims=[128,128], critic_hidden_dims=[128,128], activation='elu')
    algorithm=RslRlPpoAlgorithmCfg(value_loss_coef=1.,use_clipped_value_loss=True,clip_param=.2,entropy_coef=.001,
        num_learning_epochs=5,num_mini_batches=4,learning_rate=3e-4,schedule='adaptive',gamma=.99,lam=.95,desired_kl=.01,max_grad_norm=1.)
