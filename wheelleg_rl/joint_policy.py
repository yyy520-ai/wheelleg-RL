"""Four-action PPO: wheel torques and independent leg lengths, with temporal inputs."""
import json
import math
import numpy as np
import torch
from torch import nn
from stable_baselines3.common.policies import ActorCriticPolicy


def network(inputs):
    return nn.Sequential(nn.Linear(inputs,64),nn.Tanh(),nn.Linear(64,64),nn.Tanh())


class LengthExtractor(nn.Module):
    def __init__(self, inputs, command_skip=False, frame_width=29):
        super().__init__()
        self.wheel_net = network(inputs)
        self.hip_net = network(inputs)
        self.value_net = network(inputs)
        self.command_skip = command_skip
        self.frame_width = frame_width
        self.latent_dim_pi, self.latent_dim_vf = 128 + 2*int(command_skip), 64

    def forward_actor(self, obs):
        parts = (self.wheel_net(obs), self.hip_net(obs))
        if self.command_skip:
            # Latest frame's normalized, slew-limited speed and yaw commands.
            parts += (obs[:, -self.frame_width+25:-self.frame_width+27],)
        return torch.cat(parts, dim=1)

    def forward_critic(self, obs):
        return self.value_net(obs)

    def forward(self, obs):
        return self.forward_actor(obs), self.forward_critic(obs)


class LengthActionHead(nn.Module):
    def __init__(self, multiplier, command_skip=False):
        super().__init__()
        self.wheels = nn.Linear(64,2)
        self.hips = nn.Linear(64,2)
        self.command = nn.Linear(2,2,bias=False) if command_skip else None
        self.register_buffer('wheel_multiplier',torch.tensor(float(multiplier)))

    def forward(self, latent):
        wheels = self.wheels(latent[:,:64])
        if self.command is not None:
            wheels = wheels + self.command(latent[:,128:130])
        wheels = wheels.clamp(-1,1)*self.wheel_multiplier
        return torch.cat((wheels,self.hips(latent[:,64:128])),dim=1)


class LegLengthPolicy(ActorCriticPolicy):
    """Four actions, both actor branches receive all temporal observations."""
    def __init__(self, *args, wheel_multiplier=.6, command_skip=False, frame_width=None, **kwargs):
        self.wheel_multiplier = float(wheel_multiplier)
        self.command_skip = bool(command_skip)
        self.frame_width = frame_width
        if not math.isfinite(wheel_multiplier) or not 0 < wheel_multiplier <= 1:
            raise ValueError('Wheel multiplier must be in (0,1]')
        ActorCriticPolicy.__init__(self, *args, **kwargs)
        if self.command_skip and self.frame_width not in (29,33):
            raise ValueError('Command skip requires 29- or 33-field observations')
        # 27-field checkpoints are accepted only so their actors can initialize
        # the current 29-field policy. The run/spec loader enforces deployment shape.
        if (self.frame_width not in (27,29,33) or
                self.observation_space.shape[0] not in range(5*self.frame_width,11*self.frame_width,self.frame_width)
                or self.action_space.shape != (4,)):
            raise ValueError('Length policy requires 5-10 history frames and four actions')

    def _build_mlp_extractor(self):
        n = self.observation_space.shape[0]
        if self.frame_width is None:
            self.frame_width = next((w for w in (29,27,33) if n in range(5*w,11*w,w)),0)
        self.mlp_extractor = LengthExtractor(n,self.command_skip,self.frame_width).to(self.device)

    def _build(self, lr_schedule):
        ActorCriticPolicy._build(self, lr_schedule)
        self.action_net = LengthActionHead(self.wheel_multiplier,self.command_skip).to(self.device)
        self.action_net.apply(lambda module: self.init_weights(module, gain=.01))
        # Start with nominal leg lengths, without four independent joint motion.
        nn.init.zeros_(self.action_net.hips.weight)
        nn.init.zeros_(self.action_net.hips.bias)
        if self.action_net.command is not None:
            nn.init.zeros_(self.action_net.command.weight)
        self.optimizer = self.optimizer_class(self.parameters(), lr=lr_schedule(1), **self.optimizer_kwargs)

    def _get_constructor_parameters(self):
        return {**super()._get_constructor_parameters(), 'wheel_multiplier':self.wheel_multiplier,
                'command_skip':self.command_skip, 'frame_width':self.frame_width}

def initialize_actor(model, source_run, target_spec, checkpoint='best_model.zip'):
    """Warm-start both actors; keep the new reward's critic and optimizer fresh.

    Add two zero-weight odometry inputs per frame when migrating a 27-field run.
    This preserves the entire old actor function, including history and log_std.
    """
    from pathlib import Path
    from stable_baselines3 import PPO
    source_run=Path(source_run)
    config=json.loads((source_run/'config.json').read_text())
    spec=json.loads((source_run/'policy_spec.json').read_text())
    if config.get('training_mode') != 'pd_leg_length_history':
        raise ValueError('Actor initialization requires a PD length run')
    schema=spec.get('observation_schema')
    if schema not in ('wheelleg_v8_length_history_drive','wheelleg_v9_length_history_drive_odometry'):
        raise ValueError('Unsupported actor initialization schema')
    from robot_interface.leg_motion import CONTRACT, DANCE_CONTRACT
    dance_migration = spec.get('leg_motion') == CONTRACT and target_spec.get('leg_motion') == DANCE_CONTRACT
    if dance_migration:
        from robot_interface.observation import validate_length_spec
        from robot_interface.leg_geometry import joint_targets
        validate_length_spec(spec)
        validate_length_spec(target_spec)
        old, new = spec['leg_geometry'], target_spec['leg_geometry']
        for name in ('definition', 'side_order', 'nominal_length_m', 'model_sha256'):
            if old[name] != new[name]:
                raise ValueError('Dance migration changed geometry: '+name)
        nominal = np.asarray(old['nominal_length_m'])
        bounds = np.asarray(old['length_m'])[[0, -1]]
        if not np.allclose(np.abs(bounds-nominal), DANCE_CONTRACT['residual_span_m'], atol=1e-12, rtol=0):
            raise ValueError('Dance migration requires the original +/-8 mm residual range')
        for lengths, targets in zip(old['length_m'], old['joint_targets_rad']):
            if not np.allclose(joint_targets(lengths, target_spec), targets, atol=1e-12, rtol=0):
                raise ValueError('Dance migration must preserve the original IK table')
    for name in ('history_frames','hip_pd','hip_zero_rad','velocity_command','yaw_command',
                 'gyro_preprocessing','wheel_radius_m','wheel_track_m','leg_geometry',
                 'encoder_calibration','wheel_torque_scale_nm','observation_clip'):
        if spec.get(name) != target_spec.get(name) and not (name == 'leg_geometry' and dance_migration):
            raise ValueError('Actor initialization contract mismatch: '+name)
    if (spec['observation_fields'][:27] != target_spec['observation_fields'][:27] or
            spec['observation_scale'][:27] != target_spec['observation_scale'][:27]):
        raise ValueError('Actor initialization observation mapping mismatch')
    width = len(spec['observation_fields'])
    target_width = len(target_spec['observation_fields'])
    if schema == 'wheelleg_v9_length_history_drive_odometry' and (
            spec.get('odometry') != target_spec.get('odometry') or
            spec['observation_fields'] != target_spec['observation_fields'][:width] or
            spec['observation_scale'] != target_spec['observation_scale'][:width] or
            width > target_width or (spec.get('leg_motion') and spec['leg_motion'] != target_spec.get('leg_motion')
                                     and not dance_migration)):
        raise ValueError('Actor initialization odometry mapping mismatch')
    source=PPO.load(source_run/checkpoint,device='cpu')
    if (not isinstance(source.policy,LegLengthPolicy) or source.action_space.shape != (4,) or
            source.observation_space.shape != (width*spec['history_frames'],)):
        raise ValueError('Actor initialization checkpoint shape mismatch')
    if source.policy.command_skip and not model.policy.command_skip:
        raise ValueError('Actor initialization would discard the learned command branch')
    destination=model.policy.state_dict()
    with torch.no_grad():
        # A legacy actor has no command branch: explicitly keep its function.
        if model.policy.command_skip and not source.policy.command_skip:
            model.policy.action_net.command.weight.zero_()
        for name,value in source.policy.state_dict().items():
            if not (name.startswith(('mlp_extractor.wheel_net.','mlp_extractor.hip_net.','action_net.')) or name=='log_std'):
                continue
            if not torch.isfinite(value).all():
                raise ValueError('Nonfinite actor initialization weights')
            if name.endswith('.0.weight') and width!=target_width:
                matrix=destination[name].reshape(value.shape[0],spec['history_frames'],target_width)
                matrix.zero_()
                matrix[:,:,:width].copy_(value.reshape(value.shape[0],spec['history_frames'],width))
            else:
                if destination[name].shape != value.shape:
                    raise ValueError('Actor initialization tensor mismatch: '+name)
                destination[name].copy_(value)
    if not np.isclose(model.policy.wheel_multiplier,source.policy.wheel_multiplier):
        raise ValueError('Actor initialization wheel multiplier mismatch')


def initialize_critic(model, source_run, target_spec, target_config, checkpoint='best_model.zip'):
    """Reuse values only for the identical observation and reward contract.

    Actor-only migration remains available when observations or rewards change.
    Optimizer state is deliberately not transferred.
    """
    from pathlib import Path
    from stable_baselines3 import PPO
    source_run=Path(source_run)
    config=json.loads((source_run/'config.json').read_text())
    spec=json.loads((source_run/'policy_spec.json').read_text())
    keys=('episode_seconds','heading_penalty','drift_penalty','action_rate_penalty',
          'hip_action_rate_penalty','hip_pose_penalty','position_reward_weight',
          'position_reward_scale_m','position_reward_mode','stillness_reward_weight',
          'stillness_speed_scale_m_s','recenter_reward_weight','reward_gamma',
          'tracking_reward_weights','tracking_reward_scales','training_reward_scale','reward_version')
    if spec != target_spec:
        raise ValueError('Critic initialization observation contract mismatch')
    if any(key not in config or key not in target_config or config[key] != target_config[key] for key in keys):
        raise ValueError('Critic initialization reward contract mismatch')
    if config.get('response_reward_weight',0.) != target_config.get('response_reward_weight',0.):
        raise ValueError('Critic initialization response reward mismatch')
    for key,default in (('parking_velocity_gain',0.),('parking_return_speed_m_s',.03),
                        ('parking_hold_reward_weight',0.),('parking_outward_penalty',0.)):
        if config.get(key,default) != target_config.get(key,default):
            raise ValueError('Critic initialization parking reward mismatch')
    if spec.get('leg_motion'):
        for key,default in (('motion_tracking_weight',4.),('motion_roll_weight',1.)):
            if config.get(key,default) != target_config.get(key,default):
                raise ValueError('Critic initialization motion reward mismatch')
    source=PPO.load(source_run/checkpoint,device='cpu')
    if not isinstance(source.policy,LegLengthPolicy) or source.gamma != model.gamma:
        raise ValueError('Critic initialization policy/discount mismatch')
    destination=model.policy.state_dict()
    values={name:value for name,value in source.policy.state_dict().items()
            if name.startswith(('mlp_extractor.value_net.','value_net.'))}
    if (not values or any(name not in destination or destination[name].shape != value.shape or
            not torch.isfinite(value).all() for name,value in values.items())):
        raise ValueError('Critic initialization tensor mismatch')
    with torch.no_grad():
        for name,value in values.items(): destination[name].copy_(value)
