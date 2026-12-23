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
    def __init__(self, inputs, command_skip=False, frame_width=29, turn_residual=False,
                 temporal_drive=False):
        super().__init__()
        self.turn_recovery = frame_width == 34
        actor_inputs = inputs // frame_width * 33 if self.turn_recovery else inputs
        self.wheel_net = network(actor_inputs)
        self.hip_net = network(actor_inputs)
        self.value_net = network(inputs)
        self.command_skip = command_skip
        self.frame_width = frame_width
        self.turn_residual = turn_residual
        self.temporal_drive = temporal_drive
        self.latent_dim_pi, self.latent_dim_vf = 128 + 2*int(command_skip) + 5*int(turn_residual), 64
        if self.turn_recovery:
            self.latent_dim_pi += 6
        if temporal_drive:
            self.latent_dim_pi += 3

    def forward_actor(self, obs):
        base_obs = (obs.reshape(obs.shape[0], -1, 34)[:, :, :33].reshape(obs.shape[0], -1)
                    if self.turn_recovery else obs)
        parts = (self.wheel_net(base_obs), self.hip_net(base_obs))
        if self.command_skip:
            # Latest frame's normalized, slew-limited speed and yaw commands.
            parts += (obs[:, -self.frame_width+25:-self.frame_width+27],)
        if self.turn_residual:
            frame = obs[:, -self.frame_width:]
            speed, yaw = frame[:,25:26], frame[:,26:27]
            # Signed lateral feedback must reverse when backing up.
            parts += (frame[:,18:19]*5., frame[:,27:29], speed*frame[:,28:29], speed*yaw)
            if self.turn_recovery:
                parts += (frame[:,3:6]*4., frame[:,14:16], frame[:,33:34])
            if self.temporal_drive:
                # Four control intervals at the nominal 100 Hz stick slew rate.
                previous = obs[:, -5*self.frame_width:-4*self.frame_width]
                slew = ((speed-previous[:,25:26])/.04).clamp(-1.,1.)
                motion = frame[:,29:33].abs().sum(dim=1,keepdim=True).clamp(max=1.)
                # Half the compensation on release to limit rebound.
                slew = torch.where(speed.abs()>previous[:,25:26].abs(),slew,.5*slew)
                parts += (slew, frame[:,0:1], motion)
        return torch.cat(parts, dim=1)

    def forward_critic(self, obs):
        return self.value_net(obs)

    def forward(self, obs):
        return self.forward_actor(obs), self.forward_critic(obs)


class LengthActionHead(nn.Module):
    def __init__(self, multiplier, command_skip=False, turn_residual=False, turn_recovery=False,
                 arc_feedback=False, protect_forward_right=False, arc_precision=False,
                 temporal_drive=False, restart_training=False):
        super().__init__()
        self.wheels = nn.Linear(64,2)
        self.hips = nn.Linear(64,2)
        self.command = nn.Linear(2,2,bias=False) if command_skip else None
        self.register_buffer('wheel_multiplier',torch.tensor(float(multiplier)))
        self.turn = (nn.Sequential(nn.Linear(7,32), nn.Tanh(), nn.Linear(32,2), nn.Tanh())
                     if turn_residual else None)
        self.recovery = (nn.Sequential(nn.Linear(13,48), nn.Tanh(), nn.Linear(48,2), nn.Tanh())
                         if turn_recovery else None)
        self.arc_feedback = arc_feedback
        self.protect_forward_right = protect_forward_right
        self.straight = (nn.Sequential(nn.Linear(13,32), nn.Tanh(), nn.Linear(32,1), nn.Tanh())
                         if arc_precision else None)
        if temporal_drive:
            self.register_buffer('slew_gain', torch.tensor(0.))
            self.transient = nn.Sequential(nn.Linear(15,32), nn.Tanh(), nn.Linear(32,1), nn.Tanh())
        else:
            self.transient = None
        if restart_training:
            self.register_buffer('left_arc_gain', torch.tensor(0.))
        if arc_feedback:
            self.register_buffer('feedback_enabled', torch.tensor(0.))

    def _arc_correction(self, features, turn_gate, near_stop):
        speed, recent_arc = features[:,0:1], features[:,12:13]
        arc_gate = torch.minimum(turn_gate, (2.*speed.abs()).clamp(max=1.))
        if self.protect_forward_right:
            forward_right = (speed > 0.) & (features[:,1:2] < 0.)
            arc_gate = torch.where(forward_right, torch.zeros_like(arc_gate), arc_gate)
        correction_gate = torch.maximum(arc_gate, .8*near_stop*recent_arc)
        # Wheel coordinates are mirrored. Longitudinal feedback uses opposite
        # signs, and steering feedback is added with the same sign on both sides.
        heading = features[:,2:3]/5.
        forward_error = features[:,3:4]/10.
        lateral_error = features[:,4:5]/10.
        forward = (.45*forward_error).clamp(-.040,.040)
        steering = (.8*heading+.30*speed*lateral_error).clamp(-.045,.045)
        feedback = torch.cat((steering+forward,steering-forward),dim=1)
        residual_limit = torch.maximum(.035*arc_gate,.020*near_stop*recent_arc)
        correction = self.feedback_enabled*correction_gate*feedback+residual_limit*self.recovery(features)
        if hasattr(self,'left_arc_gain'):
            # Same wheel signs steer the mirrored axes. Fade out on either stick release.
            left_arc = speed.clamp(0.,1.)*features[:,1:2].clamp(0.,1.)
            correction = correction + self.left_arc_gain*left_arc
        if self.straight is not None:
            # Fade out with the slew-limited stick, leaving stationary balance unchanged.
            straight_gate = (5.*speed.abs()).clamp(max=1.)*(1.-turn_gate)*(1.-recent_arc)
            drive = .020*straight_gate*self.straight(features)
            correction = correction + torch.cat((-drive,drive),dim=1)
        return correction

    def _drive_correction(self, latent, turn_gate):
        features = latent[:,128:141]
        slew, pitch, motion = latent[:,141:142], latent[:,142:143], latent[:,143:144]
        recent_arc = features[:,12:13]
        gate = (1.-turn_gate)*(1.-recent_arc)*(1.-motion)
        # At neutral, allow only a small settling correction when the robot
        # is still moving or away from the encoder target.
        rate = features[:,8:9]
        wheel_speed = features[:,10:12].abs().sum(dim=1,keepdim=True)
        residual_motion = (features[:,3:4].abs()+4.*wheel_speed+rate.abs()).clamp(max=1.)
        limit = .008*residual_motion + .012*slew.abs()
        inputs = torch.cat((features,slew,pitch),dim=1)
        drive = gate*(limit*self.transient(inputs) - self.slew_gain*slew)
        return torch.cat((-drive,drive),dim=1)

    def forward(self, latent):
        wheels = self.wheels(latent[:,:64])
        if self.command is not None:
            wheels = wheels + self.command(latent[:,128:130])
        wheels = wheels.clamp(-1,1)*self.wheel_multiplier
        if self.turn is not None:
            # Exactly zero at neutral yaw, including straight starts and leg motion.
            gate = (latent[:,129:130].abs()*2.).clamp(max=1.)
            delta = .035*gate*self.turn(latent[:,128:135])
            wheels = torch.clamp(wheels+delta, -self.wheel_multiplier, self.wheel_multiplier)
            if self.recovery is not None:
                recent_turn = latent[:,140:141]
                near_stop = (1.-4.*latent[:,128:129].abs()).clamp(min=0.)
                features = latent[:,128:141]
                if self.arc_feedback:
                    correction = self._arc_correction(features, gate, near_stop)
                    if self.transient is not None:
                        correction = correction + self._drive_correction(latent,gate)
                else:
                    limit = torch.maximum(.035*gate, .020*near_stop*recent_turn)
                    correction = limit*self.recovery(features)
                wheels = torch.clamp(wheels+correction, -self.wheel_multiplier, self.wheel_multiplier)
        return torch.cat((wheels,self.hips(latent[:,64:128])),dim=1)


class LegLengthPolicy(ActorCriticPolicy):
    """Four actions, both actor branches receive all temporal observations."""
    def __init__(self, *args, wheel_multiplier=.6, command_skip=False, frame_width=None,
                 turn_residual=False, arc_feedback=False, protect_forward_right=False,
                 arc_precision=False, temporal_drive=False, restart_training=False, **kwargs):
        self.wheel_multiplier = float(wheel_multiplier)
        self.command_skip = bool(command_skip)
        self.frame_width = frame_width
        self.turn_residual = turn_residual
        self.arc_feedback = arc_feedback
        self.protect_forward_right = protect_forward_right
        self.arc_precision = arc_precision
        self.temporal_drive = temporal_drive
        self.restart_training = restart_training
        if restart_training and not temporal_drive:
            raise ValueError('Restart training requires temporal drive')
        if temporal_drive and not arc_precision:
            raise ValueError('Temporal drive requires arc precision')
        if arc_precision and not (arc_feedback and protect_forward_right):
            raise ValueError('Arc precision requires a protected arc feedback policy')
        if protect_forward_right and not arc_feedback:
            raise ValueError('Forward-right protection requires arc feedback')
        if arc_feedback and frame_width != 34:
            raise ValueError('Arc feedback requires turn recovery observations')
        if ((turn_residual and (not command_skip or frame_width not in (33,34))) or
                (frame_width == 34 and not turn_residual)):
            raise ValueError('Turn residual requires visible-motion command and odometry inputs')
        if not math.isfinite(wheel_multiplier) or not 0 < wheel_multiplier <= 1:
            raise ValueError('Wheel multiplier must be in (0,1]')
        ActorCriticPolicy.__init__(self, *args, **kwargs)
        if self.command_skip and self.frame_width not in (29,33,34):
            raise ValueError('Unsupported command skip observation width')
        # 27-field checkpoints are accepted only so their actors can initialize
        # the current 29-field policy. The run/spec loader enforces deployment shape.
        if (self.frame_width not in (27,29,33,34) or
                self.observation_space.shape[0] not in range(5*self.frame_width,11*self.frame_width,self.frame_width)
                or self.action_space.shape != (4,)):
            raise ValueError('Length policy requires 5-10 history frames and four actions')

    def _build_mlp_extractor(self):
        n = self.observation_space.shape[0]
        if self.frame_width is None:
            self.frame_width = next((w for w in (29,27,33) if n in range(5*w,11*w,w)),0)
        self.mlp_extractor = LengthExtractor(n,self.command_skip,self.frame_width,self.turn_residual,
                                             self.temporal_drive).to(self.device)

    def _build(self, lr_schedule):
        ActorCriticPolicy._build(self, lr_schedule)
        self.action_net = LengthActionHead(self.wheel_multiplier, self.command_skip, self.turn_residual,
                                           self.frame_width == 34, self.arc_feedback,
                                           self.protect_forward_right,self.arc_precision,
                                           self.temporal_drive,self.restart_training).to(self.device)
        self.action_net.apply(lambda module: self.init_weights(module, gain=.01))
        # Start with nominal leg lengths, without four independent joint motion.
        nn.init.zeros_(self.action_net.hips.weight)
        nn.init.zeros_(self.action_net.hips.bias)
        if self.action_net.command is not None:
            nn.init.zeros_(self.action_net.command.weight)
        if self.turn_residual:
            self.mlp_extractor.wheel_net.requires_grad_(False)
            self.mlp_extractor.hip_net.requires_grad_(False)
            self.action_net.requires_grad_(False)
            self.log_std.requires_grad_(False)
            self.action_net.turn.requires_grad_(True)
            self.init_weights(self.action_net.turn[0], gain=1.)
            nn.init.zeros_(self.action_net.turn[2].weight)
            nn.init.zeros_(self.action_net.turn[2].bias)
            if self.action_net.recovery is not None:
                self.action_net.turn.requires_grad_(False)
                self.action_net.recovery.requires_grad_(True)
                self.init_weights(self.action_net.recovery[0], gain=1.)
                nn.init.zeros_(self.action_net.recovery[2].weight)
                nn.init.zeros_(self.action_net.recovery[2].bias)
            for branch in (self.action_net.straight,self.action_net.transient):
                if branch is not None:
                    branch.requires_grad_(True)
                    self.init_weights(branch[0],gain=1.)
                    nn.init.zeros_(branch[2].weight)
                    nn.init.zeros_(branch[2].bias)
        self.optimizer = self.optimizer_class(self.parameters(), lr=lr_schedule(1), **self.optimizer_kwargs)

    def _get_constructor_parameters(self):
        return {**super()._get_constructor_parameters(), 'wheel_multiplier':self.wheel_multiplier,
                'command_skip':self.command_skip, 'frame_width':self.frame_width,
                'turn_residual':self.turn_residual, 'arc_feedback':self.arc_feedback,
                'protect_forward_right':self.protect_forward_right,'arc_precision':self.arc_precision,
                'temporal_drive':self.temporal_drive,'restart_training':self.restart_training}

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
    from robot_interface.leg_motion import CONTRACT, DANCE_CONTRACT, VISIBLE_CONTRACT
    legacy_migration = spec.get('leg_motion') == CONTRACT and target_spec.get('leg_motion') == DANCE_CONTRACT
    visible_migration = spec.get('leg_motion') == DANCE_CONTRACT and target_spec.get('leg_motion') == VISIBLE_CONTRACT
    dance_migration = legacy_migration or visible_migration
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
        span = .013 if visible_migration else DANCE_CONTRACT['residual_span_m']
        if not np.allclose(np.abs(bounds-nominal), span, atol=1e-12, rtol=0):
            raise ValueError('Motion migration source IK span differs from its verified contract')
        if visible_migration and spec['leg_motion']['residual_span_m'] != target_spec['leg_motion']['residual_span_m']:
            raise ValueError('Visible motion must preserve the existing residual scale')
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
    if source.policy.turn_residual and not model.policy.turn_residual:
        raise ValueError('Actor initialization would discard the learned turn branch')
    if model.policy.action_net.recovery is not None and not source.policy.turn_residual:
        raise ValueError('Turn recovery requires a pretrained turn residual')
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
            if name.endswith('.0.weight') and destination[name].shape != value.shape and width!=target_width:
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
