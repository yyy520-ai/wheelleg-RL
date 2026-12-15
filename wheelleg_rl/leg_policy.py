"""Load only the current PD leg-length/history checkpoint contract."""
import hashlib
import json
from pathlib import Path
import numpy as np
from stable_baselines3 import PPO


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_run_policy(run,checkpoint='best_model.zip'):
    from .joint_policy import LegLengthPolicy
    from robot_interface.observation import load_spec,observation_size
    run=Path(run)
    config=json.loads((run/'config.json').read_text(encoding='utf-8'))
    if config.get('training_mode')!='pd_leg_length_history':
        raise ValueError('Only the current PD leg-length/history run is supported')
    spec=load_spec(run/'policy_spec.json')
    model=PPO.load(run/checkpoint,device='cpu')
    if (not isinstance(model.policy,LegLengthPolicy) or
            model.observation_space.shape!=(observation_size(spec),) or model.action_space.shape!=(4,) or
            model.policy.command_skip != config.get('neural_command_skip',False) or
            not np.isclose(model.policy.wheel_multiplier,config['wheel_action_multiplier'],rtol=0,atol=1e-7)):
        raise ValueError('Length checkpoint does not match its saved contract')
    return model
