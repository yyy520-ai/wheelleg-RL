"""Portable saved-run paths and simulation settings shared by all entry points."""
import json
from pathlib import Path, PureWindowsPath

PROJECT = Path(__file__).resolve().parents[1]
DEFAULT_MODEL = PROJECT / '模型' / 'local_mveopfa7_g1s23n_mjcf_stl' / 'robot.ground-scene.xml'


def project_release():
    config = PROJECT / 'deploy' / 'ground_config.json'
    return json.loads(config.read_text(encoding='utf-8'))['release']


def resolve_run(value=None, *, project=PROJECT):
    """Resolve local paths and relocated Windows run pointers without changing archives."""
    project = Path(project).resolve()
    if value is None:
        folder = project / "outputs" / "wheelleg-ppo"
        pointer = folder / "latest-length-run.txt"
        if not pointer.is_file():
            raise FileNotFoundError('No completed PPO run. Train first or supply a run path.')
        else:
            value = pointer.read_text(encoding="utf-8").strip()
    raw = str(value).strip()
    if not raw:
        raise ValueError("Empty run path")
    normalized = raw.replace("\\", "/")
    path = Path(normalized).expanduser()
    candidates = [path] if path.is_absolute() else [project / path]
    # Only relocate the known experiment subtree, not arbitrary foreign paths.
    parts = PureWindowsPath(raw).parts
    for index in range(len(parts) - 1):
        if parts[index:index + 2] == ("outputs", "wheelleg-ppo"):
            candidates.append(project.joinpath(*parts[index:]))
            break
    for candidate in candidates:
        if candidate.is_dir():
            return candidate.resolve()
    raise FileNotFoundError(f"Saved run not found: {raw}. Supply --run /path/to/run or a project-relative path.")


def simulation_model_path(run):
    if run == PROJECT / 'deploy':
        return DEFAULT_MODEL
    return run / 'model' / 'robot.xml'


def simulation_spec_path(run):
    """Use the pinned deployment spec when simulating the published policy."""
    if run == PROJECT / 'deploy':
        return run / 'policy' / 'policy_spec.json'
    return run / 'policy_spec.json'


def simulation_kwargs(run, *, randomized=False):
    """Nominal measured conditions by default; optionally replay training randomization."""
    config = json.loads((Path(run) / "config.json").read_text(encoding="utf-8"))
    friction = config.get("wheel_friction", "none")
    delay = config.get("control_delay", "none")
    values = {
        "wheel_friction": friction.get("eval", "none") if isinstance(friction, dict) else friction,
        "wheel_torque_cap_nm": config.get("wheel_torque_cap_nm"),
        "wheel_armature": config.get("wheel_armature_kg_m2"),
        "control_delay": delay.get("mode", "none") if isinstance(delay, dict) else delay,
        # A tighter training boundary must not shorten qualification episodes.
        "travel_limit_m": config.get("evaluation_travel_limit_m", 1.0),
    }
    if isinstance(friction, dict) and friction.get('local_params'):
        import hashlib
        path = Path(run) / friction['local_params']
        if hashlib.sha256(path.read_bytes()).hexdigest() != friction['params_sha256']:
            raise ValueError('Saved friction parameter hash mismatch')
        values['wheel_friction_params'] = str(path.resolve())
    for name in ("heading_penalty", "drift_penalty", "action_rate_penalty", "hip_pose_penalty",
                 "position_reward_weight", "position_reward_scale_m", "stillness_reward_weight",
                 "stillness_speed_scale_m_s", "recenter_reward_weight", "reward_gamma",
                 "hip_action_rate_penalty", "position_reward_mode", "tracking_reward_weights", "tracking_reward_scales", "response_reward_weight",
                 "parking_velocity_gain", "parking_return_speed_m_s", "parking_hold_reward_weight", "parking_outward_penalty",
                 "motion_tracking_weight", "motion_roll_weight", "yaw_response_reward_weight", "lateral_velocity_penalty",
                 "startup_speed_penalty", "braking_speed_penalty", "turn_path_penalty", "turn_preview_penalty",
                 "turn_settle_penalty", "turn_margin_penalty", "wheel_stop_rad_s", "settle_window_penalty",
                 "restart_training"):
        if config.get(name) is not None:
            values[name] = config[name]
    if 'episode_seconds' in config:
        values['episode_seconds'] = config['episode_seconds']
    if randomized:
        if config.get('domain_randomization'):
            values['domain_randomization']=config['domain_randomization']
        settings = config.get("actuator_randomization") or {}
        for name in ("extra_delay_ms", "wheel_torque_gain", "wheel_backlash_deg"):
            if name in settings:
                values[name] = tuple(settings[name])
    return values
