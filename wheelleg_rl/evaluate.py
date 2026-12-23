"""Independent deterministic evaluation; report balance and drift, not return alone."""
import argparse
from contextlib import ExitStack
from concurrent.futures import ProcessPoolExecutor, as_completed
import io
import json
import multiprocessing as mp
from pathlib import Path
import time

import numpy as np
import torch
from .leg_policy import load_run_policy, sha256

from .motion_response import response_events, response_summary
from .env import WheelLegBalanceEnv
from .run_config import PROJECT, resolve_run, simulation_kwargs, simulation_model_path, simulation_spec_path


def _initialize_worker(checkpoint):
    from stable_baselines3 import PPO
    global _worker_model
    torch.set_num_threads(1)
    _worker_model = None if checkpoint is None else PPO.load(io.BytesIO(checkpoint), device='cpu')


def _worker_evaluate(kwargs):
    return evaluate(_worker_model, **kwargs)


def _progress(label, completed, episodes, row, started):
    print(f'EVAL_PROGRESS {label} {completed}/{episodes} seed={row["seed"]} '
          f'drift={row["max_drift_m"]:.4f}m end={row["end_reason"]} '
          f'elapsed={time.perf_counter()-started:.1f}s', flush=True)


def _parallel_evaluate(model, workers, episodes, progress, label, kwargs):
    checkpoint = None
    if model is not None:
        buffer = io.BytesIO()
        model.save(buffer)
        checkpoint = buffer.getvalue()
    started, rows, template = time.perf_counter(), [], None
    with ProcessPoolExecutor(max_workers=min(workers, episodes), mp_context=mp.get_context('spawn'),
                             initializer=_initialize_worker, initargs=(checkpoint,)) as pool:
        futures = [pool.submit(_worker_evaluate, {**kwargs, 'episodes': 1, 'seed': kwargs['seed']+i})
                   for i in range(episodes)]
        for future in as_completed(futures):
            result = future.result()
            template = result
            rows.extend(result['trials'])
            if progress:
                _progress(label, len(rows), episodes, result['trials'][0], started)
    rows.sort(key=lambda row: row['seed'])
    template['evaluation_seed_start'] = kwargs['seed']
    return summarize(rows, template)


def phase_metrics(displacement, speed, dt, drift_limit_m, initial_offset_m=0.):
    """Separate startup and later motion without resetting the target at 5 s."""
    xy = np.asarray(displacement, dtype=float)
    distances = np.linalg.norm(xy, axis=1)
    boundary = max(1, round(5/dt))
    crossings = np.flatnonzero(distances >= drift_limit_m)
    first_crossing = (0. if abs(initial_offset_m) >= drift_limit_m else
                      float((crossings[0]+1)*dt) if len(crossings) else None)
    result = {
        'startup_max_drift_first_5s_m': float(max(abs(initial_offset_m), max(distances[:boundary]))),
        'displacement_at_5s_forward_left_m': None,
        'max_drift_after_5s_m': None,
        'max_additional_displacement_after_5s_m': None,
        'within_5cm_fraction_after_5s': None,
        'rms_speed_after_5s_m_s': None,
        'first_drift_limit_crossing_s': first_crossing,
        'mean_drift_last_5s_m': float(np.mean(distances[-boundary:])),
    }
    if len(xy) >= boundary:
        result['displacement_at_5s_forward_left_m'] = xy[boundary-1].tolist()
    if len(xy) > boundary:
        result.update(
            max_drift_after_5s_m=float(max(distances[boundary:])),
            max_additional_displacement_after_5s_m=float(np.linalg.norm(
                xy[boundary:]-xy[boundary-1], axis=1).max()),
            within_5cm_fraction_after_5s=float(np.mean(distances[boundary:] < .05)),
            rms_speed_after_5s_m_s=float(np.sqrt(np.mean(np.square(speed[boundary:])))))
    return result


def turn_release_metrics(drift, options, dt):
    """Measure tracking error from the sample before both axes reach raw neutral."""
    options = options or {}
    yaw = options.get('yaw_schedule_s', [])
    speed = options.get('command_schedule_s', [])
    if not (yaw and any(value for _, value in yaw) and yaw[-1][1] == 0
            and (not speed or speed[-1][1] == 0)):
        return {}
    release = max(yaw[-1][0], speed[-1][0] if speed else 0.)
    index = int(np.ceil(release/dt - 1e-9))
    if not 0 < index < len(drift):
        return {}
    initial = float(drift[index-1])
    peak = float(max(drift[index-1:]))
    return {'turn_release_initial_error_m': initial,
            'turn_release_peak_error_m': peak,
            'turn_release_growth_m': peak-initial}


def evaluate(model, model_path, spec_path, episodes=20, seed=10000, render_mode=None, reset_pitch_deg=3,
             wheel_friction="none", wheel_torque_cap_nm=None, wheel_armature=None,
             control_delay="none", drift_limit_m=.3, workers=1, progress=False,
             progress_label='evaluation', trace_dir=None, reset_options=None, **reward_kwargs):
    if episodes < 1 or workers < 1:
        raise ValueError('Episodes and workers must be positive')
    if not np.isfinite(drift_limit_m) or drift_limit_m <= 0:
        raise ValueError('Evaluation drift limit must be positive and finite')
    if render_mode is not None and workers != 1:
        raise ValueError('Rendered evaluation requires one worker')
    if workers > 1:
        return _parallel_evaluate(model, workers, episodes, progress, progress_label, dict(
            model_path=model_path, spec_path=spec_path, seed=seed, reset_pitch_deg=reset_pitch_deg,
            wheel_friction=wheel_friction, wheel_torque_cap_nm=wheel_torque_cap_nm,
            wheel_armature=wheel_armature, control_delay=control_delay, drift_limit_m=drift_limit_m,
            trace_dir=trace_dir, reset_options=reset_options, **reward_kwargs))
    env = WheelLegBalanceEnv(**reward_kwargs, model_path=model_path, spec_path=spec_path,
                             render_mode=render_mode, reset_pitch_deg=reset_pitch_deg,
                             wheel_friction=wheel_friction, wheel_torque_cap_nm=wheel_torque_cap_nm,
                             wheel_armature=wheel_armature, control_delay=control_delay)
    motion_enabled=bool(getattr(env,'policy_spec',{}).get('leg_motion'))
    with ExitStack() as resources:
        resources.callback(env.close)
        rows = []
        started = time.perf_counter()
        for i in range(episodes):
            obs, initial = env.reset(seed=seed+i, options=reset_options)
            trace = None
            if trace_dir is not None:
                Path(trace_dir).mkdir(parents=True, exist_ok=True)
                trace = resources.enter_context((Path(trace_dir)/f'seed-{seed+i}.jsonl').open('x', encoding='utf-8'))
                trace.write(json.dumps({'kind': 'reset', 'seed': seed+i, **initial,
                                       'reset_options': reset_options,
                                       'observation': obs.tolist(),
                                       'encoder_note': 'Relative axle encoder integral; not corrected base odometry'})+'\n')
            pitches, rolls, drift, speed, torques, yaws, yaw_rates = [], [], [], [], [], [], []
            total = 0.0
            peak_hip_torque, peak_closure_gap = 0.0, 0.0
            breakaway_pitch, stuck_steps = [], 0
            actions, hip_offsets, heights = [], [], []
            hip_torques, hip_positions, hip_speeds = [], [], []
            forward, lateral, encoders, base_paths = [], [], [], []
            tracking, tracking_speed, wheel_speeds = [], [], []
            raw_commands, filtered_commands, body_speeds, command_yaws = [], [], [], []
            motion_actual, motion_desired, motion_active, motion_roll = [], [], [], []
            motion_contacts=[]
            motion_reference_roll=[]
            while True:
                action = (np.zeros(env.action_space.shape, np.float32) if model is None
                          else model.predict(obs, deterministic=True)[0])
                actions.append(np.clip(action, -1, 1))
                obs, reward, terminated, truncated, info = env.step(action)
                if motion_enabled:
                    nominal=np.asarray(env.policy_spec['leg_geometry']['nominal_length_m'])
                    motion_actual.append(np.asarray(info.get('leg_actual_length_m',nominal))-nominal)
                    motion_desired.append(info.get('leg_reference_offset_m',[0.,0.]))
                    motion_active.append(info.get('leg_motion_active',False))
                    motion_roll.append(info.get('roll_tracking_error_rad',np.pi))
                    motion_contacts.append(info.get('both_wheels_in_contact',False))
                    motion_reference_roll.append(info.get('target_roll_rad',0.))
                total += reward
                peak_hip_torque = max(peak_hip_torque, info.get("peak_hip_torque_nm", 0.0))
                peak_closure_gap = max(peak_closure_gap, info.get("closure_gap_mm", 0.0))
                pitches.append(info.get("pitch_deg", 90))
                rolls.append(info.get("roll_deg", 90))
                drift.append(info.get("drift_m", 10))
                speed.append(info.get("speed_m_s", 10))
                torques.append(info.get("wheel_torque_nm", [0, 0]))
                yaws.append(np.deg2rad(info.get("heading_error_deg",info.get("yaw_deg", 180))))
                yaw_rates.append(info.get("yaw_rate_error_rad_s",info.get("yaw_rate_rad_s", 10)))
                if info.get("wheel_breakaways"):
                    breakaway_pitch.append(abs(info["pitch_deg"]))
                stuck_steps += bool(info.get("wheel_stuck") and any(info["wheel_stuck"]))
                hip_offsets.append(info.get("hip_target_offset_rad", [0, 0, 0, 0]))
                hip_torques.append(info.get('hip_torque_nm', [0]*4))
                hip_positions.append(info.get('hip_position_offset_rad', [0]*4))
                hip_speeds.append(info.get('hip_velocity_rad_s', [0]*4))
                heights.append(info.get("base_height_change_m", 0.0))
                signed = info.get('displacement_forward_left_m', [0., 0.])
                tracking.append(info.get('tracking_error_forward_left_m',signed))
                tracking_speed.append(info.get('tracking_speed_error_m_s',info.get('speed_m_s',10)))
                peak = info.get('substep_peak_wheel_speed_rad_s')
                wheel_speeds.append(peak if peak is not None else max(map(abs,info.get('wheel_velocity_rad_s',[0.,0.]))))
                raw_commands.append(info.get('command_velocity_m_s',0.))
                filtered_commands.append(info.get('filtered_command_velocity_m_s',0.))
                body_speeds.append(info.get('body_command_forward_speed_m_s',0.))
                command_yaws.append(info.get('command_yaw_rate_rad_s',0.))
                forward.append(signed[0])
                lateral.append(signed[1])
                encoders.append(float(np.mean(info.get('encoder_forward_travel_right_left_m', [0., 0.]))))
                base_paths.append(info.get('base_forward_path_m',signed[0]))
                if trace is not None and (len(pitches) % 10 == 0 or terminated or truncated):
                    trace.write(json.dumps({'kind': 'step', 'seed': seed+i, **info,
                                            'observation': obs.tolist(), 'action': action.tolist()})+'\n')
                if terminated or truncated:
                    break
            if trace is not None:
                trace.close()
            rms_pitch = float(np.sqrt(np.mean(np.square(pitches))))
            max_yaw_deviation = float(np.max(np.abs(np.rad2deg(yaws))))
            max_drift = max(max(drift), abs(initial.get('initial_forward_position_offset_m', 0.)))
            qualified = bool(truncated and rms_pitch < 5 and max_drift < drift_limit_m and max_yaw_deviation < 15)
            # Limit-cycle indicators, skipping the first 2 s of recovery (hardware 2026-11-06: 56% / 0.063).
            settled = np.abs(np.array(torques[200:]))
            saturation = float(np.mean(settled >= 0.99*env.wheel_torque_cap_nm)) if settled.size else None
            action_rate = float(np.mean(np.sum(np.diff(actions, axis=0)[199:]**2, 1))) if settled.size else None
            rows.append({"seed": seed+i, **initial, "return": float(total),
                         "extra_delay_ms": env.extra_delay, "wheel_torque_gain": env.torque_gain.tolist(),
                         "wheel_backlash_deg": np.rad2deg(env.backlash.gap).tolist(),
                         "torque_saturation_fraction": saturation, "mean_action_rate_sq": action_rate,
                         "max_abs_hip_target_offset_rad": float(np.max(np.abs(hip_offsets))),
                         "mean_abs_hip_target_offset_rad": float(np.mean(np.abs(hip_offsets))),
                         "base_height_change_range_m": [float(min(heights)), float(max(heights))],
                         "survived_seconds": len(pitches)*env.dt, "reached_time_limit": bool(truncated),
                         "qualified_balance": qualified, "end_reason": info["reason"],
                         "rms_pitch_deg": rms_pitch, "max_abs_pitch_deg": float(np.max(np.abs(pitches))),
                         "max_abs_roll_deg": float(np.max(np.abs(rolls))), "max_drift_m": float(max_drift),
                         "rms_speed_m_s": float(np.sqrt(np.mean(np.square(speed)))),
                         "rms_tracking_speed_error_m_s":float(np.sqrt(np.mean(np.square(tracking_speed)))),
                         "max_yaw_deviation_deg": max_yaw_deviation,
                         "rms_yaw_rate_rad_s": float(np.sqrt(np.mean(np.square(yaw_rates)))),
                         "peak_wheel_torque_nm": float(np.max(np.abs(torques))),
                         "peak_hip_torque_nm": float(peak_hip_torque),
                         "peak_closure_gap_mm": float(peak_closure_gap),
                         "wheel_breakaway_events": len(breakaway_pitch),
                         "mean_abs_pitch_at_breakaway_deg": float(np.mean(breakaway_pitch)) if breakaway_pitch else None,
                         "any_wheel_stuck_fraction": stuck_steps/len(pitches)})
            tail = min(len(forward), round(10/env.dt))
            times = np.arange(tail)*env.dt
            slope = float(np.polyfit(times, np.asarray(tracking)[-tail:,0], 1)[0]) if tail > 1 else 0.0
            rows[-1].update(final_displacement_forward_left_m=[forward[-1], lateral[-1]],
                            max_abs_lateral_drift_m=float(np.max(np.abs(np.asarray(tracking)[:,1]))),
                            forward_drift_slope_last_10s_m_s=slope,
                            max_drift_first_2s_m=float(max(max(drift[:max(1, round(2/env.dt))]),
                                                         abs(initial.get('initial_forward_position_offset_m', 0.)))),
                            encoder_minus_base_final_m=encoders[-1]-base_paths[-1],
                            max_abs_encoder_minus_base_m=float(np.max(np.abs(np.array(encoders)-base_paths))))
            rows[-1].update(phase_metrics(tracking, tracking_speed, env.dt,
                                          drift_limit_m, initial.get('initial_forward_position_offset_m', 0.)))
            rows[-1].update(turn_release_metrics(drift, reset_options, env.dt))
            window=max(1,round(5/env.dt))
            rows[-1].update(max_abs_wheel_speed_rad_s=float(np.max(np.abs(wheel_speeds))),
                max_position_error_last_5s_m=float(np.max(np.linalg.norm(np.asarray(tracking)[-window:],axis=1))),
                rms_tracking_speed_last_5s_m_s=float(np.sqrt(np.mean(np.square(tracking_speed[-window:])))))
            rows[-1]['response_events'] = response_events(raw_commands, filtered_commands,
                body_speeds, command_yaws, env.dt)
            rows[-1].update(hip_torque_saturation_fraction=float(np.mean(np.abs(hip_torques) >= .99*3.5)),
                max_abs_hip_position_offset_rad=float(np.max(np.abs(hip_positions))),
                max_abs_hip_velocity_rad_s=float(np.max(np.abs(hip_speeds))))
            if motion_enabled:
                from robot_interface.leg_motion import tracking_metrics
                rows[-1].update(tracking_metrics(motion_actual,motion_desired,motion_active,motion_roll))
                active=np.asarray(motion_active,bool)
                rows[-1]['motion_both_wheels_contact_fraction']=float(np.mean(np.asarray(motion_contacts)[active])) if active.any() else None
                if active.any():
                    height_range=float(np.ptp(np.asarray(heights)[active]))
                    reference_height_range=float(np.ptp(np.asarray(motion_desired)[active].mean(axis=1)))
                    roll_range=float(np.ptp(np.asarray(rolls)[active]))
                    reference_roll_range=float(np.ptp(np.rad2deg(np.asarray(motion_reference_roll)[active])))
                    rows[-1].update(motion_body_height_range_m=height_range,motion_body_roll_range_deg=roll_range,
                        motion_body_height_amplitude_ratio=height_range/reference_height_range if reference_height_range>1e-6 else None,
                        motion_body_roll_amplitude_ratio=roll_range/reference_roll_range if reference_roll_range>1e-3 else None)
            if env.direct_torque:
                rows[-1].pop('max_abs_hip_target_offset_rad')
                rows[-1].pop('mean_abs_hip_target_offset_rad')
                rows[-1].update(mean_abs_hip_torque_nm=float(np.mean(np.abs(hip_torques))),
                                hip_torque_saturation_fraction=float(np.mean(np.abs(hip_torques)>=3.5*.99)),
                                max_abs_hip_position_offset_rad=float(np.max(np.abs(hip_positions))),
                                max_abs_hip_velocity_rad_s=float(np.max(np.abs(hip_speeds))))
            if progress:
                _progress(progress_label, i+1, episodes, rows[-1], started)
        metadata = {"evaluation_seed_start": seed,
                "initial_pitch_range_deg": [-reset_pitch_deg, reset_pitch_deg],
                "drift_reference": "integrated slewed linear/yaw command path" if getattr(env, 'length_control', False) else "reset position",
                "horizon_seconds": env.max_steps * env.dt, "deterministic_actions": True,
                "wheel_friction": wheel_friction, "wheel_torque_cap_nm": env.wheel_torque_cap_nm, "wheel_armature": wheel_armature, "control_delay": control_delay,
                "extra_delay_ms": list(env.extra_delay_ms), "wheel_torque_gain": list(env.wheel_torque_gain),
                "wheel_backlash_deg": list(env.wheel_backlash_deg),
                "qualification": f"{env.max_steps*env.dt:g}s horizon, RMS pitch <5deg, maximum horizontal drift <{drift_limit_m:g}m, commanded heading error <15deg; any nonwheel floor contact terminates",
                "qualification_drift_limit_m": drift_limit_m, "reset_options": reset_options,
                "control_mode": 'direct_hip_torque' if env.direct_torque else 'pd_leg_length' if getattr(env, 'length_control', False) else 'hip_position_target',
                "run_pd_enabled": not env.direct_torque}
        return summarize(rows, metadata)


def summarize(rows, metadata):
    """One reducer for serial and parallel trials, always in seed order."""
    report = {**metadata, "episodes": len(rows),
            "mean_return": float(np.mean([r["return"] for r in rows])),
            "mean_survival_seconds": float(np.mean([r["survived_seconds"] for r in rows])),
            "horizon_success_rate": float(np.mean([r["reached_time_limit"] for r in rows])),
            "qualified_balance_rate": float(np.mean([r["qualified_balance"] for r in rows])),
            "mean_rms_pitch_deg": float(np.mean([r["rms_pitch_deg"] for r in rows])),
            "mean_rms_tracking_speed_error_m_s":float(np.mean([r['rms_tracking_speed_error_m_s'] for r in rows])),
            "p95_max_heading_error_deg":float(np.percentile([r['max_yaw_deviation_deg'] for r in rows],95)),
            "mean_max_drift_m": float(np.mean([r["max_drift_m"] for r in rows])),
            "max_drift_m": float(max(r["max_drift_m"] for r in rows)),
            "p95_max_drift_m": float(np.percentile([r["max_drift_m"] for r in rows], 95)),
            "mean_wheel_breakaway_events": float(np.mean([r["wheel_breakaway_events"] for r in rows])),
            "mean_torque_saturation_fraction": float(np.mean([r["torque_saturation_fraction"] or 0 for r in rows])),
            "max_torque_saturation_fraction": float(np.max([r["torque_saturation_fraction"] or 0 for r in rows])),
            "mean_action_rate_sq": float(np.mean([r["mean_action_rate_sq"] or 0 for r in rows])),
            "max_abs_wheel_speed_rad_s":float(max(r['max_abs_wheel_speed_rad_s'] for r in rows)),
            "worst_final_5s_position_error_m":float(max(r['max_position_error_last_5s_m'] for r in rows)),
            "worst_final_5s_speed_rms_m_s":float(max(r['rms_tracking_speed_last_5s_m_s'] for r in rows)),
            "mean_abs_forward_drift_slope_last_10s_m_s": float(np.mean([
                abs(r['forward_drift_slope_last_10s_m_s']) for r in rows])),
            "mean_max_abs_encoder_minus_base_m": float(np.mean([
                r['max_abs_encoder_minus_base_m'] for r in rows])),
            "mean_max_abs_lateral_drift_m": float(np.mean([r['max_abs_lateral_drift_m'] for r in rows])),
            "end_reasons": {k: sum(r["end_reason"] == k for r in rows) for k in sorted({r["end_reason"] for r in rows})},
            "trials": rows}
    report.update(response_summary([event for row in rows for event in row.get('response_events',[])]))
    for key in ('turn_release_initial_error_m', 'turn_release_peak_error_m', 'turn_release_growth_m'):
        values = [row[key] for row in rows if key in row]
        if values:
            report['worst_'+key] = max(values)
    motion_rows=[r for r in rows if r.get('motion_active_samples',0)>0]
    if motion_rows:
        report.update(motion_episodes=len(motion_rows),
            worst_motion_length_rmse_m=max(r['motion_length_rmse_m'] for r in motion_rows),
            mean_motion_length_rmse_m=float(np.mean([r['motion_length_rmse_m'] for r in motion_rows])),
            worst_motion_roll_rmse_deg=max(r['motion_roll_rmse_deg'] for r in motion_rows),
            min_motion_amplitude_ratio=min(min(r['motion_amplitude_ratio_right_left']) for r in motion_rows),
            max_motion_amplitude_ratio=max(max(r['motion_amplitude_ratio_right_left']) for r in motion_rows),
            min_motion_both_wheels_contact_fraction=min(r['motion_both_wheels_contact_fraction'] for r in motion_rows))
        for metric in ('motion_body_height_range_m','motion_body_roll_range_deg',
                       'motion_body_height_amplitude_ratio','motion_body_roll_amplitude_ratio'):
            values=[r[metric] for r in motion_rows if r.get(metric) is not None]
            report['min_'+metric]=min(values) if values else None
    for key in ('startup_max_drift_first_5s_m', 'max_drift_after_5s_m',
                'max_additional_displacement_after_5s_m', 'within_5cm_fraction_after_5s',
                'rms_speed_after_5s_m_s', 'mean_drift_last_5s_m'):
        values = [r[key] for r in rows if r.get(key) is not None]
        output_key = 'mean_final_5s_drift_m' if key == 'mean_drift_last_5s_m' else 'mean_'+key
        report[output_key] = float(np.mean(values)) if values else None
    if report['control_mode'] == 'direct_hip_torque':
        report.update(control_mode='direct_hip_torque', run_pd_enabled=False,
                      mean_abs_hip_torque_nm=float(np.mean([r['mean_abs_hip_torque_nm'] for r in rows])),
                      mean_hip_torque_saturation_fraction=float(np.mean([r['hip_torque_saturation_fraction'] for r in rows])),
                      max_abs_hip_position_offset_rad=float(max(r['max_abs_hip_position_offset_rad'] for r in rows)),
                      max_abs_hip_velocity_rad_s=float(max(r['max_abs_hip_velocity_rad_s'] for r in rows)))
    else:
        report.update(mean_abs_hip_target_offset_rad=float(np.mean([r['mean_abs_hip_target_offset_rad'] for r in rows])),
                      max_abs_hip_target_offset_rad=float(max(r['max_abs_hip_target_offset_rad'] for r in rows)))
    report.update(max_peak_hip_torque_nm=float(max(r['peak_hip_torque_nm'] for r in rows)),
        max_peak_closure_gap_mm=float(max(r['peak_closure_gap_mm'] for r in rows)),
        max_hip_torque_saturation_fraction=float(max(r['hip_torque_saturation_fraction'] for r in rows)),
        max_abs_hip_position_offset_rad=float(max(r['max_abs_hip_position_offset_rad'] for r in rows)),
        max_abs_hip_velocity_rad_s=float(max(r['max_abs_hip_velocity_rad_s'] for r in rows)))
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", nargs="?", help="Saved PPO run or deploy; defaults to deploy")
    p.add_argument("--episodes", type=int, default=20)
    p.add_argument('--workers', type=int, help='CPU workers; defaults to 1 for deployment ONNX, 4 for PPO')
    p.add_argument('--trace-dir', type=Path, help='Write 10 Hz diagnostic traces; existing seed files are protected')
    p.add_argument("--watch", action="store_true")
    p.add_argument("--checkpoint", default="best_model.zip")
    p.add_argument("--pitch-range", type=float, default=3)
    p.add_argument("--seed", type=int, default=10000)
    p.add_argument("--seconds", type=float, help="Override the saved simulation episode duration")
    p.add_argument("--drift-limit", type=float, help="Qualification threshold in metres; defaults to saved threshold")
    p.add_argument("--output", type=Path, help="Report path relative to run directory, or absolute")
    p.add_argument("--randomized", action="store_true", help="Use the saved actuator randomization ranges")
    p.add_argument("--wheel-friction", choices=("none", "measured", "random"))
    p.add_argument("--wheel-torque-cap", type=float, help="Clip wheel torque like hardware (ground mode 0.8 N*m)")
    p.add_argument("--wheel-armature", type=float, help="Wheel reflected rotor inertia kg*m^2 (measured ~0.0044)")
    p.add_argument("--control-delay", choices=("none", "measured"))
    p.add_argument("--extra-delay-ms", type=int, nargs=2, metavar=("LO", "HI"),
                   help="Per-episode extra motor-side delay range after the MC02 applies the command")
    p.add_argument("--wheel-torque-gain", type=float, nargs=2, metavar=("LO", "HI"))
    p.add_argument("--wheel-backlash-deg", type=float, nargs=2, metavar=("LO", "HI"))
    args = p.parse_args()
    run = resolve_run(args.run or PROJECT/'deploy')
    deployed = run == PROJECT/'deploy'
    if args.workers is None:
        args.workers = 1 if deployed or args.watch else 4
    if deployed and args.workers != 1:
        p.error('Deployment ONNX evaluation requires --workers 1')
    if args.episodes < 1 or not 1 <= args.workers <= 16:
        p.error('Use positive episodes and 1..16 workers')
    if args.watch and args.workers != 1:
        p.error('--watch requires --workers 1')
    sim = simulation_kwargs(run, randomized=args.randomized)
    if args.seconds is not None:
        if not np.isfinite(args.seconds) or args.seconds <= 0:
            p.error('--seconds must be positive and finite')
        sim['episode_seconds'] = args.seconds
    config = json.loads((run/'config.json').read_text())
    drift_limit = args.drift_limit if args.drift_limit is not None else config.get('qualification_drift_limit_m', .3)
    if not np.isfinite(drift_limit) or drift_limit <= 0:
        p.error('--drift-limit must be positive and finite')
    for key, value in {
        "wheel_friction": args.wheel_friction, "wheel_torque_cap_nm": args.wheel_torque_cap,
        "wheel_armature": args.wheel_armature, "control_delay": args.control_delay,
        "extra_delay_ms": args.extra_delay_ms, "wheel_torque_gain": args.wheel_torque_gain,
        "wheel_backlash_deg": args.wheel_backlash_deg,
    }.items():
        if value is not None:
            sim[key] = value
    torch.set_num_threads(1)
    if deployed:
        from .watch import load_agent
        model = load_agent(run, 'onnx')
        policy = run/'policy/policy.onnx'
    else:
        model = load_run_policy(run, args.checkpoint)
        policy = run/args.checkpoint
    report = evaluate(model, simulation_model_path(run), simulation_spec_path(run),
                      args.episodes, seed=args.seed, render_mode="human" if args.watch else None,
                      reset_pitch_deg=args.pitch_range, drift_limit_m=drift_limit,
                      workers=args.workers, progress=True, trace_dir=args.trace_dir, **sim)
    report["source_run"] = str(run)
    report['engine'] = 'onnx' if deployed else 'ppo'
    report['checkpoint'] = policy.relative_to(run).as_posix()
    report['checkpoint_sha256'] = sha256(policy)
    report["simulation_settings"] = sim
    folder = PROJECT/'outputs' if deployed else run
    target = folder / (args.output or ('watch-evaluation-local.json' if args.watch else 'evaluation-local.json'))
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k:v for k,v in report.items() if k != "trials"}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
