"""Run a saved PPO or deployment ONNX policy in MuJoCo; never open a hardware link."""
import argparse
import json
import os
from pathlib import Path
import sys
import time

import numpy as np
import torch
from .leg_policy import load_run_policy
from .run_config import PROJECT, resolve_run, simulation_kwargs


def load_agent(run, engine, policy_dir=None):
    if engine == 'ppo':
        if policy_dir is not None:
            raise ValueError('--policy-dir requires --engine onnx')
        return load_run_policy(run)
    from robot_interface.observation import load_spec
    from robot_interface.policy_runtime import PolicyRuntime
    from .export_policy import OnnxAgent
    directory = policy_dir or (PROJECT/'deploy/policy' if run == (PROJECT/'checkpoints/latest').resolve()
                               else run/'deployment')
    directory = Path(directory)
    spec = load_spec(run/'policy_spec.json')
    if load_spec(directory/'policy_spec.json') != spec:
        raise ValueError('ONNX spec differs from the selected simulation run')
    runtime = PolicyRuntime(directory/'policy.onnx', spec, hardware_profile=spec['hardware_profile'])
    return OnnxAgent(runtime)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run')
    p.add_argument('--engine', choices=('ppo', 'onnx'), default='ppo')
    p.add_argument('--policy-dir', type=Path, help='Matching ONNX/spec directory; inferred from run by default')
    p.add_argument('--episodes', type=int, default=3)
    p.add_argument('--continuous', action='store_true', help='Keep resetting episodes until the window closes')
    p.add_argument('--episode-seconds', type=float, help='Simulation horizon override')
    p.add_argument('--travel-limit', type=float, help='Replay path-error limit in metres, in (0, 20]')
    p.add_argument('--seed', type=int, default=10000)
    p.add_argument('--headless', action='store_true', help='Run without a graphics window')
    p.add_argument('--viewer', choices=('image', 'native'),
                   default='image' if sys.platform.startswith('linux') else 'native',
                   help='Linux image viewer uses EGL; native uses MuJoCo GLX')
    p.add_argument('--keyboard', action='store_true', help='Hold W/S/A/D, release to centre; image viewer only')
    p.add_argument('--speed', type=float, default=.06, help='Keyboard forward/back speed (m/s)')
    p.add_argument('--yaw-rate', type=float, default=.3, help='Keyboard turn rate (rad/s)')
    p.add_argument('--motion-amplitude-mm', type=float, default=2., help='Leg reference amplitude per side; maximum set by exported policy contract')
    p.add_argument('--motion-period', type=float, default=6., help='Leg-motion period in seconds; range set by exported policy contract')
    p.add_argument('--motion-duration', type=float, default=18., help='Duration of each keyboard motion')
    p.add_argument('--camera-distance', type=float, default=.8, help='Camera distance in metres, .2..3')
    p.add_argument('--camera-fixed-height', action='store_true', help='Follow horizontal motion while keeping camera target height fixed')
    p.add_argument('--randomized', action='store_true', help='Use the saved randomization ranges')
    args = p.parse_args(argv)
    if args.episodes < 1:
        p.error('--episodes must be positive')
    for name in ('episode_seconds', 'travel_limit'):
        value = getattr(args, name)
        if value is not None and (not np.isfinite(value) or value <= 0):
            p.error('--'+name.replace('_', '-')+' must be finite and positive')
    if args.travel_limit is not None and args.travel_limit > 20:
        p.error('--travel-limit must be at most 20 metres for replay')
    if not np.isfinite(args.camera_distance) or not .2 <= args.camera_distance <= 3.:
        p.error('--camera-distance must be in [.2, 3] metres')
    if args.keyboard and (args.headless or args.viewer != 'image'):
        p.error('--keyboard requires --viewer image and a graphics window')
    run = resolve_run(args.run)
    sim = simulation_kwargs(run, randomized=args.randomized)
    if args.episode_seconds is not None:
        sim['episode_seconds'] = args.episode_seconds
    if args.travel_limit is not None:
        sim['travel_limit_m'] = args.travel_limit
    image_window = not args.headless and args.viewer == 'image'
    if image_window:
        os.environ.setdefault('MUJOCO_GL', 'egl')
    # Select EGL before anything imports the environment/MuJoCo renderer.
    from .env import WheelLegBalanceEnv
    torch.set_num_threads(1)
    agent = load_agent(run, args.engine, args.policy_dir)
    env = WheelLegBalanceEnv(model_path=run/'model/robot.xml', spec_path=run/'policy_spec.json',
                             render_mode=(None if args.headless else 'rgb_array' if image_window else 'human'),
                             replay_mode=True, **sim)
    env.camera_distance = args.camera_distance
    env.camera_fixed_height = args.camera_fixed_height
    control = window = None
    print(f'Simulation only | engine={args.engine} | run={run}\nSettings: {json.dumps(sim)}', flush=True)
    try:
        if args.keyboard:
            from .keyboard_control import KeyboardControl
            try:
                control = KeyboardControl(env.policy_spec, args.speed, args.yaw_rate,
                    motion_amplitude_mm=args.motion_amplitude_mm,
                    motion_period=args.motion_period, motion_duration=args.motion_duration)
            except ValueError as exc:
                p.error(str(exc))
            env.interactive_control = control
            print(control.message+'\nClick the simulation window to focus keyboard input.', flush=True)
        if image_window:
            from .image_viewer import ImageViewer
            from tkinter import TclError
            try:
                window = ImageViewer(control)
            except TclError as exc:
                p.error('Cannot open the desktop display. Run from an Ubuntu desktop terminal, '
                        'or use --headless without --keyboard. Details: '+str(exc))
        episode = 0
        while args.continuous or episode < args.episodes:
            if control is not None:
                control.reset()
            last_message = None
            obs, _ = env.reset(seed=args.seed+episode)
            if window is not None and not window.show(env.render(), 'Ready | '+(control.message if control else 'Watching')):
                return
            while True:
                deadline = time.perf_counter()+env.dt
                if window is not None and not window.poll():
                    return
                if control is not None:
                    if control.quit:
                        return
                    if control.reset_requested:
                        break
                    if control.paused:
                        if not window.show(env.render(), 'PAUSED | P resume | R reset | Q quit'):
                            return
                        time.sleep(.03)
                        continue
                if env.viewer is not None and not env.viewer.is_running():
                    return
                action, _ = agent.predict(obs, deterministic=True)
                obs, _, term, trunc, info = env.step(action)
                if control is not None and control.message != last_message:
                    print('KEYBOARD: '+control.message, flush=True)
                    last_message = control.message
                if window is not None and (env.steps % 5 == 0 or term or trunc):
                    text = (f'Episode {episode+1} | {info["elapsed_seconds"]:.2f}s | '
                            f'Pitch {info["pitch_deg"]:.2f} deg | Path error {info["drift_m"]:.3f} m')
                    if control is not None:
                        text += (f'\nv={env.command_velocity:+.2f} m/s yaw={env.command_yaw_rate:+.2f} rad/s '
                                 f'| motion={control.program["mode"]}/{control.phase}\n'+control.message)
                        if 'leg_actual_length_m' in info:
                            ref = np.asarray(info['leg_reference_offset_m'])*1000.
                            measured = (np.asarray(info['leg_actual_length_m'])-
                                        np.asarray(env.policy_spec['leg_geometry']['nominal_length_m']))*1000.
                            text += (f'\nLeg delta mm R/L: ref {ref[0]:+.2f}/{ref[1]:+.2f}'
                                     f' | measured {measured[0]:+.2f}/{measured[1]:+.2f}')
                    if not window.show(env.render(), text):
                        return
                if term or trunc:
                    print(f'Episode {episode+1}: {info["elapsed_seconds"]:.2f}s, '
                          f'{info["reason"]}, path error {info["drift_m"]:.3f}m', flush=True)
                    break
                if window is not None:
                    remaining = deadline-time.perf_counter()
                    if remaining > 0:
                        time.sleep(remaining)
            episode += 1
    except KeyboardInterrupt:
        pass
    finally:
        if window is not None:
            window.close()
        env.close()


if __name__ == '__main__':
    main()
