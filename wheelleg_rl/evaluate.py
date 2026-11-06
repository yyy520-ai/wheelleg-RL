"""Independent deterministic evaluation; report balance and drift, not return alone."""
import argparse
import json
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import PPO

from .env import WheelLegBalanceEnv


def evaluate(model, model_path, spec_path, episodes=20, seed=10000, render_mode=None, reset_pitch_deg=3,
             wheel_friction="none", wheel_torque_cap_nm=None, wheel_armature=None,
             control_delay="none", **reward_kwargs):
    env = WheelLegBalanceEnv(**reward_kwargs, model_path=model_path, spec_path=spec_path,
                             render_mode=render_mode, reset_pitch_deg=reset_pitch_deg,
                             wheel_friction=wheel_friction, wheel_torque_cap_nm=wheel_torque_cap_nm,
                             wheel_armature=wheel_armature, control_delay=control_delay)
    rows = []
    for i in range(episodes):
        obs, initial = env.reset(seed=seed+i)
        pitches, rolls, drift, speed, torques, yaws, yaw_rates = [], [], [], [], [], [], []
        total = 0.0
        peak_hip_torque, peak_closure_gap = 0.0, 0.0
        breakaway_pitch, stuck_steps = [], 0
        actions, hip_offsets, heights = [], [], []
        while True:
            action = (np.zeros(env.action_space.shape, np.float32) if model is None
                      else model.predict(obs, deterministic=True)[0])
            actions.append(np.clip(action, -1, 1))
            obs, reward, terminated, truncated, info = env.step(action)
            total += reward
            peak_hip_torque = max(peak_hip_torque, info.get("peak_hip_torque_nm", 0.0))
            peak_closure_gap = max(peak_closure_gap, info.get("closure_gap_mm", 0.0))
            pitches.append(info.get("pitch_deg", 90))
            rolls.append(info.get("roll_deg", 90))
            drift.append(info.get("drift_m", 10))
            speed.append(info.get("speed_m_s", 10))
            torques.append(info.get("wheel_torque_nm", [0, 0]))
            yaws.append(np.deg2rad(info.get("yaw_deg", 180)))
            yaw_rates.append(info.get("yaw_rate_rad_s", 10))
            if info.get("wheel_breakaways"):
                breakaway_pitch.append(abs(info["pitch_deg"]))
            stuck_steps += bool(info.get("wheel_stuck") and any(info["wheel_stuck"]))
            hip_offsets.append(info.get("hip_target_offset_rad", [0, 0, 0, 0]))
            heights.append(info.get("base_height_change_m", 0.0))
            if terminated or truncated:
                break
        rms_pitch = float(np.sqrt(np.mean(np.square(pitches))))
        max_yaw_deviation = float(np.max(np.abs(np.rad2deg(np.unwrap(yaws)))))
        qualified = bool(truncated and rms_pitch < 5 and max(drift) < .3 and max_yaw_deviation < 15)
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
                     "max_abs_roll_deg": float(np.max(np.abs(rolls))), "max_drift_m": float(max(drift)),
                     "rms_speed_m_s": float(np.sqrt(np.mean(np.square(speed)))),
                     "max_yaw_deviation_deg": max_yaw_deviation,
                     "rms_yaw_rate_rad_s": float(np.sqrt(np.mean(np.square(yaw_rates)))),
                     "peak_wheel_torque_nm": float(np.max(np.abs(torques))),
                     "peak_hip_torque_nm": float(peak_hip_torque),
                     "peak_closure_gap_mm": float(peak_closure_gap),
                     "wheel_breakaway_events": len(breakaway_pitch),
                     "mean_abs_pitch_at_breakaway_deg": float(np.mean(breakaway_pitch)) if breakaway_pitch else None,
                     "any_wheel_stuck_fraction": stuck_steps/len(pitches)})
    env.close()
    return {"episodes": episodes, "evaluation_seed_start": seed,
            "initial_pitch_range_deg": [-reset_pitch_deg, reset_pitch_deg],
            "horizon_seconds": 10, "deterministic_actions": True,
            "wheel_friction": wheel_friction, "wheel_torque_cap_nm": env.wheel_torque_cap_nm, "wheel_armature": wheel_armature, "control_delay": control_delay,
            "mean_return": float(np.mean([r["return"] for r in rows])),
            "mean_survival_seconds": float(np.mean([r["survived_seconds"] for r in rows])),
            "horizon_success_rate": float(np.mean([r["reached_time_limit"] for r in rows])),
            "qualified_balance_rate": float(np.mean([r["qualified_balance"] for r in rows])),
            "mean_rms_pitch_deg": float(np.mean([r["rms_pitch_deg"] for r in rows])),
            "mean_max_drift_m": float(np.mean([r["max_drift_m"] for r in rows])),
            "mean_wheel_breakaway_events": float(np.mean([r["wheel_breakaway_events"] for r in rows])),
            "extra_delay_ms": list(env.extra_delay_ms), "wheel_torque_gain": list(env.wheel_torque_gain),
            "wheel_backlash_deg": list(env.wheel_backlash_deg),
            "mean_torque_saturation_fraction": float(np.mean([r["torque_saturation_fraction"] or 0 for r in rows])),
            "max_torque_saturation_fraction": float(np.max([r["torque_saturation_fraction"] or 0 for r in rows])),
            "mean_action_rate_sq": float(np.mean([r["mean_action_rate_sq"] or 0 for r in rows])),
            "mean_abs_hip_target_offset_rad": float(np.mean([r["mean_abs_hip_target_offset_rad"] for r in rows])),
            "max_abs_hip_target_offset_rad": float(np.max([r["max_abs_hip_target_offset_rad"] for r in rows])),
            "end_reasons": {k: sum(r["end_reason"] == k for r in rows) for k in sorted({r["end_reason"] for r in rows})},
            "qualification": "10s horizon, RMS pitch <5deg, maximum horizontal drift <0.3m, heading deviation <15deg; any nonwheel floor contact terminates",
            "trials": rows}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", type=Path)
    p.add_argument("--episodes", type=int, default=20)
    p.add_argument("--watch", action="store_true")
    p.add_argument("--checkpoint", default="best_model.zip")
    p.add_argument("--pitch-range", type=float, default=3)
    p.add_argument("--seed", type=int, default=10000)
    p.add_argument("--output", type=Path, help="Report path relative to run directory, or absolute")
    p.add_argument("--wheel-friction", choices=("none", "measured", "random"), default="none")
    p.add_argument("--wheel-torque-cap", type=float, help="Clip wheel torque like hardware (ground mode 0.8 N*m)")
    p.add_argument("--wheel-armature", type=float, help="Wheel reflected rotor inertia kg*m^2 (measured ~0.0044)")
    p.add_argument("--control-delay", choices=("none", "measured"), default="none")
    p.add_argument("--extra-delay-ms", type=int, nargs=2, default=(0, 0), metavar=("LO", "HI"),
                   help="Per-episode extra motor-side delay range after the MC02 applies the command")
    p.add_argument("--wheel-torque-gain", type=float, nargs=2, default=(1.0, 1.0), metavar=("LO", "HI"))
    p.add_argument("--wheel-backlash-deg", type=float, nargs=2, default=(0.0, 0.0), metavar=("LO", "HI"))
    args = p.parse_args()
    torch.set_num_threads(1)
    model = PPO.load(args.run / args.checkpoint, device="cpu")
    report = evaluate(model, args.run / "model" / "robot.xml", args.run / "policy_spec.json",
                      args.episodes, seed=args.seed, render_mode="human" if args.watch else None,
                      reset_pitch_deg=args.pitch_range, wheel_friction=args.wheel_friction,
                      wheel_torque_cap_nm=args.wheel_torque_cap, wheel_armature=args.wheel_armature,
                      control_delay=args.control_delay, extra_delay_ms=args.extra_delay_ms,
                      wheel_torque_gain=args.wheel_torque_gain, wheel_backlash_deg=args.wheel_backlash_deg)
    target = args.run / (args.output or ("watch-evaluation.json" if args.watch else "evaluation.json"))
    target.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k:v for k,v in report.items() if k != "trials"}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
