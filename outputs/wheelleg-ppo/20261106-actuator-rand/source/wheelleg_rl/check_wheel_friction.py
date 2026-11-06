"""Offline check: the simulated wheel friction reproduces the airborne bench test.

Gravity is switched off so the robot floats (like the airborne test); one wheel at a
time gets a 0.2 N*m/s torque ramp until it breaks away, then constant torques for the
running friction. Compares with wheel_friction_20261105.json.
"""
import json

import mujoco
import numpy as np

from .env import WheelLegBalanceEnv
from .wheel_friction import WheelFriction


def run():
    env = WheelLegBalanceEnv(wheel_friction="measured")
    m, d = env.model, env.data
    m.opt.gravity[:] = 0
    fr = env.friction
    out = {}
    for i, name in enumerate(("right", "left")):
        dof = fr.dofs[i]
        for sign, dname in ((1, "pos"), (-1, "neg")):
            env.reset(seed=3 + i)
            d.qvel[:] = 0
            fr.reset(np.random.default_rng(i))
            target = fr.breakaway[i]
            t, torque, broke_at = 0.0, 0.0, None
            while t < 5:
                torque = 0.2 * t
                d.ctrl[:] = 0
                d.ctrl[4 + i] = sign * torque
                fr.apply(d)
                mujoco.mj_step(m, d)
                t += m.opt.timestep
                if abs(d.qvel[dof]) > 0.3:
                    broke_at = torque
                    break
            holds = []
            for tq in (0.12, 0.2, 0.3) if name == "right" else (0.22, 0.3, 0.4):
                for _ in range(1500):
                    d.ctrl[:] = 0
                    d.ctrl[4 + i] = sign * tq
                    fr.apply(d)
                    mujoco.mj_step(m, d)
                speeds = []
                for _ in range(300):
                    d.ctrl[:] = 0
                    d.ctrl[4 + i] = sign * tq
                    fr.apply(d)
                    mujoco.mj_step(m, d)
                    speeds.append(abs(d.qvel[dof]))
                holds.append((tq, float(np.mean(speeds))))
            c, v = fr.coulomb[i, 0 if sign > 0 else 1], fr.viscous[i, 0 if sign > 0 else 1]
            expected = [(tq, (tq - c) / v) for tq, _ in holds]
            out[f"{name}_{dname}"] = {"drawn_breakaway_nm": round(float(target), 4),
                                      "sim_breakaway_nm": None if broke_at is None else round(broke_at, 4),
                                      "hold_torque_speed": [(tq, round(s, 2)) for tq, s in holds],
                                      "expected_speed_from_fit": [(tq, round(s, 2)) for tq, s in expected]}
            assert broke_at is not None and abs(broke_at - target) < 0.03, out[f"{name}_{dname}"]
    print(json.dumps(out, indent=1))
    # Stuck wheel must hold below breakaway: apply 70% of breakaway for 1 s.
    env.reset(seed=1)
    d.qvel[:] = 0
    fr.reset(np.random.default_rng(5))
    tq = 0.7 * fr.breakaway[0]
    peak = 0.0
    for _ in range(1000):
        d.ctrl[:] = 0
        d.ctrl[4] = tq
        fr.apply(d)
        mujoco.mj_step(m, d)
        peak = max(peak, abs(d.qvel[fr.dofs[0]]))
    print(f"stuck hold: {tq:.3f} N*m (70% of breakaway) -> peak wheel speed {peak:.4f} rad/s")
    assert peak < 0.1 and fr.stuck[0]
    print("PASS wheel friction check")


if __name__ == "__main__":
    run()
