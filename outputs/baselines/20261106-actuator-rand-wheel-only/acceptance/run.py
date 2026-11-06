"""Acceptance for 20261106-actuator-rand. Usage: run.py MODEL COND [episodes]. Runs without torch (npolicy.py)."""
import json, sys, types
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent; RL = HERE.parents[3]
sys.path[:0] = [str(RL), str(HERE)]
if "torch" not in sys.modules:
    try: import torch
    except ImportError:
        sys.modules["torch"] = types.ModuleType("torch"); sb = types.ModuleType("stable_baselines3"); sb.PPO = None
        sys.modules["stable_baselines3"] = sb
from wheelleg_rl.evaluate import evaluate
from npolicy import NumpyPPO
P = RL/"outputs"/"wheelleg-ppo"
models = {"new-best": P/"20261106-actuator-rand"/"best_model.zip", "new-final": P/"20261106-actuator-rand"/"final_model.zip",
          "v4-best": P/"20261106-heading-v4"/"best_model.zip"}
base = dict(wheel_friction="measured", wheel_armature=0.0044, control_delay="measured")
conds = {
 "nominal": {}, "fric-random": dict(wheel_friction="random"), "no-friction": dict(wheel_friction="none"),
 "no-delay": dict(control_delay="none"), "armature-only": dict(wheel_friction="none", control_delay="none"),
 "pitch6": dict(reset_pitch_deg=6),
 "train-range": dict(extra_delay_ms=(0, 15), wheel_torque_gain=(0.8, 1.25), wheel_backlash_deg=(0, 1.5)),
 "+10ms": dict(extra_delay_ms=(10, 10)), "+15ms": dict(extra_delay_ms=(15, 15)),
 "+8ms-gain1.25": dict(extra_delay_ms=(8, 8), wheel_torque_gain=(1.25, 1.25)),
 "worst": dict(extra_delay_ms=(15, 15), wheel_torque_gain=(1.25, 1.25), wheel_backlash_deg=(1.5, 1.5)),
 "no-friction+15ms": dict(wheel_friction="none", extra_delay_ms=(15, 15)),
 "+20ms": dict(extra_delay_ms=(20, 20)), "+25ms": dict(extra_delay_ms=(25, 25)),
 "+15ms-gain0.8": dict(extra_delay_ms=(15, 15), wheel_torque_gain=(0.8, 0.8)),
}
m, c = sys.argv[1], sys.argv[2]; eps = int(sys.argv[3]) if len(sys.argv) > 3 else 30
kw = {**base, "reset_pitch_deg": 3, **conds[c]}
run = models[m].parent
r = evaluate(NumpyPPO(models[m]), run/"model"/"robot.xml", run/"policy_spec.json", eps, seed=10000,
             wheel_torque_cap_nm=0.8, heading_penalty=1.0, drift_penalty=1.0, action_rate_penalty=2.0, **kw)
t = r["trials"]
s = dict(model=m, cond=c, episodes=eps, survive=r["horizon_success_rate"], qual=r["qualified_balance_rate"],
         rms_pitch=r["mean_rms_pitch_deg"], max_pitch=max(x["max_abs_pitch_deg"] for x in t),
         drift_mean=r["mean_max_drift_m"], drift_max=max(x["max_drift_m"] for x in t),
         yaw_mean=float(np.mean([x["max_yaw_deviation_deg"] for x in t])), yaw_max=max(x["max_yaw_deviation_deg"] for x in t),
         sat_mean=r["mean_torque_saturation_fraction"], sat_max=r["max_torque_saturation_fraction"],
         action_rate=r["mean_action_rate_sq"], peak_tq=max(x["peak_wheel_torque_nm"] for x in t), ends=r["end_reasons"])
(HERE/"raw"/f"{m}__{c}.json").write_text(json.dumps({"summary": s, "report": r}, ensure_ascii=False, indent=1))
print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in s.items()}, ensure_ascii=False), flush=True)
