import json, sys, itertools
from pathlib import Path
import numpy as np, torch
sys.path.insert(0, "/sessions/blissful-gallant-darwin/mnt/RL")
from stable_baselines3 import PPO
from wheelleg_rl.evaluate import evaluate
torch.set_num_threads(1)
R = Path("/sessions/blissful-gallant-darwin/mnt/RL/outputs/wheelleg-ppo")
runs = {"new-best": ("20261106-friction-armature-delay","best_model.zip"),
        "new-final": ("20261106-friction-armature-delay","final_model.zip"),
        "deployed": ("20261102-body-gyro-v3","best_model.zip")}
conds = {
 "全开(摩擦+惯量+延迟)": dict(wheel_friction="measured", wheel_armature=0.0044, control_delay="measured"),
 "摩擦随机±25%+惯量+延迟": dict(wheel_friction="random", wheel_armature=0.0044, control_delay="measured"),
 "惯量+延迟,无摩擦": dict(wheel_friction="none", wheel_armature=0.0044, control_delay="measured"),
 "摩擦+惯量,无延迟": dict(wheel_friction="measured", wheel_armature=0.0044, control_delay="none"),
 "仅惯量": dict(wheel_friction="none", wheel_armature=0.0044, control_delay="none"),
 "全关(原始仿真)": dict(wheel_friction="none", wheel_armature=None, control_delay="none"),
 "全开,初始俯仰±6°": dict(wheel_friction="measured", wheel_armature=0.0044, control_delay="measured", reset_pitch_deg=6),
}
which = sys.argv[1]; names = sys.argv[2].split("|") if len(sys.argv)>2 else list(conds)
d, ck = runs[which]; run = R/d
model = PPO.load(run/ck, device="cpu")
out = {}
for n in names:
    kw = dict(conds[n]); kw.setdefault("reset_pitch_deg", 3)
    rep = evaluate(model, run/"model"/"robot.xml", run/"policy_spec.json", 30, seed=10000, wheel_torque_cap_nm=0.8, **kw)
    t = rep["trials"]
    s = dict(survive=rep["horizon_success_rate"], qual=rep["qualified_balance_rate"],
             rms_pitch=rep["mean_rms_pitch_deg"], maxpitch=max(x["max_abs_pitch_deg"] for x in t),
             drift=rep["mean_max_drift_m"], drift_max=max(x["max_drift_m"] for x in t),
             yaw_mean=float(np.mean([x["max_yaw_deviation_deg"] for x in t])), yaw_max=max(x["max_yaw_deviation_deg"] for x in t),
             yaw_fail=sum(x["max_yaw_deviation_deg"]>=15 for x in t), drift_fail=sum(x["max_drift_m"]>=.3 for x in t),
             surv_s=rep["mean_survival_seconds"], ends=rep["end_reasons"], peak_tq=max(x["peak_wheel_torque_nm"] for x in t))
    out[n] = s; print(which, n, json.dumps(s, ensure_ascii=False), flush=True)
    (run/"acceptance").mkdir(exist_ok=True)
Path(f"/tmp/acc/{which}-{abs(hash(tuple(names)))%1000}.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
