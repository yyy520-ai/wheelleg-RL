import sys, numpy as np, torch
sys.path.insert(0, "/sessions/blissful-gallant-darwin/mnt/RL")
from stable_baselines3 import PPO
from wheelleg_rl.env import WheelLegBalanceEnv
from pathlib import Path
torch.set_num_threads(1)
run = Path("/sessions/blissful-gallant-darwin/mnt/RL/outputs/wheelleg-ppo/20261106-friction-armature-delay")
m = PPO.load(run/sys.argv[1], device="cpu")
fr, dl = sys.argv[2], sys.argv[3]
env = WheelLegBalanceEnv(model_path=run/"model"/"robot.xml", spec_path=run/"policy_spec.json", reset_pitch_deg=3,
   wheel_friction=fr, wheel_torque_cap_nm=0.8, wheel_armature=0.0044, control_delay=dl)
for s in (10000, 10001, 10002):
    o,_ = env.reset(seed=s); P=[];T=[];Y=[];D=[]
    while True:
        o,r,te,tr,i = env.step(m.predict(o, deterministic=True)[0])
        P.append(i["pitch_deg"]); T.append(i["wheel_torque_nm"]); Y.append(i["yaw_deg"]); D.append(i["drift_m"])
        if te or tr: break
    P=np.array(P[200:]); T=np.abs(np.array(T)); 
    f=np.fft.rfftfreq(len(P), env.dt); sp=np.abs(np.fft.rfft(P-P.mean()))
    print(sys.argv[1], fr, dl, s, "pitch p2p %.2f mean %.2f dom %.1fHz | sat%% %.0f | yaw end %.1f | drift end %.3f" % (
        P.max()-P.min(), P.mean(), f[1+sp[1:].argmax()], 100*np.mean(T>=0.79), Y[-1], D[-1]))
