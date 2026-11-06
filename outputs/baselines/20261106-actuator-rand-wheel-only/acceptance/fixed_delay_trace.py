import sys, json, numpy as np
sys.path[:0]=["/sessions/compassionate-pensive-shannon/mnt/RL",__import__("os").path.dirname(__file__)]
from wheelleg_rl.env import WheelLegBalanceEnv
from npolicy import NumpyPPO
P="/sessions/compassionate-pensive-shannon/mnt/RL/outputs/wheelleg-ppo/"
run=P+sys.argv[1]; m=NumpyPPO(run+"/"+sys.argv[2])
for spec in sys.argv[3:]:
    fr, dl = spec.split(":")
    env=WheelLegBalanceEnv(model_path=run+"/model/robot.xml", spec_path=run+"/policy_spec.json", wheel_friction=fr,
        wheel_torque_cap_nm=0.8, wheel_armature=0.0044, control_delay="none" if dl=="none" else "measured")
    if dl not in ("none","measured"):
        env.delay_values=np.array([int(dl)]); env.delay_probs=np.array([1.0])
    o,_=env.reset(seed=10000); T=[];A=[];Pp=[]
    while True:
        a=m.predict(o)[0]; o,r,te,tr,i=env.step(a); T.append(i["wheel_torque_nm"]); A.append(a); Pp.append(i["pitch_deg"])
        if te or tr: break
    T=np.array(T[200:]); A=np.array(A[200:]); Pp=np.array(Pp[200:])
    f=np.fft.rfftfreq(len(T),.01); sp=np.abs(np.fft.rfft(T[:,0]-T[:,0].mean()))
    print(sys.argv[2], spec, "tau dom %.1fHz sat %.2f |tau| %.2f da2 %.3f pitch p2p %.2f" % (f[1+sp[1:].argmax()], np.mean(np.abs(T)>=.79), np.abs(T).mean(), np.mean(np.sum(np.diff(A,axis=0)**2,1)), np.ptp(Pp)), flush=True)
