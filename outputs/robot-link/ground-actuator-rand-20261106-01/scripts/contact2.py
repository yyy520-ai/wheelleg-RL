import sys, json; sys.path[:0]=["/tmp/work","/sessions/compassionate-pensive-shannon/mnt/RL"]
import numpy as np, mujoco, npolicy
from wheelleg_rl.env import WheelLegBalanceEnv
RL="/sessions/compassionate-pensive-shannon/mnt/RL"; run=RL+"/outputs/wheelleg-ppo/20261106-actuator-rand"
m=npolicy.NumpyPPO(run+"/best_model.zip")
def welch_tf(x,y,fs=100,n=256):
    win=np.hanning(n); Sxx=0;Sxy=0
    for s in range(0,len(x)-n,n//2):
        Xf=np.fft.rfft((x[s:s+n]-x[s:s+n].mean())*win); Y=np.fft.rfft((y[s:s+n]-y[s:s+n].mean())*win)
        Sxx=Sxx+np.abs(Xf)**2; Sxy=Sxy+np.conj(Xf)*Y
    f=np.fft.rfftfreq(n,1/fs); return f, Sxy/Sxx
for spec in sys.argv[1:]:
    c=json.loads(spec)
    for A,secs in ((0.3,15),(0.0,10)):
        env=WheelLegBalanceEnv(model_path=c.get("xml",run+"/model/robot.xml"), spec_path=run+"/policy_spec.json", wheel_friction="measured", wheel_torque_cap_nm=0.8, wheel_armature=0.0044, control_delay="measured", episode_seconds=secs)
        g=[mujoco.mj_name2id(env.model,mujoco.mjtObj.mjOBJ_GEOM,n) for n in ("wheel_1_contact","wheel_2_contact","ground")]
        if "solref" in c: env.model.geom_solref[g,0]=c["solref"]
        if "mu" in c: env.model.geom_friction[g,0]=c["mu"]
        o,_=env.reset(seed=10000); rng=np.random.default_rng(0); rec=[]
        while True:
            a,_=m.predict(o); d=A/2.8*rng.standard_normal()*np.array([1,-1])
            o,r,te,tr,i=env.step(np.clip(a+d,-1,1))
            rec.append([np.deg2rad(i['pitch_deg']), (i['wheel_velocity_rad_s'][0]-i['wheel_velocity_rad_s'][1])/2, max(abs(x) for x in i['wheel_torque_nm'])])
            if te or tr: break
        X=np.array(rec)[200:]
        if A>0:
            pr=np.gradient(X[:,0],0.01); fr,H=welch_tf(pr,X[:,1])
            tf=" ".join("%.0fHz:%.2f@%+.0f"%(fr[j],abs(H[j]),np.rad2deg(np.angle(H[j]))) for j in [np.argmin(abs(fr-q)) for q in (2,5,8,10,14)])
        else:
            P=np.rad2deg(X[:,0]); fq=np.fft.rfftfreq(len(P),.01); sp=np.abs(np.fft.rfft(P-P.mean()))
            print(spec, i['reason'], "TF wheel/pitchrate:",tf, "| closed loop: p2p %.2f dom %.1fHz sat %.0f%%"%(np.percentile(P,95)-np.percentile(P,5), fq[1+sp[1:].argmax()], 100*np.mean(X[:,2]>=.79)), flush=True)
