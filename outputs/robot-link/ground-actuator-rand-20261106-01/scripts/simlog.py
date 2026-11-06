"""Run a policy in sim and log the same quantities as the hardware log (MCU-applied torque with apply times)."""
import sys, json, numpy as np
sys.path[:0]=["/sessions/compassionate-pensive-shannon/mnt/RL","/tmp/work"]
from wheelleg_rl.env import WheelLegBalanceEnv
from npolicy import NumpyPPO
def run(ckpt="20261106-actuator-rand/best_model.zip", seed=10000, seconds=10, fixed_delay=None, **kw):
    P="/sessions/compassionate-pensive-shannon/mnt/RL/outputs/wheelleg-ppo/"; run=P+ckpt.split('/')[0]
    m=NumpyPPO(P+ckpt)
    args=dict(wheel_friction="measured", wheel_torque_cap_nm=0.8, wheel_armature=0.0044, control_delay="measured", episode_seconds=seconds); args.update(kw)
    env=WheelLegBalanceEnv(model_path=run+"/model/robot.xml", spec_path=run+"/policy_spec.json", **args)
    if fixed_delay is not None: env.delay_values=np.array([fixed_delay]); env.delay_probs=np.array([1.0])
    applied=[]  # (mcu apply time ms, torque)
    orig=env._advance
    def adv(now):
        before=len(env.pending)
        for at,tq in list(env.pending):
            if at<=now+1e-9: applied.append((at,np.array(tq)))
        orig(now)
    env._advance=adv
    o,_=env.reset(seed=seed); out=dict(t=[],pitch=[],gy=[],w=[],prev=[],tau=[],age=[],hip=[])
    while True:
        a=m.predict(o)[0]; o,r,te,tr,i=env.step(a)
        t=env.steps*10
        last=max([x for x in applied if x[0]<=t+1e-9], key=lambda x:x[0], default=(0,None))
        out['t'].append(t/1000); out['pitch'].append(i['pitch_deg']); out['w'].append(i['wheel_velocity_rad_s'])
        out['prev'].append(env.previous_torque.copy()); out['tau'].append(i['wheel_torque_nm']); out['age'].append(t-last[0])
        out['gy'].append(o[4]/0.25)
        if te or tr: break
    return {k:np.array(v) for k,v in out.items()}, i['reason']
