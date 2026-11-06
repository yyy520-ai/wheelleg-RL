import sys, json, numpy as np
RL="/sessions/compassionate-pensive-shannon/mnt/RL"; sys.path.insert(0,RL)
from robot_interface.observation import HeadingTracker, build_observation, load_spec
from robot_link.full_v2 import policy_state
def real_obs(path, spec):
    """Rebuild every RUN observation exactly as the Pi did (source FULL frame -> HeadingTracker -> obs)."""
    frames={}; R=[]; started=False
    for l in open(path):
        d=json.loads(l); k=d.get('kind')
        if k=='full_state' and d.get('full'): frames[d['sample_time_us']]=d
        elif k=='command_sent' and d.get('mode')==2: R.append(d)
    class Fr: pass
    ht=HeadingTracker(); O=[]; raw=[]
    for c in R:
        d=frames[c['reference_sample_us']]; fr=Fr(); fr.sequence=d['sequence']; fr.timestamp_us=d['sample_time_us']
        s=d['full']; st=policy_state(s,fr); O.append(build_observation(ht(st),spec)[0]); raw.append(c['raw_policy_torque_nm'])
    return np.array(O), np.array(raw)
