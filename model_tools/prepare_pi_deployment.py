"""Prepare versioned Pi deployment and Windows reference vectors."""
import hashlib
import json
from pathlib import Path
import shutil
import sys
import zipfile

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from wheelleg_rl.env import WheelLegBalanceEnv
from robot_interface.observation import load_spec,state_from_mujoco
from robot_interface.policy_runtime import PolicyRuntime

RUN=ROOT/'outputs/wheelleg-ppo/20261101-calibrated-pd-wheels'
OUT=ROOT/'outputs/pi-deployment-20261101'
OUT.mkdir(exist_ok=True)
package=OUT/'policy-20261101'
shutil.copytree(RUN/'deployment',package,ignore=shutil.ignore_patterns('__pycache__'),dirs_exist_ok=True)
shutil.copy2(ROOT/'model_tools/benchmark_pi_policy.py',package/'benchmark_pi_policy.py')
runtime=PolicyRuntime(package/'policy.onnx',load_spec(package/'policy_spec.json'))
env=WheelLegBalanceEnv(model_path=RUN/'model/robot.xml',spec_path=RUN/'policy_spec.json')
rows=[]
for seed in range(4):
    obs,_=env.reset(seed=711010+seed)
    for i in range(100):
        state=state_from_mujoco(env.model,env.data,env.previous_torque,i)
        action,_=runtime.infer(obs[None,:])
        if i%2==0: rows.append({'state':state,'expected_action':action.tolist()})
        obs,_,term,trunc,_=env.step(action[0])
        if term or trunc:break
env.close()
(package/'benchmark-vectors.json').write_text(json.dumps(rows,default=float),encoding='utf-8')
files={str(p.relative_to(package)).replace('\\','/'):hashlib.sha256(p.read_bytes()).hexdigest()
       for p in package.rglob('*') if p.is_file() and p.name!='transfer-manifest.json' and '__pycache__' not in p.parts}
(package/'transfer-manifest.json').write_text(json.dumps(files,indent=2),encoding='utf-8')
with zipfile.ZipFile(OUT/'policy-20261101.zip','w',zipfile.ZIP_DEFLATED) as z:
    for p in package.rglob('*'):
        if p.is_file():z.write(p,str(p.relative_to(package)))
print(OUT/'policy-20261101.zip')
print('Reference states:',len(rows))
