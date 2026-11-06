"""Benchmark deployed policy on recorded states; never connects to motors."""
import hashlib
import json
from pathlib import Path
import platform
import subprocess
import time

import numpy as np
import onnxruntime as ort
from robot_interface.observation import build_observation, load_spec
from robot_interface.policy_runtime import PolicyRuntime
from robot_interface.encoder_calibration import motor_to_model_position

ROOT = Path(__file__).resolve().parent


def stats(values):
    a=np.asarray(values)
    return {k:float(v) for k,v in zip(('minimum','median','p95','p99','maximum','mean'),
        [a.min(),np.median(a),np.percentile(a,95),np.percentile(a,99),a.max(),a.mean()])}


def health():
    result={}
    for name, arg in [('temperature','measure_temp'),('throttling','get_throttled')]:
        r=subprocess.run(['vcgencmd',arg],capture_output=True,text=True)
        result[name]=r.stdout.strip()
    return result


def main():
    manifest=json.loads((ROOT/'transfer-manifest.json').read_text())
    for name, expected in manifest.items():
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==expected,name
    before=health()
    spec=load_spec(ROOT/'policy_spec.json')
    started=time.perf_counter()
    runtime=PolicyRuntime(ROOT/'policy.onnx',spec)
    load_ms=(time.perf_counter()-started)*1000
    rows=json.loads((ROOT/'benchmark-vectors.json').read_text())
    obs=[build_observation(row['state'],spec) for row in rows]
    max_error=0.
    for row,x in zip(rows,obs):
        action,_=runtime.infer(x)
        max_error=max(max_error,float(np.max(np.abs(action-np.array(row['expected_action'])))))
        np.testing.assert_allclose(action,row['expected_action'],atol=1e-5,rtol=1e-5)
    # Synthetic encoder readings exercise conversion, never imply physical calibration.
    qref=spec['encoder_calibration']['q_ref_rad']
    signs=[1,-1,1,-1]
    offsets=np.array([.7,-.3,2.,-1.])
    ratios=np.full(4,19.20321)
    motors=[offsets+np.array(signs)*ratios*(np.array(r['state']['hip_position_rad'])-qref) for r in rows]

    def compute(i):
        state=dict(rows[i]['state'])
        state['hip_position_rad']=motor_to_model_position(motors[i],offsets,signs,ratios,qref).tolist()
        return runtime.infer(build_observation(state,spec))

    for i in range(500):
        compute(i%len(rows))
    raw=[]; full=[]
    for i in range(10000):
        j=i%len(rows)
        t=time.perf_counter_ns()
        runtime.session.run([runtime.output.name],{runtime.input.name:obs[j]})
        raw.append((time.perf_counter_ns()-t)/1e6)
        t=time.perf_counter_ns()
        compute(j)
        full.append((time.perf_counter_ns()-t)/1e6)
    print('MICROBENCH',json.dumps({'raw_ms':stats(raw),'compute_ms':stats(full)}),flush=True)
    durations=[]; lateness=[]; intervals=[]; skipped=0; missed=0
    period=.01
    start=time.perf_counter(); deadline=start; last=None
    for i in range(3000):
        remaining=deadline-time.perf_counter()
        if remaining>0: time.sleep(remaining)
        actual=time.perf_counter()
        late=max(0,actual-deadline)
        lateness.append(late*1000)
        if last is not None: intervals.append((actual-last)*1000)
        last=actual
        if late>=period:
            n=int(late/period);skipped+=n;deadline+=n*period
        compute(i%len(rows))
        end=time.perf_counter()
        durations.append((end-actual)*1000)
        if end>deadline+period: missed+=1
        deadline+=period
    elapsed=time.perf_counter()-start
    report={'host':platform.node(),'machine':platform.machine(),'python':platform.python_version(),
      'numpy':np.__version__,'onnxruntime':ort.__version__,'providers':runtime.session.get_providers(),
      'model_sha256':hashlib.sha256((ROOT/'policy.onnx').read_bytes()).hexdigest(),
      'files_verified':len(manifest),'reference_states':len(rows),'max_action_error_vs_windows':max_error,
      'session_load_ms':load_ms,'microbenchmark_iterations':10000,
      'raw_session_ms':stats(raw),'calibration_observation_inference_scaling_ms':stats(full),
      'periodic':{'requested_hz':100,'iterations':3000,'elapsed_seconds':elapsed,
         'measured_start_hz':1000/np.mean(intervals),'start_interval_ms':stats(intervals),
         'wake_lateness_ms':stats(lateness),'compute_ms':stats(durations),
         'skipped_periods':skipped,'finish_deadline_misses':missed},
      'health_before':before,'health_after':health(),'motor_commands_sent':False,
      'hardware_encoder_calibrated':False,
      'scope':'Recorded simulation states; synthetic encoder offsets/signs; no UART, TCP, real sensors, MC02 or motor I/O. Not a hard real-time guarantee.'}
    (ROOT/'pi-benchmark.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__':
    main()
