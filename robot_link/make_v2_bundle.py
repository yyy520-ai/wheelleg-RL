"""Package v2 monitoring, gated policy RUN and the explicit fixed wheel probe."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile


def main():
    folder=Path(__file__).resolve().parent
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=folder.parent/'outputs/upper-run-20261102.zip')
    output=parser.parse_args().output
    output.parent.mkdir(parents=True,exist_ok=True)
    names=['__init__.py','protocol.py','transport.py','protocol_v2.py','upper_v2.py','check_v2.py',
           'full_v2.py','wheel_probe.py','check_full_v2.py','check_run_v2.py','check_wheel_probe.py','v2-full-state-vectors.json',
           'v2-firmware-vectors.json','UPPER_V2.md','UPPER_LOWER_TIMING_HANDOFF.md','PROTOCOL_V2_HANDOFF.md',
           'GROUND_TEST_RUNBOOK.md','POLICY_COMM_TEST_20261102.md']
    manifest={'modes':['monitor','shadow','TEST_ONLY','explicit_STOP','gated_RUN','explicit_wheel_probe'],
              'RUN_supported':True,'RUN_profile':5,'RUN_baud':460800,'RUN_auto_start':False,
              'wheel_probe':{'source':'wheel_probe','trained_policy':False,'auto_start':False,
                             'profile':5,'baud':460800,'default_wheel':'both',
                             'wheel_choices':['right','left','both'],
                             'default_peak_torque_nm':.4,'max_peak_torque_nm':.8,
                             'ramp_rate_nm_s':.4,'default_ramp_seconds':1.,'max_ramp_seconds':2.,
                             'hold_seconds':.3,'speed_stop_rad_s':2.,'max_service_seconds':5.},
              'files':{}}
    with zipfile.ZipFile(output,'w',zipfile.ZIP_DEFLATED) as z:
        for name in names:
            data=(folder/name).read_bytes();member='robot_link/'+name
            manifest['files'][member]=hashlib.sha256(data).hexdigest();z.writestr(member,data)
        data=(folder.parent/'MOTOR_DIRECTIONS.md').read_bytes()
        manifest['files']['MOTOR_DIRECTIONS.md']=hashlib.sha256(data).hexdigest()
        z.writestr('MOTOR_DIRECTIONS.md',data)
        for name in ('__init__.py','observation.py','policy_runtime.py'):
            member='robot_interface/'+name;data=(folder.parent/member).read_bytes()
            manifest['files'][member]=hashlib.sha256(data).hexdigest();z.writestr(member,data)
        z.writestr('manifest.json',json.dumps(manifest,indent=2))
    print(output)


if __name__=='__main__':main()
