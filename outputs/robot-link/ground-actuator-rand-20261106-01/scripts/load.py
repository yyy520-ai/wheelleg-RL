import json, numpy as np
def load(path):
    R=[];F=[]
    for l in open(path):
        d=json.loads(l); k=d.get('kind')
        if k=='command_sent' and d.get('mode')==2: R.append(d)
        elif k=='full_state' and d.get('full') and d.get('processing_status')=='accepted': F.append(d)
    t0=R[0]['host_monotonic_us']
    r=dict(t=(np.array([x['host_monotonic_us'] for x in R])-t0)/1e6,
           raw=np.array([x['raw_policy_torque_nm'] or x['wheel_torque_nm'] for x in R]), tau=np.array([x['wheel_torque_nm'] for x in R]),
           ref=np.array([x['reference_sample_us'] for x in R]), infer=np.array([x['infer_ms'] or 0 for x in R]))
    f=dict(t=(np.array([x['host_monotonic_us'] for x in F])-t0)/1e6, mcu=np.array([x['sample_time_us'] for x in F]),
           pitch=np.rad2deg([x['full']['rpy_rad'][1] for x in F]), roll=np.rad2deg([x['full']['rpy_rad'][0] for x in F]),
           yaw=np.rad2deg(np.unwrap([x['full']['rpy_rad'][2] for x in F])),
           gyro=np.array([x['full']['gyro_body_rad_s'] for x in F]), acc=np.array([x['full']['accel_body_m_s2'] for x in F]),
           w=np.array([x['full']['wheel_velocity_rad_s'] for x in F]), prev=np.array([x['full']['previous_wheel_torque_nm'] for x in F]),
           cmdage=np.array([x['full']['wheel_command_age_ms'] for x in F]), flags=np.array([x['full']['flags'] for x in F]),
           hip=np.array([x['full']['hip_position_rad'] for x in F]), imu_age=np.array([x['full']['imu_age_ms'] for x in F]),
           wage=np.array([x['full']['wheel_age_ms'] for x in F]), quat=np.array([x['full']['quaternion_wxyz'] for x in F]))
    return r,f
