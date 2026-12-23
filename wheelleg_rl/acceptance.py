"""Grade independent simulation trials; never equate simulation with hardware approval."""
import math


def assess(reports, checkpoint_sha256, expected_scenarios, *, baseline_preserved=None):
    dance = (isinstance(expected_scenarios, dict) and any(
        (options or {}).get('leg_motion', {}).get('amplitude_m', 0.) >= .005
        for options in expected_scenarios.values()))
    visible = (isinstance(expected_scenarios,dict) and any(
        (options or {}).get('leg_motion',{}).get('amplitude_m',0.)>.005
        for options in expected_scenarios.values()))
    baseline_preserved = not dance if baseline_preserved is None else bool(baseline_preserved)
    limits={'episodes':16.,'horizon_seconds':30.,'mean_survival_seconds':30.,
            'horizon_success_rate':1.,'qualified_balance_rate':1.,
            'p95_max_drift_m':.1,'max_drift_m':.1,'p95_max_heading_error_deg':15.,
            'mean_rms_tracking_speed_error_m_s':.03,'max_abs_wheel_speed_rad_s':20.,
            'worst_final_5s_position_error_m':.05,'worst_final_5s_speed_rms_m_s':.03}
    minimums={'episodes','horizon_seconds','mean_survival_seconds',
              'horizon_success_rate','qualified_balance_rate'}
    checks={}
    for name in expected_scenarios:
        report=reports.get(name,{})
        failed=[]
        for metric,limit in limits.items():
            value=report.get(metric)
            if (not isinstance(value,(int,float)) or not math.isfinite(value) or
                    (value < limit if metric in minimums else value > limit)):
                failed.append(metric)
        if name.startswith('response_'):
            for metric,limit in (('start_success_rate',1.),('stop_success_rate',1.),
                                 ('p95_start_latency_s',.4),('p95_stop_latency_s',.6)):
                value=report.get(metric)
                if (not isinstance(value,(int,float)) or not math.isfinite(value) or
                        (value < limit if metric.endswith('success_rate') else value > limit)):
                    failed.append(metric)
            eligibility=report.get('start_eligibility_rate')
            if not isinstance(eligibility,(int,float)) or not math.isfinite(eligibility) or eligibility < .8:
                failed.append('start_eligibility_rate')
            for kind in ('start','stop'):
                if report.get(kind+'_events',0) < 2*report.get('episodes',16):
                    failed.append(kind+'_events')
        if name.startswith('motion_'):
            amplitude_min, amplitude_max = (.8, 1.2) if dance else (.65, 1.35)
            for metric,lo,hi in (('worst_motion_length_rmse_m',0.,.0015),
                                  ('worst_motion_roll_rmse_deg',0.,1.5),
                                  ('min_motion_amplitude_ratio',amplitude_min,amplitude_max),
                                  ('max_motion_amplitude_ratio',amplitude_min,amplitude_max),
                                  ('min_motion_both_wheels_contact_fraction',.95,1.)):
                value=report.get(metric)
                if not isinstance(value,(int,float)) or not math.isfinite(value) or not lo <= value <= hi:
                    failed.append(metric)
            if report.get('motion_episodes',0) != report.get('episodes'):
                failed.append('motion_episodes')
            if visible and name in ('motion_heave','motion_sway','motion_heave_range','motion_sway_range'):
                metric = ('min_motion_body_height_amplitude_ratio' if 'heave' in name else
                          'min_motion_body_roll_amplitude_ratio')
                value=report.get(metric)
                if not isinstance(value,(float,int)) or not math.isfinite(value) or not .8 <= value <= 1.2:
                    failed.append(metric)
            if dance:
                for metric, maximum in (('max_peak_hip_torque_nm',3.5+1e-6),
                        ('max_hip_torque_saturation_fraction',.02),
                        ('max_abs_hip_position_offset_rad',.45), ('max_peak_closure_gap_mm',.5)):
                    value = report.get(metric)
                    if not isinstance(value,(int,float)) or not math.isfinite(value) or not 0 <= value <= maximum:
                        failed.append(metric)
        checks[name]={'passed':not failed,'failed_metrics':failed}
    stand=checks.get('stand',{}).get('passed',False)
    drive=bool(checks) and stand and baseline_preserved and all(row['passed'] for row in checks.values())
    motion_ready = bool(stand and any(n.startswith('motion_') for n in checks) and
                        all(r['passed'] for n,r in checks.items() if n.startswith('motion_')))
    return {'schema':'wheelleg_sim_acceptance_v1','checkpoint_sha256':checkpoint_sha256,
            'grade':'driving_sim_candidate' if drive else 'standing_sim_candidate' if stand else 'not_qualified',
            'hardware_tested':False,'thresholds':limits,'scenarios':checks,
            'motion_ready':motion_ready, 'dance_ready':bool(dance and motion_ready and baseline_preserved),
            'visible_motion_ready':bool(visible and motion_ready and baseline_preserved),
            'baseline_preservation_passed':bool(baseline_preserved),
            'motion_thresholds':{'length_rmse_m':.0015,'roll_rmse_deg':1.5,'amplitude_ratio':[.8,1.2] if dance else [.65,1.35],
                                 'both_wheels_contact_fraction':.95},
            'dance_load_thresholds':({'hip_torque_saturation_fraction':.02,
                'hip_position_offset_rad':.45,'closure_gap_mm':.5} if dance else None),
            'response_thresholds':{'start_success_rate':1.,'stop_success_rate':1.,
                'p95_start_latency_s':.4,'p95_stop_latency_s':.6,'events_per_episode':2,
                'sustained_dwell_s':.1,'start_eligibility_rate':.8,
                'response_schema':'body_response_v2'},
            'scope':'Independent simulation only; encoder odometry cannot guarantee zero physical drift'}
