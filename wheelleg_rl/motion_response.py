"""Measure sustained body motion at the control rate, including missed commands."""
import numpy as np


IDLE_SECONDS = .2


def idle_speed_ratio(samples):
    """A ratio at most one meets both pre-start speed limits."""
    return max(float(np.sqrt(np.mean(samples**2)))/.015, abs(float(np.mean(samples)))/.01)


def response_events(raw, filtered, body_speed, yaw, dt):
    """Latency includes a 100 ms dwell. Eligible misses cost two seconds.

    Starts without a settled precondition are reported separately from latency.
    Settling uses 200 ms RMS and mean speed, rather than one noisy peak. A body
    already moving above the start threshold cannot earn instantaneous response.
    """
    raw, filtered, speed, yaw = map(np.asarray, (raw, filtered, body_speed, yaw))
    active = np.abs(raw) >= .02
    dwell, idle = max(1, round(.1/dt)), max(1, round(IDLE_SECONDS/dt))
    events = []
    for index in np.flatnonzero(active[1:] != active[:-1])+1:
        kind = 'start' if active[index] else 'stop'
        transitions = np.flatnonzero(active[index+1:] != active[index])
        end = index+1+transitions[0] if len(transitions) else len(raw)
        if np.max(np.abs(yaw[max(0,index-idle):end]), initial=0.) > .05:
            continue  # Straight-line response has a separate test from turning.
        prior = speed[max(0,index-idle):index]
        stationary = index >= idle and idle_speed_ratio(prior) <= 1.
        exclusion = None
        if kind == 'start':
            target = float(np.max(np.abs(raw[index:end])))
            threshold = min(.02, .5*target)
            good = np.sign(raw[index])*speed >= threshold
            already_moving = np.sign(raw[index])*speed[index-1] >= threshold
            eligible = stationary and not already_moving
            exclusion = ('not_settled' if not stationary else
                         'already_moving' if already_moving else None)
        else:
            good = (np.abs(speed) <= .01) & (np.abs(filtered) <= .001)
            eligible = True
        latency = None
        if eligible:
            for last in range(index+dwell-1, min(end, index+round(2./dt))):
                if good[last-dwell+1:last+1].all():
                    latency = (last-index+1)*dt
                    break
        events.append({'kind':kind, 'at_s':float(index*dt),
                       'eligible':bool(eligible), 'exclusion':exclusion,
                       'success':(latency is not None) if eligible else None, 'latency_s':latency,
                       'penalized_latency_s':(latency if latency is not None else 2.) if eligible else None,
                       'idle_before_start':bool(stationary) if kind == 'start' else None})
    return events


def response_summary(events):
    result = {'response_schema':'body_response_v2'}
    for kind in ('start', 'stop'):
        subset = [e for e in events if e['kind'] == kind]
        eligible = [e for e in subset if e.get('eligible',True)]
        result[kind+'_events'] = len(subset)
        result['eligible_'+kind+'_events'] = len(eligible)
        result[kind+'_eligibility_rate'] = len(eligible)/len(subset) if subset else None
        result[kind+'_response_rate'] = (sum(e['success'] is True for e in eligible)/len(subset)
                                         if subset else None)
        result[kind+'_success_rate'] = (float(np.mean([e['success'] for e in eligible]))
                                        if eligible else None)
        result['p95_'+kind+'_latency_s'] = (float(np.percentile(
            [e['penalized_latency_s'] for e in eligible],95)) if eligible else None)
    result['unsettled_start_events'] = sum(e.get('exclusion')=='not_settled' for e in events)
    result['already_moving_start_events'] = sum(e.get('exclusion')=='already_moving' for e in events)
    return result


def response_guard(reports, baseline, *, check_starts=False):
    """Keep paired baseline survival, stand and stop quality before faster starts."""
    failures = []
    for name, report in reports.items():
        old = baseline[name]
        if report['horizon_success_rate'] < old['horizon_success_rate']:
            failures.append(name+':survival')
        if name == 'stand' and report['qualified_balance_rate'] < old['qualified_balance_rate']:
            failures.append(name+':standing_qualification')
        if name == 'stand' and 'mean_rms_tracking_speed_error_m_s' in old:
            if report['mean_rms_tracking_speed_error_m_s'] > max(.015,old['mean_rms_tracking_speed_error_m_s']+.001):
                failures.append(name+':standing_speed_rms')
        if name.startswith('response_'):
            if check_starts:
                for metric in ('start_eligibility_rate','start_response_rate','start_success_rate'):
                    if (report[metric] or 0.) < min(.8 if metric != 'start_success_rate' else 1.,
                                                  old[metric] or 0.):
                        failures.append(name+':'+metric)
                if (report['p95_start_latency_s'] or 2.) > max(.4,(old['p95_start_latency_s'] or 2.)+.03):
                    failures.append(name+':p95_start_latency_s')
            for kind in ('start','stop'):
                if report[kind+'_events'] < old[kind+'_events']:
                    failures.append(name+':'+kind+'_events')
            if (report['stop_success_rate'] or 0.) < (old['stop_success_rate'] or 0.):
                failures.append(name+':stop_success_rate')
            if (report['p95_stop_latency_s'] or 2.) > max(.6,(old['p95_stop_latency_s'] or 2.)+.05):
                failures.append(name+':p95_stop_latency_s')
        if name in ('stand','forward_stop','reverse_stop') or name.startswith('response_'):
            for metric, floor, allowance in (
                    ('p95_max_drift_m', .05, .01),
                    ('worst_final_5s_position_error_m', .05, .005),
                    ('worst_final_5s_speed_rms_m_s', .03, .002)):
                if report[metric] > max(floor,old[metric]+allowance):
                    failures.append(name+':'+metric)
    return failures


def response_score(reports):
    rows = [r for n,r in reports.items() if n.startswith('response_')]
    # Two pulses and two stops per episode; early exits cannot reduce the denominator.
    coverage = min(min(r['start_events'],r['stop_events'])/(2*r['episodes']) for r in rows)
    # Exclusions remain in the denominator, so drifting before each command
    # cannot win selection by leaving only one fast, eligible event.
    success = min((r.get(kind+'_response_rate',r.get(kind+'_success_rate')) or 0.)
                  for r in rows for kind in ('start','stop'))
    start = max(r['p95_start_latency_s'] or 2. for r in rows)
    stop = max(r['p95_stop_latency_s'] or 2. for r in rows)
    return (min(1.,coverage), success, -start, -stop)


def dance_preservation_guard(reports, baseline):
    """Larger leg motion must retain paired stand/parking and stopping quality."""
    failures = []
    for name, report in reports.items():
        if name not in ('stand', 'forward_stop', 'reverse_stop') and not name.startswith('response_'):
            continue
        old = baseline[name]
        limit = max(.02, old['worst_final_5s_position_error_m']*1.1+.002)
        if report['worst_final_5s_position_error_m'] > limit:
            failures.append(name+':dance_parking_regression')
        if name != 'stand':
            stop, previous = report.get('p95_stop_latency_s'), old.get('p95_stop_latency_s')
            if stop is None or (previous is not None and stop > max(.6, previous+.05)):
                failures.append(name+':dance_stop_regression')
    return failures
