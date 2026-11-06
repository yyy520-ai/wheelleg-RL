"""Summarise a friction-test log: breakaway torque and running resistance per wheel/direction.

Usage: python -m robot_link.analyze_friction logs/friction-01.jsonl [--plot]
Writes <log>-summary.json (and <log>-plot.png with --plot) next to the log.
"""
import argparse
import json
import math
import statistics
from pathlib import Path

DIRECTIONS = {1: 'pos', -1: 'neg'}


def load(path):
    events, end = [], None
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        record = json.loads(line)
        if record['kind'] == 'friction_event':
            events.append(record)
        elif record['kind'] == 'end':
            end = record
    return events, end


def fit_line(points):
    """Least squares torque = coulomb + viscous*speed; None with fewer than two speeds."""
    if len({round(w, 3) for w, _ in points}) < 2:
        return None
    n = len(points)
    mw = sum(w for w, _ in points) / n
    mt = sum(t for _, t in points) / n
    sww = sum((w - mw) ** 2 for w, _ in points)
    slope = sum((w - mw) * (t - mt) for w, t in points) / sww
    return {'coulomb_nm': mt - slope * mw, 'viscous_nm_per_rad_s': slope}


def summarise(events):
    result = {}
    for wheel in ('right', 'left'):
        for d, label in DIRECTIONS.items():
            mine = [e for e in events if e['wheel'] == wheel and e.get('direction') == d]
            if not mine:
                continue
            breaks = [e for e in mine if e['event'] == 'breakaway']
            holds = [e for e in mine if e['event'] == 'speed_hold']
            entry = {'no_breakaway_trials': sum(e['event'] == 'no_breakaway' for e in mine),
                     'settle_timeouts': sum(e['event'] == 'settle_timeout' for e in mine)}
            if breaks:
                taus = [e['torque_nm'] for e in breaks]
                entry['breakaway'] = {'n': len(taus), 'median_nm': statistics.median(taus),
                                      'mean_nm': statistics.fmean(taus), 'min_nm': min(taus),
                                      'max_nm': max(taus), 'std_nm': statistics.pstdev(taus),
                                      'trials': [{'angle_deg': math.degrees(e['angle_rad']),
                                                  'torque_nm': e['torque_nm']} for e in breaks]}
            if holds:
                rows = [{'target_rad_s': abs(e['target_rad_s']), 'speed_rad_s': e['mean_speed_rad_s'],
                         'speed_std_rad_s': e['speed_std_rad_s'], 'torque_nm': e['mean_torque_nm'],
                         'torque_std_nm': e['torque_std_nm'],
                         # Stick-slip shows up as speed ripple comparable to the mean.
                         'smooth': e['mean_speed_rad_s'] > 0 and e['speed_std_rad_s'] < .3 * e['mean_speed_rad_s']}
                        for e in holds]
                entry['speed_holds'] = rows
                entry['fit'] = fit_line([(r['speed_rad_s'], r['torque_nm']) for r in rows if r['smooth']])
            if 'breakaway' in entry and entry.get('fit'):
                entry['static_over_coulomb'] = entry['breakaway']['median_nm'] / entry['fit']['coulomb_nm'] \
                    if entry['fit']['coulomb_nm'] > 0 else None
            result[f'{wheel}_{label}'] = entry
    return result


def mujoco_hint(summary):
    """Per-wheel averages over both directions, in the units MuJoCo joint attributes use."""
    hint = {}
    for wheel in ('right', 'left'):
        fits = [summary[k]['fit'] for k in (f'{wheel}_pos', f'{wheel}_neg') if summary.get(k, {}).get('fit')]
        breaks = [summary[k]['breakaway']['median_nm'] for k in (f'{wheel}_pos', f'{wheel}_neg')
                  if 'breakaway' in summary.get(k, {})]
        if fits or breaks:
            hint[wheel] = {
                'frictionloss_nm': statistics.fmean(f['coulomb_nm'] for f in fits) if fits else None,
                'damping_nm_per_rad_s': statistics.fmean(f['viscous_nm_per_rad_s'] for f in fits) if fits else None,
                'breakaway_nm': statistics.fmean(breaks) if breaks else None}
    return hint


def print_table(summary, hint):
    for key, e in summary.items():
        print(f'\n== {key} ==')
        b = e.get('breakaway')
        if b:
            print(f"  breakaway  n={b['n']}  median {b['median_nm']:.3f}  mean {b['mean_nm']:.3f}  "
                  f"min {b['min_nm']:.3f}  max {b['max_nm']:.3f}  std {b['std_nm']:.3f} N·m")
            print('    angle(deg)/torque: ' + '  '.join(f"{t['angle_deg']:.0f}/{t['torque_nm']:.3f}" for t in b['trials']))
        if e['no_breakaway_trials']:
            print(f"  no breakaway before peak: {e['no_breakaway_trials']} trials")
        for r in e.get('speed_holds', []):
            print(f"  hold {r['target_rad_s']:5.2f} rad/s -> speed {r['speed_rad_s']:6.3f} ±{r['speed_std_rad_s']:.3f}  "
                  f"torque {r['torque_nm']:.3f} ±{r['torque_std_nm']:.3f} N·m{'' if r['smooth'] else '  (stick-slip)'}")
        f = e.get('fit')
        if f:
            print(f"  fit  torque = {f['coulomb_nm']:.3f} + {f['viscous_nm_per_rad_s']:.4f}*speed")
        if e.get('static_over_coulomb'):
            print(f"  breakaway / coulomb = {e['static_over_coulomb']:.2f}")
    print('\nMuJoCo per wheel (avg of both directions):')
    for wheel, h in hint.items():
        print('  ' + wheel + ': ' + ', '.join(f'{k}={v:.4f}' for k, v in h.items() if v is not None))


def plot(summary, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 2, figsize=(11, 8))
    for col, wheel in enumerate(('right', 'left')):
        for d, label in DIRECTIONS.items():
            e = summary.get(f'{wheel}_{label}')
            if not e:
                continue
            color = 'tab:blue' if d > 0 else 'tab:orange'
            if 'breakaway' in e:
                trials = e['breakaway']['trials']
                axes[0, col].plot([t['angle_deg'] for t in trials], [t['torque_nm'] for t in trials],
                                  'o', color=color, label=label)
            rows = e.get('speed_holds', [])
            axes[1, col].errorbar([r['speed_rad_s'] for r in rows], [r['torque_nm'] for r in rows],
                                  xerr=[r['speed_std_rad_s'] for r in rows], fmt='o', color=color, label=label)
            if e.get('fit') and rows:
                top = max(r['speed_rad_s'] for r in rows)
                f = e['fit']
                axes[1, col].plot([0, top], [f['coulomb_nm'], f['coulomb_nm'] + f['viscous_nm_per_rad_s'] * top],
                                  '--', color=color)
            if 'breakaway' in e:
                axes[1, col].axhline(e['breakaway']['median_nm'], color=color, lw=.8, ls=':')
        axes[0, col].set(title=f'{wheel}: breakaway vs angle', xlabel='relative angle (deg)', ylabel='N·m', xlim=(0, 360))
        axes[1, col].set(title=f'{wheel}: running torque vs speed (dotted = breakaway)',
                         xlabel='speed (rad/s)', ylabel='N·m')
        for ax in axes[:, col]:
            ax.grid(alpha=.3)
            ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=120)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('log', type=Path)
    parser.add_argument('--plot', action='store_true')
    args = parser.parse_args()
    events, end = load(args.log)
    summary = summarise(events)
    hint = mujoco_hint(summary)
    print(f"exit_reason: {end['exit_reason'] if end else 'missing end record'}  events: {len(events)}")
    print_table(summary, hint)
    stem = args.log.with_suffix('')
    out = {'log': str(args.log), 'exit_reason': end['exit_reason'] if end else None,
           'summary': summary, 'mujoco_hint': hint,
           'units': 'commanded output-shaft N·m (policy units), not measured torque'}
    Path(f'{stem}-summary.json').write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding='utf-8')
    if args.plot:
        plot(summary, f'{stem}-plot.png')


if __name__ == '__main__':
    main()
