"""Offline check of friction-test against synthetic stiction wheels; no UART or motor access."""
from contextlib import redirect_stdout
import io
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

from .analyze_friction import load, mujoco_hint, summarise
from .check_wheel_probe import Clock, Peer, observation
from .friction_test import FrictionTest
from .full_v2 import COMMAND, COMMAND_PAYLOAD, FULL_STATE, serve_full
from .protocol_v2 import Parser

INERTIA = .005  # roughly an M3508 rotor reflected through 19:1 plus the wheel


class StictionWheel:
    def __init__(self, static_pos, static_neg, coulomb, viscous, ripple=0.):
        self.static = {1: static_pos, -1: static_neg}
        self.coulomb, self.viscous, self.ripple = coulomb, viscous, ripple
        self.w = self.angle = 0.

    def step(self, torque, dt):
        if self.w == 0.:
            d = 1 if torque > 0 else -1
            if abs(torque) <= self.static[d] * (1 + self.ripple * math.sin(self.angle)):
                return
            self.w = 1e-6 * d
        d = 1 if self.w > 0 else -1
        w = self.w + (torque - d * self.coulomb - self.viscous * self.w) / INERTIA * dt
        # Crossing zero sticks unless the torque can break it free next step.
        self.w = 0. if w * d <= 0 else w
        self.angle += self.w * dt


class PhysicsPeer(Peer):
    def __init__(self, clock, wheels, signs=(1, 1)):
        super().__init__(clock)
        self.wheels, self.signs, self.torque, self.sim_at = wheels, signs, [0., 0.], 0.

    def send(self, raw):
        frame = Parser().feed(raw)[0]
        if frame.kind == COMMAND:
            values = COMMAND_PAYLOAD.unpack(frame.payload)
            self.torque = list(values[5:7]) if values[3] == 2 else [0., 0.]
        super().send(raw)

    def full(self):
        while self.sim_at < self.clock.now:
            for wheel, torque in zip(self.wheels, self.torque):
                wheel.step(torque, .0005)
            self.sim_at += .0005
        self.enqueue(FULL_STATE, observation(speed=tuple(s * w.w for s, w in zip(self.signs, self.wheels))))


def run(name, folder, wheels, signs=(1, 1), **options):
    clock = Clock()
    peer = PhysicsPeer(clock, wheels, signs)
    friction = FrictionTest(**options)
    path = Path(folder) / (name + '.jsonl')
    args = SimpleNamespace(mode='friction-test', profile=5, baud=460800, seconds=friction.max_seconds() + 20,
                           policy_dir=None, log=path, friction=friction)
    with patch('robot_link.full_v2.time', clock), redirect_stdout(io.StringIO()):
        result = serve_full(peer, args)
    return peer, result, path, clock.now


def main():
    with TemporaryDirectory(prefix='friction-check-') as folder:
        right = StictionWheel(.40, .36, .20, .008)
        left = StictionWheel(.30, .30, .15, .012, ripple=.15)
        peer, result, path, duration = run('full', folder, [right, left])
        assert result['exit_reason'] == 'wheel_probe_complete', result['exit_reason']
        assert result['stop_result']['outputs_disabled_observed']
        assert peer.commands[-1][1][3] == 0
        run_torques = [v[5:7] for _, v in peer.commands if v[3] == 2]
        assert all(abs(t) <= .8 + 1e-6 for pair in run_torques for t in pair)
        events, end = load(path)
        summary = summarise(events)
        hint = mujoco_hint(summary)
        print(json.dumps({k: {'breakaway_median': v['breakaway']['median_nm'],
                              'fit': v['fit']} for k, v in summary.items()}, indent=1))
        print('mujoco_hint', json.dumps(hint))
        for key, static in (('right_pos', .40), ('right_neg', .36), ('left_pos', .30), ('left_neg', .30)):
            e = summary[key]
            assert e['breakaway']['n'] == 8 and not e['no_breakaway_trials'], key
            tolerance = .01 if key.startswith('right') else .05
            assert abs(e['breakaway']['median_nm'] - static) < tolerance, (key, e['breakaway'])
        # Left wheel's breakaway ripple must show up as spread across angles.
        assert summary['left_pos']['breakaway']['std_nm'] > 3 * summary['right_pos']['breakaway']['std_nm']
        assert abs(hint['right']['frictionloss_nm'] - .20) < .02 and abs(hint['left']['frictionloss_nm'] - .15) < .02
        assert abs(hint['right']['damping_nm_per_rad_s'] - .008) < .003
        assert abs(hint['left']['damping_nm_per_rad_s'] - .012) < .003
        print(f'PASS full sequence in {duration:.1f}s simulated: breakaway, angle spread, running fit, final STOP')

        # A reversed speed feedback never registers breakaway, so the ramp spins
        # the wheel up until the overspeed interlock latches STOP.
        peer, result, _, duration = run('reversed', folder, [StictionWheel(.3, .3, .15, .002)] * 1 +
                                        [StictionWheel(.3, .3, .15, .01)], signs=(-1, 1), phase='breakaway')
        assert result['exit_reason'] == 'wheel_probe_speed_limit', result['exit_reason']
        assert result['stop_result']['outputs_disabled_observed'] and peer.commands[-1][1][3] == 0
        print(f'PASS reversed feedback hits {25} rad/s interlock after {duration:.1f}s and STOPs')


if __name__ == '__main__':
    main()
