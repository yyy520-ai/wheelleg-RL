"""Bounded in-memory checks for the optional airborne diagnostic mode.

Run ``python -m robot_link.check_airborne``. No UART, network, Pi or motor is
opened. These checks validate diagnostic limits, not ground balance tuning.
"""
from contextlib import ExitStack
from functools import partial
import math
import time
from unittest.mock import patch

import numpy as np

from . import check_ground as fixtures
from . import ground_runtime as ground
from .airborne import AIRBORNE_LIMITS, AirborneMonitor
from .full_v2 import COMMAND_PAYLOAD, FULL, FULL_STATE
from .protocol_v2 import CONTROL_STATUS, HELLO, Frame, hello


class VariableRuntime(fixtures.Runtime):
    def __init__(self):
        super().__init__()
        self.sign = 1.

    def infer(self, observation):
        action, torque = super().infer(observation)
        return action * self.sign, torque * self.sign


def fake_time(clock):
    stack = ExitStack()
    for name, value in (("perf_counter", clock.seconds), ("perf_counter_ns", clock.nanoseconds),
                        ("monotonic", clock.seconds), ("monotonic_ns", clock.nanoseconds),
                        ("sleep", clock.sleep)):
        stack.enter_context(patch.object(time, name, value))
    return stack


def standing_with_pitch(epoch=7, zero=99, *, pitch=0., **kwargs):
    values = list(FULL.unpack(fixtures.standing_payload(epoch, zero, **kwargs)))
    roll = kwargs.get("roll", 0.)
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    values[24:28] = [cr*cp, sr*cp, cr*sp, -sr*sp]
    values[28:31] = [roll, pitch, 0.]
    values[37:40] = [math.sin(pitch), -math.sin(roll)*math.cos(pitch),
                     -math.cos(roll)*math.cos(pitch)]
    return FULL.pack(*values)


class Rig:
    """Feed only valid protocol state; successful sends are explicit test steps."""
    def __init__(self, clock, pitch=0.):
        self.clock = clock
        self.pitch = pitch
        self.runtime = VariableRuntime()
        self.monitor = AirborneMonitor(self.runtime)
        self.sequence = self.event = 0
        self.stamp = 90_000_000
        self.frame(HELLO, hello(1))
        self.status(6, mode=0)
        self.full(6, mode=0)
        clock.sleep(.01)
        self.status(7, mode=2)
        self.full(7, mode=2)
        for _ in range(10):
            clock.sleep(.01)
            self.full(7, mode=2)
        self.last_status_at = self.clock.now
        assert self.monitor.stable_since is not None

    def frame(self, kind, payload):
        self.sequence += 1
        self.stamp += 1000
        self.monitor.receive(Frame(kind, 1, self.sequence, self.stamp, payload), self.clock.now)

    def status(self, epoch, mode):
        self.event += 1
        self.frame(CONTROL_STATUS, fixtures.status_payload(
            epoch, mode=mode, hip=mode == 2, event=self.event, pending=1 << 9))

    def full(self, epoch=7, mode=2, **kwargs):
        self.pitch = kwargs.pop("pitch", self.pitch)
        self.frame(FULL_STATE, standing_with_pitch(epoch, mode=mode, hip=mode == 2,
                                                   pitch=self.pitch, **kwargs))

    def next(self, dt=.01, **kwargs):
        self.clock.sleep(dt)
        if self.clock.now-self.last_status_at >= .1:
            self.status(7, mode=2)
            self.last_status_at = self.clock.now
        self.full(**kwargs)
        return self.monitor.prepare(self.clock.now)

    def sent(self, payload):
        assert payload is not None
        self.monitor.begin_send(payload)
        self.monitor.mark_sent(payload, self.clock.now)
        return np.array(COMMAND_PAYLOAD.unpack(payload)[5:7])


def torque(payload):
    assert payload is not None
    return np.array(COMMAND_PAYLOAD.unpack(payload)[5:7])


class TriggerPeer(fixtures.Peer):
    """Move 1.1 degrees only after the first zero-torque RUN has been sent."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.first_attempt_clock = None
        self.first_active_clock = None

    def full(self, **overrides):
        fields = dict(mode=self.mode, hip=self.hip,
                      wheel=self.mode == 2 and self.last_run_epoch == self.epoch)
        fields.update(self.stance(self.elapsed) if callable(self.stance) else self.stance)
        if self.cruise and self.last_run_epoch == self.epoch:
            fields["velocity"] = (3., -3.)
        fields["pitch"] = math.radians(1.1) if self.last_run_epoch == self.epoch else 0.
        fields.update(overrides)
        return self.frame(FULL_STATE, standing_with_pitch(self.epoch, self.zero, **fields))

    def send(self, raw):
        before = len(self.commands)
        super().send(raw)
        if len(self.commands) != before and self.commands[-1]["values"][3] == 2:
            if self.first_attempt_clock is None:
                self.first_attempt_clock = self.clock.now
            if (self.first_active_clock is None and
                    any(value != 0 for value in self.commands[-1]["values"][5:7])):
                self.first_active_clock = self.clock.now


def execute(*, peer_type=TriggerPeer, control_mode="airborne", **kwargs):
    # Reuse the established wire peer and deterministic clock without changing
    # its implementation. Only select the real service's explicit mode argument.
    with patch.object(fixtures, "Peer", peer_type), patch.object(
            ground, "serve_ground", partial(ground.serve_ground, control_mode=control_mode)):
        return fixtures.execute(**kwargs)


def limiter_checks():
    clock = fixtures.Clock()
    with fake_time(clock):
        rig = Rig(clock, pitch=math.radians(.4))
        first = rig.monitor.prepare(clock.now)
        np.testing.assert_array_equal(torque(first), [0., 0.])
        assert rig.monitor.first_run_attempt_at is None
        # Preparing new observations without any write never starts the timer or
        # advances the output baseline, regardless of how many inferences occur.
        for _ in range(4):
            unsent = rig.next()
            np.testing.assert_array_equal(torque(unsent), torque(first))
        assert rig.monitor.first_run_attempt_at is None
        rig.sent(unsent)
        sent_at = clock.now
        assert rig.monitor.first_run_attempt_at == sent_at
        baseline = rig.monitor.tilt_reference_pitch_rad
        assert math.isclose(baseline, math.radians(.4), abs_tol=1e-9)
        # The baseline must remain the first sent RUN's pitch, not drift along
        # with each waiting observation. A trigger is only a send candidate.
        for offset in (.4, .8):
            waiting = rig.next(pitch=baseline+math.radians(offset))
            np.testing.assert_array_equal(torque(waiting), [0., 0.])
            rig.sent(waiting)
            assert rig.monitor.tilt_reference_pitch_rad == baseline
        candidate = rig.next(pitch=baseline+math.radians(1.1))
        assert np.any(torque(candidate) != 0) and rig.monitor.active_run_at is None
        recovered = rig.next(pitch=baseline+math.radians(.3))
        np.testing.assert_array_equal(torque(recovered), [0., 0.])
        assert not rig.monitor.pending_is_current(candidate, clock.now)
        assert rig.monitor.active_run_at is None
        try:
            rig.monitor.begin_send(candidate)
        except ValueError:
            pass
        else:
            raise AssertionError("Superseded trigger payload unexpectedly began a send")
        assert rig.monitor.active_run_at is None
        rig.sent(recovered)
        activated = rig.next(pitch=baseline+math.radians(1.1))
        np.testing.assert_allclose(torque(activated), [.015, -.015], rtol=0, atol=1e-9)
        previous = rig.sent(activated)
        active_at = clock.now
        assert rig.monitor.active_run_at == active_at and active_at > sent_at
        sent_count = rig.monitor.counts["command_run"]
        positive_unsent = rig.next()
        np.testing.assert_allclose(torque(positive_unsent), previous+[.015, -.015], atol=1e-9, rtol=0)
        rig.runtime.sign = -1
        reversed_unsent = rig.next(.005)
        np.testing.assert_allclose(torque(reversed_unsent), previous+[-.0225, .0225], atol=1e-9, rtol=0)
        assert rig.monitor.counts["command_run"] == sent_count
        rig.runtime.sign = 1
        delayed = rig.next(.2)
        np.testing.assert_allclose(torque(delayed), previous+[.03, -.03], atol=4e-9, rtol=0)
        previous = rig.sent(delayed)
        # Reach the cap, then reverse through zero within one finite episode.
        for _ in range(170):
            payload = rig.next()
            current = torque(payload)
            assert np.max(np.abs(current)) <= .8+2e-8
            assert np.max(np.abs(current-previous)) <= .015+4e-8
            previous = rig.sent(payload)
        np.testing.assert_allclose(previous, [.8, -.8], rtol=0, atol=2e-8)
        rig.runtime.sign = -1
        for _ in range(180):
            payload = rig.next()
            current = torque(payload)
            assert np.max(np.abs(current-previous)) <= .015+4e-8
            assert current[0] <= previous[0] and current[1] >= previous[1]
            previous = rig.sent(payload)
        assert previous[0] < 0 and previous[1] > 0
        assert rig.monitor.active_run_at == active_at
        assert rig.monitor.tilt_reference_pitch_rad == baseline
        assert rig.monitor.last_inference["raw_policy_torque_nm"][0] < -.8
        np.testing.assert_array_equal(rig.monitor.last_inference["limited_wheel_torque_nm"], previous)
        negative = Rig(clock, pitch=math.radians(.4))
        negative.sent(negative.monitor.prepare(clock.now))
        reference = negative.monitor.tilt_reference_pitch_rad
        payload = negative.next(pitch=reference-math.radians(1.1))
        assert negative.monitor.active_run_at is None and np.any(torque(payload) != 0)
        negative.sent(payload)
        assert negative.monitor.active_run_at == clock.now
        assert negative.monitor.tilt_reference_pitch_rad == reference
    print("PASS zero waiting, fixed pitch, discarded trigger, 1.5 Nm/s slew (10ms 0.015 / capped 20ms 0.03), cap/reversal")


class SpeedBatchPeer(fixtures.Peer):
    def inject_fault(self):
        self.fault_injected = True
        self.incoming.append(self.full(velocity=(6.01, 0.)) + self.full())


class TiltBatchPeer(fixtures.Peer):
    def inject_fault(self):
        self.fault_injected = True
        self.incoming.append(self.full(roll=math.radians(8.1)) + self.full())


def gate_and_stop_checks():
    for peer_type, reason in ((SpeedBatchPeer, "airborne_wheel_speed_limit"),
                              (TiltBatchPeer, "airborne_tilt_limit")):
        peer, _, records, result = execute(peer_type=peer_type, fault="custom")
        assert result["fault"] and reason in result["exit_reason"], result
        assert len(fixtures.commands(peer, 2)) == 2, result
        fixtures.assert_stop(peer, result)
        rows = [value for kind, value in records if kind == "full_state"]
        assert any(row["run_abort_reason"] and reason in row["run_abort_reason"] for row in rows)
        assert any(row["full"] and max(map(abs, row["full"]["wheel_velocity_rad_s"])) == 0
                   and row["run_abort_reason"] and reason in row["run_abort_reason"] for row in rows)
    peer, runtime, _, result = execute(stance={"roll": math.radians(3.1)})
    assert not fixtures.commands(peer, 2) and runtime.calls == 0
    fixtures.assert_stop(peer, result)
    # A normal stop jumps directly from nonzero torque to zero. It is never
    # passed through the torque slew limiter, and waits for wire OFF confirmation.
    peer, _, records, result = execute(seconds=.45)
    runs, stops = fixtures.commands(peer, 2), fixtures.commands(peer, 0)
    assert runs and max(map(abs, runs[-1]["values"][5:7])) > .1
    assert stops[-1]["values"][5:7] == (0., 0.)
    assert stops[-1]["at"]-runs[-1]["at"] < .02
    fixtures.assert_stop(peer, result)
    sent = [value for kind, value in records if kind == "command_sent"]
    assert sent[-1]["mode"] == 0
    assert sent[-1]["raw_policy_torque_nm"] is None and sent[-1]["limited_wheel_torque_nm"] is None
    assert sent[0]["raw_policy_torque_nm"][0] > .8
    assert sent[0]["limited_wheel_torque_nm"] == sent[0]["wheel_torque_nm"]
    print("PASS stricter startup/tilt/speed gates, sticky bad-good batch, STOP bypass and OFF confirmation")


class DeadlinePeer(TriggerPeer):
    """Starve only the final few milliseconds so the 5-second check is decisive."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.starved_at = None

    def receive(self, timeout=0):
        if (self.first_active_clock is not None and self.mode == 2
                and self.clock.now >= self.first_active_clock+4.99):
            self.drop_data = True
            self.starved_at = self.clock.now if self.starved_at is None else self.starved_at
        return super().receive(timeout)


class PendingDeadlinePeer(DeadlinePeer):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.pre_send_deadline_crossed = False

    def receive(self, timeout=0):
        if (timeout == 0 and self.first_active_clock is not None and self.mode == 2
                and self.clock.now >= self.first_active_clock+4.98
                and not self.pre_send_deadline_crossed):
            # This is the nonblocking receive after prepare and before send.
            self.clock.now = self.first_active_clock+5.001
            self.pre_send_deadline_crossed = True
            return b""
        return super().receive(timeout)


class FaultAtDeadlinePeer(PendingDeadlinePeer):
    def receive(self, timeout=0):
        crossed_before = self.pre_send_deadline_crossed
        data = super().receive(timeout)
        if self.pre_send_deadline_crossed and not crossed_before:
            return self.full(velocity=(6.01, 0.)) + self.full()
        return data


def deadline_checks():
    peer, _, records, result = execute(peer_type=fixtures.Peer, seconds=31.)
    runs = fixtures.commands(peer, 2)
    assert result["exit_reason"] == "airborne_wait_timeout" and not result["fault"], result
    assert all(row["values"][5:7] == (0., 0.) for row in runs)
    assert 30. <= fixtures.commands(peer, 0)[0]["at"]-runs[0]["at"] <= 30.005
    assert result["snapshot"]["active_run_at"] is None
    assert all(row["airborne_stage"] == "waiting_for_tilt" for kind,row in records
               if kind == "command_sent" and row["mode"] == 2)
    fixtures.assert_stop(peer, result)
    for peer_type in (TriggerPeer, DeadlinePeer, PendingDeadlinePeer):
        peer, _, _, result = execute(peer_type=peer_type, seconds=6.)
        runs = fixtures.commands(peer, 2)
        assert result["exit_reason"] == "airborne_duration_complete" and not result["fault"], result
        assert result["cycles"] == 1 and len(fixtures.commands(peer, 0)) == 1, result
        assert runs[0]["values"][5:7] == (0., 0.) and peer.first_active_clock is not None
        active_elapsed = peer.first_active_clock-peer.started
        assert runs[-1]["at"]-active_elapsed < 5.
        assert 5. <= fixtures.commands(peer, 0)[0]["at"]-active_elapsed <= 5.005
        if isinstance(peer, DeadlinePeer):
            assert peer.starved_at is not None or getattr(peer, "pre_send_deadline_crossed", False)
        if isinstance(peer, PendingDeadlinePeer):
            assert peer.pre_send_deadline_crossed
            assert result["counts"].get("discarded_prepared", 0) >= 1
        fixtures.assert_stop(peer, result)
    # A simultaneous fault must not be relabelled as a successful timed stop.
    peer, _, _, result = execute(peer_type=FaultAtDeadlinePeer, seconds=6.)
    assert peer.pre_send_deadline_crossed and result["fault"], result
    assert "airborne_wheel_speed_limit" in result["exit_reason"], result
    fixtures.assert_stop(peer, result)
    clock = fixtures.Clock()
    with fake_time(clock):
        rig = Rig(clock)
        payload = rig.monitor.prepare(clock.now)
        rig.monitor.begin_send(payload)  # A write attempt may partially reach the MCU.
        attempt_at = clock.now
        assert rig.monitor.first_run_attempt_at == attempt_at
        assert rig.monitor.counts["command_run"] == 0
        assert rig.monitor.completion_reason(attempt_at+5.) is None
        assert rig.monitor.completion_reason(attempt_at+29.999) is None
        assert rig.monitor.completion_reason(attempt_at+30.) == "airborne_wait_timeout"
    print("PASS 30-second zero-output wait, 5 seconds after sent trigger, no-new-FULL and pre-send deadlines")


def lifecycle_checks():
    for initial_rl in (False, True):
        peer, runtime, _, result = execute(check_only=True, initial_rl=initial_rl)
        assert not peer.commands and runtime.calls == 0 and result["stop_result"] is None
        assert result["exit_reason"] == "check_complete"
    peer, _, _, result = execute(seconds=.8, two_cycles=True)
    assert not result["fault"] and result["exit_reason"] == "operator_off", result
    assert result["cycles"] == 1 and len(fixtures.commands(peer, 0)) == 1, result
    assert all(row["values"][-2] == 7 for row in fixtures.commands(peer, 2))
    fixtures.assert_stop(peer, result)
    peer, _, _, result = execute(partial_write=True)
    assert result["fault"] and result["counts"]["run_write_attempts"] == 1
    assert result["counts"]["command_run"] == 0
    fixtures.assert_stop(peer, result)
    # Mode selection is explicit; the ground controller keeps its original
    # torque range and multiple-cycle lifecycle. The main task runs its full suite.
    peer, _, _, result = execute(control_mode="ground", seconds=.62, two_cycles=True)
    assert result["cycles"] == 2 and not result["fault"], result
    assert max(abs(row["values"][5]) for row in fixtures.commands(peer, 2)) > .8
    fixtures.assert_stop(peer, result)
    print("PASS read-only sends no commands, one-shot operator OFF, partial-write STOP and ground isolation")


def main():
    assert AIRBORNE_LIMITS == {
        "policy_hz": 100, "wheel_torque_cap_nm": .8, "wheel_torque_slew_nm_s": 1.5,
        "wheel_speed_stop_rad_s": 6., "running_tilt_deg": 8., "startup_tilt_deg": 3.,
        "run_duration_s": 5., "max_slew_dt_s": .02,
        "wait_for_tilt_s": 30., "tilt_trigger_deg": 1.,
    }
    limiter_checks()
    gate_and_stop_checks()
    deadline_checks()
    lifecycle_checks()
    print("AIRBORNE_OK: bounded diagnostic behavior checked; no hardware opened, no ground tuning claim")


if __name__ == "__main__":
    main()
