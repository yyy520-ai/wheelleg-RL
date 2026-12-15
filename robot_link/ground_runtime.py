"""Continuous profile-5 policy control with an explicit OFF-to-RL interlock.

This module owns one serial session, not a reconnecting supervisor.  The caller
loads and warms the matched policy and installs signal handlers before calling
``serve_ground``.  A normal remote OFF may start a new cycle; a fault may not.
"""
import math
import struct
import time

from robot_interface.observation import LEGS_SCHEMA, TORQUE_SCHEMA, LENGTH_SCHEMA, LEG_SCHEMAS, gyro_transform_digest

from .full_v2 import FullMonitor, wire_ms
from .protocol_v2 import CONTROL_STATUS, Parser, decode_status, newer
from .transport import precise_waits


class GroundMonitor(FullMonitor):
    """Reuse the wire contract and policy, adding only the ground-run lifecycle."""

    def __init__(self, runtime):
        self.phase = 'WAIT_OFF'
        self.off_token = None
        self.stable_since = None
        self.transition_at = None
        self.normal_off_requested = False
        self.needs_stop = False
        self.cycle = 0
        self.cycle_command_base = 0
        self.cycle_first_run_at = None
        self.cycle_last_run_at = None
        self.normal_cycles_completed = 0
        self.hip_enable_seen = False
        self._keep_qualification = False
        self._preserve_full_for_rl_event = False
        super().__init__({LEGS_SCHEMA:7,TORQUE_SCHEMA:8,LENGTH_SCHEMA:9}.get(runtime.spec['observation_schema'],5), 460800, 'run', runtime)
        zero = runtime.spec.get('hip_zero_rad')
        if (not isinstance(zero, (list, tuple)) or len(zero) != 4
                or not all(math.isfinite(float(x)) for x in zero)):
            raise ValueError('Ground control requires four finite hip_zero_rad values')

    def drop_qualification(self):
        self.off_token = None
        self.stable_since = None
        self.transition_at = None
        self.hip_enable_seen = False
        if not self.stopping and not self.normal_off_requested:
            self.phase = 'FAULT' if self.run_abort_reason else 'WAIT_OFF'

    def clear_full(self, reason='state_or_epoch_invalidated'):
        # A second status may carry the still-unacknowledged RL_ENTER bit when
        # hip enable changes. Its epoch and reference are unchanged, so retain
        # the existing FULL and its original age/TTL instead of revoking OFF.
        if self._preserve_full_for_rl_event and reason == 'state_or_epoch_invalidated':
            return
        super().clear_full(reason)
        if reason == 'parser_error' and self.normal_off_requested:
            self.run_abort_reason = self.run_abort_reason or reason
        if not self._keep_qualification:
            self.drop_qualification()
        if self.run_abort_reason:
            self.phase = 'FAULT'

    def reset(self, session):
        # HELLO retries in the same session must not rewind host sequence numbers.
        previous, sequence = self.session, self.tx_sequence
        super().reset(session)
        if previous == session:
            self.tx_sequence = sequence
        elif self.normal_off_requested:
            self.run_abort_reason = self.run_abort_reason or 'session_changed_during_stop'
        self.drop_qualification()

    @staticmethod
    def operator_off(status):
        return bool(status and status['mode'] == 0 and status['rc_online'] == 1
                    and status['last_reason'] == 1 and status['fault_mask'] == 0)

    def _candidate_status(self, frame):
        if (frame.kind != CONTROL_STATUS or frame.session != self.session
                or not newer(frame.sequence, self.last_sequence)):
            return None
        try:
            value = decode_status(frame.payload)
        except ValueError:
            return None
        if self.status and any(value[k] != self.status[k]
                               and not newer(value[k], self.status[k])
                               for k in ('mode_epoch', 'zero_epoch', 'event_id')):
            return None
        return value

    def _later_rl(self, status):
        return bool(self.off_token and status and
                    (self.session, status['zero_epoch']) == self.off_token[:2]
                    and (status['mode'], status['rc_online'], status['rl_requested']) == (2, 1, 1)
                    and newer(status['mode_epoch'], self.off_token[2]))

    def _repeated_rl_entry_event(self, candidate):
        if (self.run_started or self.stopping or self.normal_off_requested
                or self.run_abort_reason or not candidate or not self.status
                or not self._later_rl(self.status) or not self._later_rl(candidate)
                or candidate['mode_epoch'] != self.status['mode_epoch']
                or (not candidate['output_enabled'] and
                    (self.status['output_enabled'] or
                     (self.full and self.full['flags'] & (4 | 8))))):
            return False
        # Only informational notifications may coexist with the already-seen
        # entry event. BOOT, EXIT, all zero events and RC failures still clear.
        allowed = (1 << 1) | (1 << 9) | (1 << 11)  # RL_ENTER, ANGLE_STATUS, MODE_CHANGED
        for status in (self.status, candidate):
            if (not status['pending_events'] & (1 << 1)
                    or status['pending_events'] & ~allowed
                    or (status['tracking_mask'], status['reference_mask'],
                        status['fault_mask'], status['zero_wait_mask']) != (15, 15, 0, 0)
                    or status['zero_state'] in (1, 2, 3, 5, 6)):
                return False
        return True

    def receive(self, frame, at=None):
        at = time.perf_counter() if at is None else at
        candidate = self._candidate_status(frame)
        normal_off = (self.needs_stop and self.run_abort_reason is None
                      and not self.stopping and self.operator_off(candidate))
        expected_rl = bool(not self.run_started and not self.stopping
                           and candidate and self._later_rl(candidate)
                           and (self.status is None
                                or candidate['mode_epoch'] != self.status['mode_epoch']))
        old_status, old_full, old_invalid = (self.counts[k] for k in ('status', 'full', 'invalid'))
        was_stopping = self.stopping
        self._keep_qualification = expected_rl
        self._preserve_full_for_rl_event = self._repeated_rl_entry_event(candidate)
        # Only this validated operator transition may suppress the inherited
        # epoch-change abort.  An already latched fault is never cleared here.
        if normal_off or self.normal_off_requested:
            self.stopping = True
        try:
            replies = super().receive(frame, at)
        finally:
            self._keep_qualification = False
            self._preserve_full_for_rl_event = False
            self.stopping = was_stopping
        if self.counts['status'] != old_status:
            status = self.status
            self.needs_stop |= bool(status['mode'] == 2 or status['rl_requested']
                                    or status['output_enabled'])
            if normal_off:
                self.normal_off_requested = True
                self.drop_qualification()
                self.phase = 'STOPPING'
            elif expected_rl:
                self.transition_at = at
                self.phase = 'WAIT_STABLE'
            elif (not self.run_started and self.off_token and status['mode'] != 0
                  and not self._later_rl(status)):
                self.drop_qualification()
            if (not self.stopping and not self.normal_off_requested
                    and (self.run_started or self._later_rl(status))):
                reason = self._status_failure(at)
                if reason:
                    if self.run_started:
                        self.run_abort_reason = self.run_abort_reason or reason
                        self.phase = 'FAULT'
                    else:
                        self.drop_qualification()
        if self.counts['full'] != old_full:
            self.needs_stop |= bool(self.full['flags'] & (4 | 8 | 32))
            if not self.run_started and not self.stopping and not self.normal_off_requested:
                self._observe_startup(at)
        if self.normal_off_requested:
            if self.counts['invalid'] != old_invalid:
                self.run_abort_reason = self.run_abort_reason or 'invalid_frame_during_stop'
            if ((self.status and self.status['fault_mask'])
                    or (self.full and (self.full['dm_fault_mask'] or self.full['joint_fault_mask']))):
                self.run_abort_reason = self.run_abort_reason or 'hardware_fault_during_stop'
            if self.run_abort_reason:
                self.phase = 'FAULT'
        return replies

    def _status_failure(self, at):
        status = self.status
        if status is None or at - self.status_at > .5:
            return 'status_stale'
        if (status['mode'], status['rc_online'], status['rl_requested']) != (2, 1, 1):
            return 'rl_not_requested'
        if ((status['tracking_mask'], status['reference_mask'], status['fault_mask'],
             status['zero_wait_mask']) != (15, 15, 0, 0)
                or status['zero_state'] in (1, 2, 3, 5, 6)):
            return 'status_reference_invalid'
        return None

    def _fresh_off(self, at):
        status, full = self.status, self.full
        return bool(status and full and self.confirmed
                    and at - self.status_at <= .5 and at - self.full_at <= .05
                    and (status['mode'], status['rc_online'], status['rl_requested'],
                         status['output_enabled'], status['fault_mask']) == (0, 1, 0, 0, 0)
                    and full['flags'] & 0x13 == 0x13 and not full['flags'] & 0x2c
                    and not full['dm_fault_mask'] and not full['joint_fault_mask']
                    and full['snapshot_age_ms'] <= 20 and full['imu_age_ms'] <= 20
                    and max(full['hip_age_ms'] + full['wheel_age_ms']) <= 50)

    def _posture_stable(self):
        full = self.full
        return (all(abs(q - z) <= .15 for q, z in zip(
                    full['hip_position_rad'], self.runtime.spec['hip_zero_rad']))
                and max(map(abs, full['hip_velocity_rad_s'])) <= .5
                and max(map(abs, full['wheel_velocity_rad_s'])) <= 1.
                and max(map(abs, full['rpy_rad'][:2])) <= math.radians(10))

    def _preparing_hips(self, reasons):
        if self.run_started or self.hip_enable_seen:
            return False
        allowed = {'hip_output_not_enabled', 'hip_stance_not_ready'}
        full = self.full
        if (self.profile in (8,9) and full and full['flags'] & 4
                and full['hip_control_state'] == 5 and not full['hip_stance_ready']
                and not full['hip_rl_active'] and not full.get('hip_torque_active',False)):
            # The MCU's local PD ramp starts at q_ref (up to 1.4 rad).
            # Preserve OFF qualification while it moves toward zero; this
            # branch only waits and never permits inference or a RUN command.
            reference = self.runtime.spec['encoder_calibration']['q_ref_rad']
            zero = self.runtime.spec['hip_zero_rad']
            if (max(map(abs, full['hip_velocity_rad_s'])) <= 10.
                    and all(min(r, z) - .15 <= q <= max(r, z) + .15
                            for q, r, z in zip(full['hip_position_rad'], reference, zero))):
                allowed.add('hip_motion_limit')
        return bool(reasons) and set(reasons) <= allowed

    def _observe_startup(self, at):
        if self.run_abort_reason:
            self.phase = 'FAULT'
            return
        if self._fresh_off(at):
            self.off_token = (self.session, self.status['zero_epoch'], self.status['mode_epoch'])
            self.stable_since = None
            self.transition_at = None
            self.phase = 'WAIT_RL'
            return
        if not self._later_rl(self.status):
            self.drop_qualification()
            return
        reasons, _ = self.gates(at)
        if self._preparing_hips(reasons):
            self.last_gate = reasons
            self.stable_since = None
            self.phase = 'WAIT_STABLE'
            return
        if reasons:
            self.last_gate = reasons
            self.drop_qualification()
            return
        self.phase = 'WAIT_STABLE'
        self.hip_enable_seen = True
        if self._posture_stable():
            if self.stable_since is None:
                self.stable_since = self.full_at
        else:
            self.stable_since = None

    def gates(self, at, queued_ms=0):
        reasons, budget = super().gates(at, queued_ms)
        if self.full:
            if max(map(abs, self.full['rpy_rad'][:2])) > math.radians(20):
                reasons.append('ground_tilt_limit')
            if max(map(abs, self.full['wheel_velocity_rad_s'])) > 100.:
                reasons.append('ground_wheel_speed_limit')
        return reasons, budget

    def prepare(self, at=None, queued_ms=0):
        at = time.perf_counter() if at is None else at
        if self.stopping or self.normal_off_requested or self.run_abort_reason:
            return None
        if not self.run_started:
            if self.off_token:
                if self.status_at is None or at - self.status_at > .5:
                    self.drop_qualification()
                elif self.full_at is None:
                    if self.transition_at is None or at - self.transition_at > .05:
                        self.drop_qualification()
                elif at - self.full_at > .05:
                    self.drop_qualification()
            if self._later_rl(self.status) and self.full is not None:
                reasons, _ = self.gates(at, queued_ms)
                preparing_hips = self._preparing_hips(reasons)
                if reasons and not preparing_hips:
                    self.last_gate = reasons
                    self.drop_qualification()
                    return None
            if (not self._later_rl(self.status) or self.stable_since is None
                    or self.full_at is None or self.full_at - self.stable_since < .1 - 1e-9):
                return None
            reasons, _ = self.gates(at, queued_ms)
            if reasons:
                self.last_gate = reasons
                self.drop_qualification()
                return None
        payload = super().prepare(at, queued_ms)
        if payload is None and any(r.startswith('policy_error:') for r in self.last_gate):
            self.run_abort_reason = self.run_abort_reason or ';'.join(self.last_gate)
            self.phase = 'FAULT'
        return payload

    def begin_send(self, payload):
        if self.command_payload.unpack(payload)[3] == 2:
            if not self.run_started:
                self.cycle += 1
                self.cycle_command_base = self.counts['command_run']
                self.cycle_first_run_at = self.cycle_last_run_at = None
            self.needs_stop = True
            self.phase = 'RUN'
        super().begin_send(payload)

    def mark_sent(self, payload, at):
        super().mark_sent(payload, at)
        if self.command_payload.unpack(payload)[3] == 2:
            if self.cycle_first_run_at is None:
                self.cycle_first_run_at = at
            self.cycle_last_run_at = at

    def pending_is_current(self, payload, at, queued_ms=0):
        return (not self.normal_off_requested and not self.stopping
                and (self.run_started or self._later_rl(self.status))
                and super().pending_is_current(payload, at, queued_ms))

    def finish_normal_stop(self):
        if self.run_abort_reason or not self.normal_off_requested:
            raise RuntimeError('Only a confirmed operator OFF may rearm ground control')
        self.normal_cycles_completed += int(self.run_started)
        self.run_started = False
        self.stopping = False
        self.normal_off_requested = False
        self.needs_stop = False
        # Deliberately discard even the confirming OFF frames.  Rearming needs a
        # subsequently observed OFF and a later RL, never an RL crossing STOP.
        self.full = self.full_frame = self.full_at = None
        self.consumed = None
        self.last_inference = None
        self.last_gate = []
        self.drop_qualification()

    def snapshot(self, at=None):
        result = super().snapshot(at)
        cycle_commands = self.counts['command_run'] - self.cycle_command_base
        cycle_rate = None
        if (self.cycle_first_run_at is not None
                and self.cycle_last_run_at > self.cycle_first_run_at):
            cycle_rate = (cycle_commands - 1) / (self.cycle_last_run_at - self.cycle_first_run_at)
        startup_ready = (self._later_rl(self.status) and self.stable_since is not None
                         and self.full_at is not None
                         and self.full_at - self.stable_since >= .1 - 1e-9)
        lifecycle_ready = bool((self.run_started or startup_ready)
                               and not self.stopping and not self.normal_off_requested
                               and not self.run_abort_reason)
        result.update(control_mode='ground', phase=self.phase, cycle=self.cycle,
                      cycle_command_run=cycle_commands, run_send_rate_hz=cycle_rate,
                      ground_startup_ready=bool(startup_ready),
                      policy_ready_for_inference=result['policy_ready_for_inference'] and lifecycle_ready,
                      upper_run_gates_pass=result['upper_run_gates_pass'] and lifecycle_ready,
                      normal_cycles_completed=self.normal_cycles_completed,
                      off_token=self.off_token, stable_since=self.stable_since,
                      normal_off_requested=self.normal_off_requested,
                      needs_stop=self.needs_stop,
                      startup_stable_seconds=.1, startup_hip_error_rad=.15,
                      startup_hip_speed_rad_s=.5, startup_wheel_speed_rad_s=1.,
                      startup_tilt_deg=10., running_tilt_deg=20.,
                      running_wheel_speed_rad_s=100.)
        return result


def serve_ground(channel, runtime, record, stop_requested=None, check_only=False,
                 seconds=0, console=print, control_mode='ground', continuous=False, leg_motion_program=None,
                 leg_motion_remote=None):
    """Run the selected lifecycle; ``seconds`` applies only to check-only.

    Ground mode may rearm after normal OFF. Airborne and ground_trial modes
    permit one trial; ``continuous`` removes only the ground-trial duration limit.
    Only airborne waits for a measured tilt trigger.

    ``record(kind, dict)`` may raise.  Such a failure terminates control, but STOP
    writing/observation and serial closing never depend on logging succeeding.
    Return a result for the CLI to map to an exit status.  No hardware is opened
    here, and check-only sends only protocol handshake/event acknowledgements.
    """
    if not math.isfinite(seconds) or seconds < 0 or (seconds and not check_only):
        raise ValueError('seconds is a nonnegative check-only limit')
    if control_mode not in ('ground', 'airborne', 'ground_trial'):
        raise ValueError('Unknown control_mode; expected ground, airborne or ground_trial')
    if continuous and (control_mode != 'ground_trial' or check_only):
        raise ValueError('continuous requires an active ground_trial run')
    from robot_interface.leg_motion import validate_program, MotionRemote
    leg_motion_program=validate_program(leg_motion_program,runtime.spec)
    remote=MotionRemote(runtime.spec,leg_motion_remote) if leg_motion_remote is not None else None
    if remote is not None and leg_motion_program['mode']!='off':
        raise ValueError('Remote and automatic leg motion cannot be combined')
    if (remote is not None or leg_motion_program['mode'] != 'off') and (check_only or control_mode != 'ground_trial'):
        raise ValueError('Leg motion requires an active ground_trial run')
    if control_mode=='airborne' and runtime.spec['observation_schema'] in LEG_SCHEMAS:
        raise ValueError('Profile 7 does not support wheel-only airborne tests')
    single_trial = control_mode in ('airborne', 'ground_trial')
    airborne_limits = None
    ground_trial_limits = None
    if control_mode == 'airborne':
        from .airborne import AIRBORNE_LIMITS, AirborneMonitor
        monitor = AirborneMonitor(runtime)
        airborne_limits = dict(AIRBORNE_LIMITS)
    elif control_mode == 'ground_trial':
        from .ground_trial import GroundTrialMonitor
        monitor = GroundTrialMonitor(runtime, continuous=continuous)
        ground_trial_limits = dict(monitor.limits)
    else:
        monitor = GroundMonitor(runtime)
    monitor.leg_motion_program=leg_motion_program
    monitor.motion_remote=remote
    parser = Parser()
    start = time.perf_counter()
    next_snapshot = next_console = tx_free = start
    stop_requested = stop_requested or (lambda: False)
    exit_reason, fault, stop_result, log_error = 'stop_requested', False, None, None
    last_console_count, last_console_at = 0, start
    last_phase = None
    stop_attempted_for_activity = False

    def emit(kind, value, *, strict=True):
        nonlocal log_error
        if log_error is not None:
            if strict:
                raise RuntimeError('logging_failed: ' + log_error)
            return False
        try:
            record(kind, value)
            return True
        except Exception as exc:
            log_error = type(exc).__name__ + ': ' + str(exc)
            if strict:
                raise RuntimeError('logging_failed: ' + log_error) from exc
            return False

    def send(frame):
        nonlocal tx_free
        raw = frame.encode()
        began = time.perf_counter()
        channel.send(raw)
        tx_free = max(tx_free, began) + wire_ms(len(raw), 460800) / 1000

    def command_record(frame, payload):
        ref, stamp, ttl, mode, _, right, left, epoch, zero = monitor.command_payload.unpack(payload)[:9]
        result = {'session': frame.session, 'sequence': frame.sequence, 'cycle': monitor.cycle,
                'mode': mode, 'reference_sequence': ref, 'reference_sample_us': stamp,
                'mode_epoch': epoch, 'zero_epoch': zero, 'ttl_ms': ttl,
                'wheel_torque_nm': [right, left],
                'infer_ms': (monitor.last_inference or {}).get('compute_ms') if mode == 2 else None,
                'accepted_by_mcu': None, 'executed_by_motor': None}
        if monitor.profile in (7,8,9):
            result['hip_torque_nm' if monitor.profile==8 else 'hip_target_rad']=list(monitor.command_payload.unpack(payload)[9:13])
        if control_mode == 'airborne':
            result.update(raw_policy_torque_nm=(monitor.last_inference or {}).get('raw_policy_torque_nm')
                          if mode == 2 else None,
                          limited_wheel_torque_nm=[right, left] if mode == 2 else None,
                          airborne_stage=(monitor.last_inference or {}).get('airborne_stage')
                          if mode == 2 else None,
                          tilt_delta_deg=(monitor.last_inference or {}).get('tilt_delta_deg')
                          if mode == 2 else None,
                          tilt_reference_pitch_rad=monitor.tilt_reference_pitch_rad if mode == 2 else None,
                          active_run_at=monitor.active_run_at if mode == 2 else None)
        if control_mode == 'ground_trial':
            result.update(raw_policy_torque_nm=(monitor.last_inference or {}).get('raw_policy_torque_nm')
                          if mode == 2 else None,
                          limited_wheel_torque_nm=[right, left] if mode == 2 else None,
                          trial_started_at=monitor.trial_started_at if mode == 2 else None,
                          speed_control='overspeed_stop_only')
        return result

    def record_full(frame, received_us, processing_status, decoded=None):
        error = None
        if decoded is None:
            try:
                decoded = monitor.decode_state(frame.payload)
            except (ValueError, struct.error) as exc:
                error = str(exc)
        # Host complete-frame handling time, not UART arrival or MCU sample time.
        # Log each frame before the next in the batch can replace monitor.full.
        emit('full_state', {'host_receive_monotonic_us': received_us,
                           'session': frame.session, 'sequence': frame.sequence,
                           'sample_time_us': frame.timestamp_us,
                           'processing_status': processing_status,
                           'decode_error': error, 'full': decoded,
                           'run_abort_reason': monitor.run_abort_reason},
             strict=not monitor.stopping)

    def ingest(data):
        nonlocal stop_attempted_for_activity
        before = dict(parser.stats)
        frames = parser.feed(data)
        if any(parser.stats[k] != before[k] for k in ('bad_header', 'bad_crc', 'partial_timeout')):
            monitor.clear_full('parser_error')
            # The parser has no byte offsets; retain diagnostics but never use
            # any otherwise-valid frame from a batch containing a parser error.
            for frame in frames:
                if frame.kind == monitor.state_kind:
                    record_full(frame, time.perf_counter_ns() // 1000, 'parser_batch_discarded')
            return
        for frame in frames:
            received_us = time.perf_counter_ns() // 1000
            old_full, old_invalid = monitor.counts['full'], monitor.counts['invalid']
            for reply in monitor.receive(frame):
                send(reply)
            if not monitor.stopping and monitor.needs_stop:
                stop_attempted_for_activity = False
            if frame.kind == monitor.state_kind:
                accepted = monitor.counts['full'] != old_full
                outcome = ('accepted' if accepted else
                           'invalid' if monitor.counts['invalid'] != old_invalid else 'rejected')
                record_full(frame, received_us, outcome, monitor.full if accepted else None)

    def stop_and_observe(reason):
        nonlocal stop_attempted_for_activity
        stop_attempted_for_activity = True
        monitor.stopping = True
        monitor.phase = 'STOPPING'
        result = {'attempted': True, 'packet_written': False,
                  'outputs_disabled_observed': False, 'reason': reason}
        emit('stop_begin', {'cycle': monitor.cycle, 'reason': reason}, strict=False)
        if monitor.session is None:
            result['error'] = 'session_unknown'
            return result
        try:
            payload = monitor.stop_payload()
            frame = monitor.reply(monitor.command_kind, payload)
            sent_at = time.perf_counter()
            send(frame)
            # Mark the actual write before *any* fallible logging operation.
            result['packet_written'] = True
            monitor.mark_sent(payload, time.perf_counter())
            emit('command_sent', command_record(frame, payload), strict=False)
            until = time.perf_counter() + .25
            while time.perf_counter() < until:
                ingest(channel.receive(.005))
                status, full = monitor.status, monitor.full
                if (status and full and monitor.session == frame.session
                        and monitor.status_at >= sent_at and monitor.full_at >= sent_at
                        and status['mode'] == 0 and not status['rl_requested']
                        and not status['output_enabled'] and not full['flags'] & 12):
                    result['outputs_disabled_observed'] = True
                    break
        except (Exception, KeyboardInterrupt) as exc:
            result['error'] = type(exc).__name__ + ': ' + str(exc)
        emit('stop_end', result, strict=False)
        return result

    try:
        with precise_waits():
            emit('start', {'profile': monitor.profile, 'baud': 460800, 'check_only': check_only,
                           'control_mode': control_mode, 'airborne_limits': airborne_limits,
                           'ground_trial_limits': ground_trial_limits,
                           'seconds': seconds, 'source': 'policy', 'phase': monitor.phase,
                           'log_full_state': True,
                           'signal_contract': {
                               'observation_schema': runtime.spec['observation_schema'],
                               'gyro_body_rad_s_frame': 'base_link',
                               'gyro_preprocessing': runtime.spec['gyro_preprocessing'],
                               'gyro_transform_sha256': gyro_transform_digest(runtime.spec),
                               'history_frames': runtime.spec.get('history_frames',1),
                               'velocity_command': runtime.spec.get('velocity_command'),
                               'yaw_command': runtime.spec.get('yaw_command'),
                               'hip_pd': runtime.spec.get('hip_pd'),
                               'wheel_order': ['right', 'left'],
                               'wheel_velocity_unit': 'rad/s',
                               'wheel_velocity_rpm_scale': 60 / (2 * math.pi),
                               'wheel_target_velocity_rad_s': None,
                               'wheel_target_velocity_reason': 'policy commands torque, not velocity',
                               'hip_order': ['right_rear', 'right_front', 'left_front', 'left_rear'],
                               'hip_final_target_position_rad': (None if monitor.profile in (7,8,9) else list(runtime.spec['hip_zero_rad'])),
                               'hip_ramp_target_position_rad': None,
                               'hip_target_velocity_rad_s': None,
                               'hip_target_reason': ('profile 8 reports requested/submitted torque Nm, RUN PD disabled' if monitor.profile==8 else 'profile 7 reports requested and slewed PD targets' if monitor.profile in (7,9) else 'MCU internal ramp targets are not on the wire'),
                               'previous_wheel_torque_nm_meaning':
                                   'MCU command history, not measured torque or per-command acknowledgement',
                               'full_processing_accepted_meaning':
                                   'cached by monitor, not proof of control eligibility or motor execution',
                               'command_source_join':
                                   'command(session, reference_sequence, reference_sample_us) = '
                                   'full_state(session, sequence, sample_time_us)'}})
            while True:
                if stop_requested():
                    exit_reason = 'stop_requested'
                    break
                if check_only and seconds and time.perf_counter() - start >= seconds:
                    exit_reason = 'check_complete'
                    break
                ingest(channel.receive(.001))
                now = time.perf_counter()
                if not check_only:
                    if monitor.run_abort_reason:
                        exit_reason, fault = monitor.run_abort_reason, True
                        break
                    if monitor.normal_off_requested:
                        stop_result = stop_and_observe('operator_off')
                        if (not stop_result['outputs_disabled_observed'] or log_error
                                or monitor.run_abort_reason):
                            exit_reason = ('logging_failed: ' + log_error if log_error else
                                           monitor.run_abort_reason or 'stop_not_confirmed')
                            fault = True
                            break
                        monitor.finish_normal_stop()
                        emit('cycle_stopped', {'cycle': monitor.cycle, 'reason': 'operator_off'})
                        if single_trial:
                            exit_reason = 'operator_off'
                            break
                    else:
                        if single_trial and monitor.duration_complete(now):
                            exit_reason = monitor.completion_reason(now)
                            break
                        payload = monitor.prepare(now, max(0, tx_free - now) * 1000)
                        if payload is not None:
                            pending = channel.receive(0)
                            if pending:
                                ingest(pending)
                            now = time.perf_counter()
                            if (not stop_requested() and monitor.pending_is_current(
                                    payload, now, max(0, tx_free - now) * 1000)):
                                first = not monitor.run_started
                                monitor.begin_send(payload)
                                stop_attempted_for_activity = False
                                frame = monitor.reply(monitor.command_kind, payload)
                                send(frame)
                                monitor.mark_sent(payload, time.perf_counter())
                                emit('command_sent', command_record(frame, payload))
                                motion_event=(monitor.last_inference or {}).get('leg_motion_remote',{}).get('event')
                                if motion_event:
                                    emit('motion_remote_event',{'event':motion_event,'cycle':monitor.cycle})
                                    if console is not None:
                                        label={'start_heave':'同步升降开始','start_sway':'左右交替开始',
                                            'cancel_gesture':'拨轮取消，平滑停止','cancel_drive':'推杆取消，平滑停止',
                                            'complete':'动作完成','stopped':'动作已停止',
                                            'rejected_not_settled':'暂未满足静止启动条件，请回中后重拨'}[motion_event]
                                        console('动作遥控：'+label)
                                if first:
                                    emit('cycle_started', {'cycle': monitor.cycle,
                                                          'reason': 'fresh_OFF_then_RL_and_stable'})
                            else:
                                monitor.counts['discarded_prepared'] = monitor.counts.get('discarded_prepared', 0) + 1
                        if monitor.run_abort_reason:
                            exit_reason, fault = monitor.run_abort_reason, True
                            break
                        if single_trial and monitor.duration_complete():
                            exit_reason = monitor.completion_reason()
                            break
                now = time.perf_counter()
                if monitor.phase != last_phase:
                    emit('state', {'phase': monitor.phase, 'cycle': monitor.cycle,
                                   'session': monitor.session, 'abort': monitor.run_abort_reason})
                    last_phase = monitor.phase
                if now >= next_snapshot:
                    emit('snapshot', monitor.snapshot(now))
                    next_snapshot = now + .2
                if console is not None and now >= next_console:
                    elapsed = now - last_console_at
                    rate = ((monitor.counts['command_run'] - last_console_count) / elapsed
                            if elapsed > 0 else 0.)
                    console(f"状态 {monitor.phase}，轮次 {monitor.cycle}，RUN {rate:.1f} Hz，"
                            f"累计 {monitor.counts['command_run']} 帧")
                    last_console_count, last_console_at = monitor.counts['command_run'], now
                    next_console = now + 1.
    except KeyboardInterrupt:
        exit_reason = 'keyboard_interrupt'
    except Exception as exc:
        exit_reason, fault = type(exc).__name__ + ': ' + str(exc), True
        emit('error', {'reason': exit_reason}, strict=False)
    finally:
        if not check_only and monitor.needs_stop and not stop_attempted_for_activity:
            stop_result = stop_and_observe(exit_reason)
        try:
            channel.close()
        except Exception as exc:
            fault = True
            exit_reason += '; close_failed: ' + type(exc).__name__ + ': ' + str(exc)
        if stop_result and not stop_result['outputs_disabled_observed']:
            fault = True
            if exit_reason in ('stop_requested', 'keyboard_interrupt'):
                exit_reason = 'stop_not_confirmed'
        result = {'exit_reason': exit_reason, 'fault': fault, 'stop_result': stop_result,
                  'control_mode': control_mode,
                  'counts': dict(monitor.counts), 'parser': dict(parser.stats),
                  'snapshot': monitor.snapshot(), 'cycles': monitor.cycle,
                  'normal_cycles_completed': monitor.normal_cycles_completed,
                  'check_only': check_only, 'log_error': log_error,
                  'RUN_commands_sent': bool(monitor.counts['command_run']),
                  'motor_commands_sent': bool(monitor.counts['command_run'] or monitor.counts['command_stop']),
                  'command_acceptance_known': False}
        emit('end', result, strict=False)
        if log_error:
            result['log_error'] = log_error
            result['fault'] = True
            if result['exit_reason'] in ('stop_requested', 'keyboard_interrupt', 'check_complete'):
                result['exit_reason'] = 'logging_failed: ' + log_error
    return result
