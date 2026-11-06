"""PC simulates MC02 state packets at 100 Hz. No physical plant or motors are used."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import secrets
import socket
import time

from .protocol import (COMMAND, HELLO, HELLO_ACK, ROLE_LOWER, ROLE_UPPER, STATE,
                       CommandGate, Frame, Parser, check_hello, encode_state, hello, now_us)
from .transport import Channel, precise_waits


def sample_state(seconds, previous_torque):
    # Synthetic sensor packets, NOT a robot dynamics simulation.
    pitch = math.radians(2) * math.sin(2*math.pi*.2*seconds)
    rate = math.radians(2) * (2*math.pi*.2) * math.cos(2*math.pi*.2*seconds)
    return dict(quaternion_wxyz=[math.cos(pitch/2), 0., math.sin(pitch/2), 0.],
                gyro_body_rad_s=[0., rate, 0.], hip_position_rad=[0.]*4,
                hip_velocity_rad_s=[0.]*4, wheel_velocity_rad_s=[0.]*2,
                previous_wheel_torque_nm=list(previous_torque), fault_flags=0)


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    index = (len(ordered)-1)*fraction
    low = int(index)
    return ordered[low] + (ordered[min(low+1, len(ordered)-1)]-ordered[low])*(index-low)


def run_test(channel, *, seconds=20., inject_every=0, expect_probe=False):
    with precise_waits():
        try:
            return _run_test(channel, seconds=seconds, inject_every=inject_every, expect_probe=expect_probe)
        finally:
            channel.close()


def _run_test(channel, *, seconds, inject_every, expect_probe):
    session = secrets.randbelow(0xFFFFFFFF) + 1
    parser, gate = Parser(), CommandGate(session)
    sequence = 0
    channel.send(Frame(HELLO, session, sequence, now_us(), hello(ROLE_LOWER)).encode())
    deadline = time.perf_counter() + 5
    ready = False
    while time.perf_counter() < deadline and not ready:
        for frame in parser.feed(channel.receive()):
            if frame.kind == HELLO_ACK and frame.session == session:
                check_hello(frame.payload, ROLE_UPPER)
                gate.last_sequence = frame.sequence
                ready = True
                break
    if not ready:
        raise TimeoutError("No compatible HELLO_ACK within 5 s")
    print("HANDSHAKE_OK TEST_ONLY; no motor commands are sent", flush=True)
    started = time.perf_counter()
    next_send = started
    sent = accepted = received = injected = missed_ticks = probe_errors = 0
    latencies, rejections = [], Counter()
    end_reason = "duration_complete"
    last_packet = None
    try:
        # Brief drain after the last state, still enforcing the same command lease.
        while time.perf_counter() - started < seconds + .04:
            current = time.perf_counter()
            if current - started < seconds and current >= next_send:
                lag_ticks = int(max(0., current-next_send) / .01)
                missed_ticks += lag_ticks
                next_send += (lag_ticks + 1)*.01
                sequence = (sequence + 1) & 0xFFFFFFFF
                gate.expire(now_us())
                frame = Frame(STATE, session, sequence, now_us(),
                              encode_state(sample_state(current-started, gate.torques)))
                packet = frame.encode()
                gate.remember(frame)
                sent += 1
                if inject_every and sent % inject_every == 0:
                    bad = bytearray(packet)
                    bad[-1] ^= 0x01
                    channel.send(b"noise\x00" + bytes(bad) + (last_packet or b""))
                    injected += 1
                channel.send(packet)
                last_packet = packet
            # Windows socket timeout waits can round up to a coarse OS tick.
            # Poll without blocking, then use Python's high-resolution sleep.
            frames = parser.feed(channel.receive(0))
            for frame in frames:
                if frame.kind != COMMAND:
                    continue
                received += 1
                at = now_us()
                passed, why = gate.accept(frame, at)
                if passed:
                    accepted += 1
                    latencies.append((at-gate.sent[gate.last_reference])/1000)
                    if expect_probe and max(abs(gate.torques[0]-.1), abs(gate.torques[1]+.1)) > 1e-6:
                        probe_errors += 1
                else:
                    rejections[why] += 1
            # After transmission ends, lease expiration is normal shutdown, not a run fault.
            if time.perf_counter()-started < seconds:
                gate.expire(now_us())
            remaining = next_send-time.perf_counter()
            time.sleep(min(.001, max(0., remaining)) if time.perf_counter()-started < seconds else .001)
    except (EOFError, OSError) as exc:
        end_reason = str(exc)
    except KeyboardInterrupt:
        end_reason = "interrupted"
    finally:
        gate.torques = (0., 0.)
    elapsed = time.perf_counter()-started
    passed = (sent > 0 and accepted >= .95*sent and not rejections and not gate.expirations
              and not probe_errors and missed_ticks <= max(2, .05*sent)
              and end_reason == "duration_complete")
    return dict(test_passed=passed, mode="TEST_ONLY", motor_commands_sent=False,
                session_id=session, requested_seconds=seconds, elapsed_seconds=elapsed,
                requested_state_hz=100, measured_state_hz=sent/seconds,
                states_sent=sent, commands_received=received, commands_accepted=accepted,
                accepted_fraction=accepted/sent if sent else 0.,
                skipped_schedule_ticks=missed_ticks, rejection_reasons=dict(rejections),
                lease_expirations=gate.expirations, probe_value_errors=probe_errors,
                injected_fault_batches=injected, response_age_ms=dict(
                    p50=percentile(latencies, .5), p95=percentile(latencies, .95),
                    p99=percentile(latencies, .99), maximum=max(latencies, default=None)),
                end_reason=end_reason, parser=parser.stats,
                note="Age is measured on PC from state sample to accepted reply; clocks need not be synchronized. TCP results do not certify UART or robot control.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--serial", help="Instead of TCP: COMx or /dev/serial/by-id/...")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--inject-every", type=int, default=0, help="Every N states add noise, a bad-CRC packet and an old packet")
    parser.add_argument("--expect-probe", action="store_true", help="Check the server's default +0.1/-0.1 N.m probe values")
    parser.add_argument("--report", type=Path, default=Path("link-test-report.json"))
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0 or args.inject_every < 0:
        parser.error("Positive finite --seconds and nonnegative --inject-every required")
    try:
        channel = Channel.uart(args.serial, args.baud) if args.serial else Channel(
            sock=socket.create_connection((args.host, args.port), timeout=5))
        result = run_test(channel, seconds=args.seconds, inject_every=args.inject_every, expect_probe=args.expect_probe)
    except (OSError, EOFError, TimeoutError, ValueError) as exc:
        result = dict(test_passed=False, motor_commands_sent=False, error=str(exc))
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))
    raise SystemExit(0 if result["test_passed"] else 1)


if __name__ == "__main__":
    main()
