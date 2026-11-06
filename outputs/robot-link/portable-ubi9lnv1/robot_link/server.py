"""Pi-side TEST_ONLY endpoint; returns probe/zero/ONNX torque, never motor commands."""
import argparse
import json
from pathlib import Path
import socket
import time

from .protocol import (COMMAND, HELLO, HELLO_ACK, INVALID_STATE, POLICY_ERROR,
                       ROLE_LOWER, ROLE_UPPER, STATE, STOP, Frame, Parser,
                       check_hello, command_payload, decode_state, hello, newer, now_us)
from .transport import Channel


def make_policy(name, model=None, spec=None):
    if name == "probe":
        return lambda state: (.1, -.1)
    if name == "zero":
        return lambda state: (0., 0.)
    from robot_interface.observation import build_observation, load_spec
    from robot_interface.policy_runtime import PolicyRuntime
    root = Path(__file__).resolve().parents[1]
    settings = load_spec(spec or root/"policy_spec.json")
    runtime = PolicyRuntime(model or root/"policy.onnx", settings)

    def infer(state):
        _, torques = runtime.infer(build_observation(state, settings))
        return tuple(float(x) for x in torques)
    return infer


def serve_connection(channel, policy, *, delay_ms=0):
    parser = Parser()
    session, last_seq, sequence = None, None, 0
    last_state_at = time.perf_counter()
    stats = dict(states=0, commands=0, rejected=0, skipped_for_newer_state=0, stops=0)
    try:
        while True:
            frames = parser.feed(channel.receive())
            newest = None
            for frame in frames:
                if session is None:
                    if frame.kind != HELLO:
                        stats["rejected"] += 1
                        continue
                    check_hello(frame.payload, ROLE_LOWER)
                    session, last_seq = frame.session, frame.sequence
                    channel.send(Frame(HELLO_ACK, session, sequence, now_us(), hello(ROLE_UPPER)).encode())
                    sequence = (sequence + 1) & 0xFFFFFFFF
                    last_state_at = time.perf_counter()
                    continue
                if frame.kind != STATE or frame.session != session or not newer(frame.sequence, last_seq):
                    stats["rejected"] += 1
                    continue
                last_seq = frame.sequence
                if newest is not None:
                    stats["skipped_for_newer_state"] += 1
                newest = frame
            if newest is not None:
                stats["states"] += 1
                last_state_at = time.perf_counter()
                try:
                    state = decode_state(newest)
                except ValueError:
                    payload = command_payload(newest, mode=STOP, reason=INVALID_STATE)
                    stats["stops"] += 1
                else:
                    try:
                        torques = policy(state)
                        if delay_ms:
                            time.sleep(delay_ms / 1000)
                        payload = command_payload(newest, torques)
                    except Exception as exc:
                        print(json.dumps({"policy_error": str(exc)}), flush=True)
                        payload = command_payload(newest, mode=STOP, reason=POLICY_ERROR)
                        stats["stops"] += 1
                channel.send(Frame(COMMAND, session, sequence, now_us(), payload).encode())
                sequence = (sequence + 1) & 0xFFFFFFFF
                stats["commands"] += 1
                if stats["stops"]:
                    break
            if time.perf_counter() - last_state_at > (5 if session is None else .5):
                stats["end_reason"] = "no_valid_state_timeout"
                break
    except (EOFError, ConnectionError, OSError, ValueError) as exc:
        stats["end_reason"] = str(exc)
    finally:
        channel.close()
    stats["parser"] = parser.stats
    print("SESSION " + json.dumps(stats), flush=True)
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--serial", help="Instead of TCP: COMx or /dev/serial/by-id/...")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--policy", choices=("probe", "zero", "onnx"), default="probe")
    parser.add_argument("--model", type=Path)
    parser.add_argument("--spec", type=Path)
    parser.add_argument("--delay-ms", type=float, default=0, help="Test-only simulated computation delay")
    parser.add_argument("--once", action="store_true")
    args = parser.parse_args()
    if not 0 <= args.delay_ms <= 5000:
        parser.error("--delay-ms must be between 0 and 5000")
    policy = make_policy(args.policy, args.model, args.spec)
    if args.serial:
        serve_connection(Channel.uart(args.serial, args.baud), policy, delay_ms=args.delay_ms)
        return
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((args.host, args.port))
        listener.listen(1)
        listener.settimeout(1)
        print("LISTENING " + json.dumps({"host": args.host, "port": listener.getsockname()[1],
                                         "mode": "TEST_ONLY", "policy": args.policy}), flush=True)
        try:
            while True:
                try:
                    sock, address = listener.accept()
                except socket.timeout:
                    continue
                print("CONNECTED " + str(address), flush=True)
                serve_connection(Channel(sock=sock), policy, delay_ms=args.delay_ms)
                if args.once:
                    break
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
