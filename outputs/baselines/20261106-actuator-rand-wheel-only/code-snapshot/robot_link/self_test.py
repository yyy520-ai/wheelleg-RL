"""Real localhost TCP tests, including corrupt traffic and an intentionally late peer."""
import argparse
import json
from pathlib import Path
import socket
import subprocess
import sys

from .client import run_test
from .transport import Channel


def scenario(name, *, seconds=3, extra=None, inject=0, expect_failure=False, output):
    command = [sys.executable, "-m", "robot_link.server", "--port", "0", "--once"] + (extra or [])
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True, encoding="utf-8")
    log = []
    try:
        while True:
            line = process.stdout.readline()
            log.append(line)
            if line.startswith("LISTENING "):
                port = json.loads(line.split(" ", 1)[1])["port"]
                break
            if not line:
                raise RuntimeError("Server did not start: " + "".join(log))
        result = run_test(Channel(sock=socket.create_connection(("127.0.0.1", port), timeout=5)),
                          seconds=seconds, inject_every=inject,
                          expect_probe=not extra and not expect_failure)
        tail, _ = process.communicate(timeout=10)
        log.append(tail)
        sessions = [json.loads(line[8:]) for line in "".join(log).splitlines() if line.startswith("SESSION ")]
        result["server"] = sessions[-1] if sessions else None
        if expect_failure:
            passed = (not result["test_passed"] and result["commands_accepted"] == 0
                      and result["rejection_reasons"].get("expired_state_reference", 0) > 0)
        else:
            passed = result["test_passed"]
            if inject:
                passed = passed and result["server"]["parser"]["crc_errors"] > 0
        result["scenario_passed"] = passed
        result["expected_late_reply_rejection"] = expect_failure
        (output/(name+".json")).write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(json.dumps({"scenario": name, "passed": passed, "age_ms": result["response_age_ms"]}), flush=True)
        return passed
    finally:
        if process.poll() is None:
            process.kill()
            process.communicate()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("outputs/robot-link/local-checks"))
    parser.add_argument("--with-onnx", type=Path, help="A trained run directory")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    passed = [scenario("probe", output=args.output),
              scenario("corrupt-and-duplicate", output=args.output, inject=10),
              scenario("late-replies", output=args.output, seconds=1,
                       extra=["--delay-ms", "50"], expect_failure=True)]
    if args.with_onnx:
        passed.append(scenario("onnx", output=args.output,
            extra=["--policy", "onnx", "--model", str(args.with_onnx/"deployment"/"policy.onnx"),
                   "--spec", str(args.with_onnx/"policy_spec.json")]))
    raise SystemExit(0 if all(passed) else 1)


if __name__ == "__main__":
    main()
