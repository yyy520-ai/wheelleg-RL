"""Offline V4 balance-log summary. Never opens UART or sends motor commands."""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path

import numpy as np


def dominant_frequency(times, values):
    """A pitch spectral peak in 2–20 Hz; refuse to interpolate long missing intervals."""
    if len(times) < 200 or times[-1] - times[0] < 2:
        return None
    intervals = np.diff(times)
    if np.any(intervals <= 0) or np.max(intervals) > .05:
        return None
    dt = float(np.median(intervals))
    grid = np.arange(times[0], times[-1], dt)
    y = np.interp(grid, times, values)
    y = (y - np.mean(y)) * np.hanning(len(y))
    power = np.abs(np.fft.rfft(y)) ** 2
    freq = np.fft.rfftfreq(len(y), dt)
    band = (freq >= 2) & (freq <= 20)
    if not band.any() or np.max(power[band]) < 1e-12:
        return None
    return float(freq[band][np.argmax(power[band])])


def read_log(path):
    events, launch = [], -1
    for number, line in enumerate(Path(path).open(encoding="utf-8"), 1):
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except json.JSONDecodeError as exc:
            raise ValueError(f"Incomplete/invalid JSON at line {number}; copy the complete log") from exc
        if row.get("kind") == "launch":
            launch += 1
        events.append((launch, row))
    return events


def summarize(events, *, settle_seconds=2.0, torque_cap=None):
    groups = defaultdict(list)
    launches = {}
    for launch, row in events:
        if row.get("kind") == "launch":
            launches[launch] = row
        if row.get("kind") == "command_sent" and row.get("mode") == 2:
            groups[(launch, row.get("session"), row.get("cycle", 0))].append(row)
    if not groups:
        raise ValueError("No RUN commands found; this tool expects a ground-control RUN log")
    results, traces = [], []
    for (launch, session, cycle), commands in groups.items():
        meta = launches.get(launch, {})
        cap = torque_cap if torque_cap is not None else meta.get("torque_limit_nm")
        if cap is None or not np.isfinite(cap) or cap <= 0:
            raise ValueError("No valid torque cap in launch metadata; specify --torque-cap")
        stamps = np.array([r["host_monotonic_us"] for r in commands], dtype=np.float64)
        if len(stamps) > 1 and np.any(np.diff(stamps) <= 0):
            raise ValueError("RUN timestamps are not strictly increasing within one session/cycle")
        t0, last = stamps[0], stamps[-1]
        t = (stamps - t0) / 1e6
        torque = np.array([r["wheel_torque_nm"] for r in commands], dtype=float)
        if torque.shape != (len(commands), 2) or not np.isfinite(torque).all():
            raise ValueError("Expected two finite wheel torque requests per RUN command")
        full = [r for index, r in events if index == launch and r.get("kind") == "full_state"
                and r.get("session") == session and r.get("processing_status") == "accepted"
                and t0 <= r["host_monotonic_us"] <= last and r.get("full")]
        ft = np.array([(r["host_monotonic_us"] - t0) / 1e6 for r in full])
        pitch = np.rad2deg([r["full"]["rpy_rad"][1] for r in full])
        speeds = np.array([r["full"]["wheel_velocity_rad_s"] for r in full])
        if not np.isfinite(pitch).all() or not np.isfinite(speeds).all():
            raise ValueError("Non-finite pitch or wheel velocity in accepted FULL records")
        settled = t >= settle_seconds
        settled_full = ft >= settle_seconds
        infer = [r["infer_ms"] for r in commands if r.get("infer_ms") is not None]
        if infer and not np.isfinite(infer).all():
            raise ValueError("Non-finite inference time")
        next_starts = [records[0]["host_monotonic_us"] for key, records in groups.items()
                       if key[0] == launch and records[0]["host_monotonic_us"] > last]
        stop_boundary = min(next_starts) if next_starts else float("inf")
        later = [r for index, r in events if index == launch
                 and r.get("host_monotonic_us", -1) >= last]
        stop = next((r for r in later if r.get("kind") == "stop_end"
                     and r["host_monotonic_us"] < stop_boundary), None)
        end = next((r for r in later if r.get("kind") == "end"), None)
        periods = np.diff(t) * 1000
        result = {
            "launch_index": launch, "session": session, "cycle": cycle,
            "release": meta.get("release"), "recorded_utc": meta.get("utc"),
            "policy_hashes": meta.get("policy_hashes"), "RUN_commands_written": len(commands),
            "command_span_seconds": float(t[-1]), "torque_request_cap_nm": float(cap),
            "settle_seconds_excluded": settle_seconds,
            "command_interval_median_ms": float(np.median(periods)) if len(periods) else None,
            "command_interval_max_ms": float(np.max(periods)) if len(periods) else None,
            "inference_median_ms": float(np.median(infer)) if infer else None,
            "request_saturation_fraction_right_left":
                np.mean(np.abs(torque[settled]) >= .99 * cap, axis=0).tolist() if settled.any() else None,
            "full_samples_in_command_window": len(full),
            "pitch_rms_deg": float(np.sqrt(np.mean(pitch ** 2))) if len(full) else None,
            "settled_pitch_p05_p95_deg": np.percentile(pitch[settled_full], [5, 95]).tolist()
                if settled_full.any() else None,
            "settled_pitch_dominant_2_20hz": dominant_frequency(ft[settled_full], pitch[settled_full]),
            "max_abs_wheel_speed_rad_s": float(np.max(np.abs(speeds))) if len(full) else None,
            "imu_age_max_ms": max(r["full"]["imu_age_ms"] for r in full) if full else None,
            "zero_quaternion_samples": sum(not any(r["full"]["quaternion_wxyz"]) for r in full) if full else None,
            "stop_reason": stop.get("reason") if stop else None,
            "outputs_disabled_observed": stop.get("outputs_disabled_observed") if stop else None,
            "launch_exit_reason": end.get("exit_reason") if end else None,
            "launch_fault": end.get("fault") if end else None,
            "complete_launch_end_record_found": end is not None,
        }
        results.append(result)
        traces.append((t, torque, ft, pitch, speeds, cap))
    return results, traces


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--output-dir", type=Path, required=True, help="A new directory for this analysis")
    parser.add_argument("--settle-seconds", type=float, default=2)
    parser.add_argument("--torque-cap", type=float, help="Override the recorded cap for analysis only")
    args = parser.parse_args()
    if not np.isfinite(args.settle_seconds) or args.settle_seconds < 0:
        parser.error("--settle-seconds must be finite and nonnegative")
    events = read_log(args.log)
    rows, traces = summarize(events, settle_seconds=args.settle_seconds, torque_cap=args.torque_cap)
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {"source_log": str(args.log.resolve()),
              "source_sha256": hashlib.sha256(args.log.read_bytes()).hexdigest(),
              "motor_commands_sent_by_analysis": False,
              "definitions": {
                  "duration": "First to last host RUN write; not independently verified free balance time",
                  "saturation": "Request >=99% of cap after excluding first settle_seconds; not measured motor torque",
                  "frequency": "Hann-window pitch spectral peak in 2–20 Hz; not a mechanical root-cause diagnosis",
                  "position": "No external position reference; this tool does not certify physical drift",
                  "stop": "Observed MCU output disable in the log; not an independent physical stop confirmation",
              }, "runs": rows}
    (args.output_dir / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    for index, (row, trace) in enumerate(zip(rows, traces), 1):
        t, torque, ft, pitch, speeds, cap = trace
        fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
        axes[0].plot(ft, pitch, linewidth=.6)
        axes[0].set_ylabel("Pitch (deg)")
        axes[1].plot(t, torque[:, 0], label="right request", linewidth=.5)
        axes[1].plot(t, torque[:, 1], label="left request", linewidth=.5, alpha=.7)
        axes[1].axhline(cap, color="grey", linestyle="--")
        axes[1].axhline(-cap, color="grey", linestyle="--")
        axes[1].set_ylabel("Requested torque (Nm)")
        axes[1].legend(loc="upper right")
        if len(ft):
            axes[2].plot(ft, speeds[:, 0], label="right", linewidth=.5)
            axes[2].plot(ft, speeds[:, 1], label="left", linewidth=.5, alpha=.7)
            axes[2].legend(loc="upper right")
        axes[2].set_ylabel("Wheel speed (rad/s)")
        axes[2].set_xlabel("Seconds since first RUN write")
        for ax in axes:
            ax.grid(alpha=.2)
        fig.suptitle(f"{row['release']} | session {row['session']} | cycle {row['cycle']}")
        fig.tight_layout()
        fig.savefig(args.output_dir / f"run-{index:02d}.png", dpi=140)
        plt.close(fig)
    print(json.dumps({"output": str(args.output_dir), "runs": rows}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
