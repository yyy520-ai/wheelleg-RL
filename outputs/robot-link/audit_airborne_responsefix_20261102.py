"""Offline source/replay/freshness audit of the first limited airborne run."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
import zipfile

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from robot_interface.observation import load_spec, build_observation
from robot_interface.policy_runtime import PolicyRuntime

ARCHIVE = ROOT / "outputs/robot-link/airborne-responsefix-test-20261102-01.zip"
POLICY = ROOT / "outputs/wheelleg-ppo/20261102-body-gyro-v3/deployment"
OUTPUT = ROOT / "outputs/robot-link/airborne-responsefix-test-20261102-01-audit.json"


def stats(values):
    a = np.asarray(values, dtype=float)
    return {"min": float(a.min()), "median": float(np.median(a)),
            "p99": float(np.percentile(a, 99)), "max": float(a.max())}


def packet_state(record):
    f = record["full"]
    result = {k: f[k] for k in ("quaternion_wxyz", "gyro_body_rad_s", "hip_position_rad",
                               "hip_velocity_rad_s", "wheel_velocity_rad_s", "previous_wheel_torque_nm")}
    result.update(schema="mc02_state_v1", joint_coordinate_convention="dm_cw_m3508_ccw_v2",
                  sequence=record["sequence"], sample_time_us=record["sample_time_us"],
                  imu_valid=bool(f["flags"] & 1), fault_flags=f["dm_fault_mask"] | f["joint_fault_mask"])
    return result


def feedback_summary(rows):
    full = [r["full"] for r in rows]
    rpy = np.rad2deg([f["rpy_rad"] for f in full])
    gyro = np.array([f["gyro_body_rad_s"] for f in full])
    velocity = np.array([f["wheel_velocity_rad_s"] for f in full])
    history = np.array([f["previous_wheel_torque_nm"] for f in full])
    return {
        "frames": len(rows),
        "host_record_span_s": (rows[-1]["host_monotonic_us"]-rows[0]["host_monotonic_us"])/1e6,
        "roll_deg": stats(rpy[:, 0]), "pitch_deg": stats(rpy[:, 1]),
        "gyro_body_abs_max_xyz_rad_s": np.abs(gyro).max(axis=0).tolist(),
        "wheel_abs_max_right_left_rad_s": np.abs(velocity).max(axis=0).tolist(),
        "history_abs_max_right_left_nm": np.abs(history).max(axis=0).tolist(),
        "flags_counts": dict(Counter(hex(f["flags"]) for f in full)),
        "wheel_output_enabled_frames": sum(bool(f["flags"] & 8) for f in full),
        "hip_output_enabled_frames": sum(bool(f["flags"] & 4) for f in full),
        "nonzero_history_frames": int(np.count_nonzero(np.any(history != 0, axis=1))),
        "faulted_frames": sum(bool(f["dm_fault_mask"] or f["joint_fault_mask"]) for f in full),
        "unique_quaternions": len(set(tuple(f["quaternion_wxyz"]) for f in full)),
        "adjacent_identical_quaternions": sum(a["quaternion_wxyz"] == b["quaternion_wxyz"] for a,b in zip(full,full[1:])),
        "unique_gyro_vectors": len(set(tuple(f["gyro_body_rad_s"]) for f in full)),
        "imu_age_ms_counts": dict(Counter(f["imu_age_ms"] for f in full)),
        "snapshot_age_ms_counts": dict(Counter(f["snapshot_age_ms"] for f in full)),
        "wheel_age_ms": stats(np.array([f["wheel_age_ms"] for f in full]).ravel()),
        "wheel_command_age_ms": stats(np.array([f["wheel_command_age_ms"] for f in full]).ravel()),
        "sample_delta_ms": stats(np.diff([r["sample_time_us"] for r in rows])/1000),
        "feedback_sequence_delta": stats(np.diff([f["feedback_sequence"] for f in full])),
        "nonincreasing_sample_timestamps": int(np.count_nonzero(np.diff([r["sample_time_us"] for r in rows]) <= 0)),
    }


def main():
    with zipfile.ZipFile(ARCHIVE) as archive:
        rows = [json.loads(line) for line in archive.open("logs/ground.jsonl")]
    launch = next(r for r in rows if r["kind"] == "launch")
    end = next(r for r in rows if r["kind"] == "end")
    fulls = [r for r in rows if r["kind"] == "full_state"]
    commands = [r for r in rows if r["kind"] == "command_sent" and r["mode"] == 2]
    by_source = {(r["session"],r["sequence"],r["sample_time_us"]):r for r in fulls}
    sources = [by_source[c["session"],c["reference_sequence"],c["reference_sample_us"]] for c in commands]
    for command, source in zip(commands,sources):
        assert source["processing_status"] == "accepted" and source["decode_error"] is None
        assert (command["mode_epoch"],command["zero_epoch"]) == (source["full"]["mode_epoch"],source["full"]["zero_epoch"])
        assert not source["run_abort_reason"]
    spec = load_spec(POLICY / "policy_spec.json")
    runtime = PolicyRuntime(POLICY / "policy.onnx", spec)
    hashes = {name:hashlib.sha256((POLICY/name).read_bytes()).hexdigest() for name in ("policy.onnx","policy_spec.json")}
    assert hashes == launch["policy_hashes"]
    errors = []
    for c,s in zip(commands,sources):
        _, raw = runtime.infer(build_observation(packet_state(s),spec))
        errors.append(np.max(np.abs(raw-np.array(c["raw_policy_torque_nm"]))))
    wire = np.array([c["wheel_torque_nm"] for c in commands])
    raw = np.array([c["raw_policy_torque_nm"] for c in commands])
    limited = np.array([c["limited_wheel_torque_nm"] for c in commands])
    t = (np.array([c["host_monotonic_us"] for c in commands])-commands[0]["host_monotonic_us"])/1e6
    previous = np.vstack([np.zeros(2),wire[:-1]])
    target = np.clip(raw,-.8,.8)
    delta = wire-previous
    estimated_dt = np.r_[.01,np.minimum(np.diff(t),.02)]
    overshoot = np.maximum(np.minimum(previous,target)-wire,wire-np.maximum(previous,target))
    # Per-command logs do not carry prepare/send clock values. All-frame slew
    # checks use recorded command intervals; exact dt is available in snapshots.
    snapshot_errors = []
    indices = {c["reference_sequence"]:i for i,c in enumerate(commands)}
    for row in rows:
        if row["kind"] != "snapshot" or not row.get("last_inference"):
            continue
        inference = row["last_inference"]
        i = indices.get(inference["reference_sequence"])
        if i is None:
            continue
        step = .5*inference["torque_slew_dt_s"]
        expected = np.minimum(previous[i]+step,np.maximum(previous[i]-step,target[i])).astype(np.float32)
        snapshot_errors.append(float(np.max(np.abs(expected-wire[i]))))
    matched_target = np.all(wire == raw,axis=1)
    following_peak = np.flatnonzero(matched_target)
    stop_begin = next(r for r in rows if r["kind"] == "stop_begin")
    stop_end = next(r for r in rows if r["kind"] == "stop_end")
    first_wheel_enabled = next(r for r in sources if r["full"]["flags"] & 8)
    histories = np.array([r["full"]["previous_wheel_torque_nm"] for r in sources])
    first_history = np.flatnonzero(np.any(histories != 0,axis=1))[0]
    result = {
        "archive":str(ARCHIVE),"archive_sha256":hashlib.sha256(ARCHIVE.read_bytes()).hexdigest(),
        "policy_hashes":hashes,"run_commands":len(commands),"run_command_span_s":float(t[-1]),
        "all_source_joins_and_epochs_valid":True,"raw_policy_replay_max_per_wheel_error_nm":stats(errors),
        "wire_equals_logged_limited":bool(np.array_equal(wire,limited)),
        "raw_abs_peak_right_left_nm":np.abs(raw).max(axis=0).tolist(),
        "wire_abs_peak_right_left_nm":np.abs(wire).max(axis=0).tolist(),
        "limiter":{
            "first_wire_torque_right_left_nm":wire[0].tolist(),
            "cap_active_commands":int(np.count_nonzero(np.any(np.abs(raw)>.8,axis=1))),
            "raw_equals_wire_commands":int(matched_target.sum()),
            "first_raw_equals_wire_at_s":float(t[following_peak[0]]) if len(following_peak) else None,
            "max_step_nm":float(np.abs(delta).max()),
            "max_step_minus_half_command_interval_nm":float(np.max(np.abs(delta)-.5*estimated_dt[:,None])),
            "max_overshoot_past_previous_or_target_nm":float(np.maximum(0,overshoot).max()),
            "snapshot_exact_dt_checks":len(snapshot_errors),
            "snapshot_exact_dt_max_wire_replay_error_nm":max(snapshot_errors),
            "limitation":"Exact prepare-to-last-send dt is not logged on every command; full-run slew bound uses command-record intervals, while available snapshots permit exact replay.",
        },
        "run_source_feedback":feedback_summary(sources),"entire_log_feedback":feedback_summary(fulls),
        "source_receive_to_command_record_ms":stats([(c["host_monotonic_us"]-s["host_receive_monotonic_us"])/1000 for c,s in zip(commands,sources)]),
        "first_enabled_source_time_from_first_command_ms":(first_wheel_enabled["host_monotonic_us"]-commands[0]["host_monotonic_us"])/1000,
        "first_nonzero_history_source_time_from_first_command_ms":(sources[first_history]["host_monotonic_us"]-commands[0]["host_monotonic_us"])/1000,
        "stop":{"reason":end["exit_reason"],"fault":end["fault"],"outputs_disabled_observed":stop_end["outputs_disabled_observed"],
                "begin_to_confirmation_ms":(stop_end["host_monotonic_us"]-stop_begin["host_monotonic_us"])/1000},
        "parser":end["parser"],
        "findings":[
            "Raw policy actions replay exactly from each referenced FULL; the limited actions are those written to the wire.",
            "The 0.8 Nm cap never binds. Only the initial ramp and small fast changes are slew-limited; low torque mainly reflects the recorded near-level state.",
            "After the initial two source frames, wheel-enable flags remain on and nonzero MCU command history is present; no fault mask or persistent output-inhibit indication appears during RUN.",
            "MCU history is command history, not measured motor current/torque or per-command acknowledgement.",
            "Both the run and entire recording show only a small pitch range. Quaternion samples are distinct and reported IMU ages remain 0/1 ms; there is no repeated-frame or timestamp-stall evidence.",
            "These logs cannot establish whether the operator moved the IMU-bearing body outside the logged interval or whether the mechanical frame/IMU attachment matches the intended body.",
        ],
        "motor_commands_sent_by_audit":False,
    }
    assert max(errors) == 0 and np.array_equal(wire,limited)
    assert max(snapshot_errors) == 0
    OUTPUT.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__ == "__main__":
    main()
