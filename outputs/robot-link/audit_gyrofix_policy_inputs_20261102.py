"""Offline audit of v3 gyro deployment and local policy sensitivities.

No hardware access and no production-code changes. Local finite differences
and single-input counterfactuals are not additive causal contributions.
"""
import copy
import hashlib
import json
from pathlib import Path
import sys
import zipfile

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from robot_interface.observation import CW_SCHEMA, build_observation, load_spec, gyro_transform_digest
from robot_interface.policy_runtime import PolicyRuntime

ARCHIVE = ROOT / "outputs/robot-link/gyrofix-airtest-20261102-01.zip"
DEPLOYMENT = ROOT / "outputs/wheelleg-ppo/20261102-body-gyro-v3/deployment"
OUTPUT = ROOT / "outputs/robot-link/gyrofix-airtest-20261102-01-policy-audit.json"


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rpy_from_quaternion(q):
    w, x, y, z = np.array(q) / np.linalg.norm(q)
    return np.array([np.arctan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
                     np.arcsin(np.clip(2*(w*y-x*z), -1, 1)),
                     np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))])


def quaternion_from_rpy(rpy):
    cr, cp, cy = np.cos(np.asarray(rpy)/2)
    sr, sp, sy = np.sin(np.asarray(rpy)/2)
    return [cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy,
            cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy]


def state_from_record(record):
    full = record["full"]
    state = {name: full[name] for name in (
        "quaternion_wxyz", "gyro_body_rad_s", "hip_position_rad", "hip_velocity_rad_s",
        "wheel_velocity_rad_s", "previous_wheel_torque_nm")}
    state.update(schema="mc02_state_v1", joint_coordinate_convention="dm_cw_m3508_ccw_v2",
                 sequence=record["sequence"], sample_time_us=record["sample_time_us"],
                 imu_valid=bool(full["flags"] & 1),
                 fault_flags=full["dm_fault_mask"] | full["joint_fault_mask"])
    return state


def common(values):
    return (float(values[1])-float(values[0]))/2


def summarize(values):
    a = np.asarray(values)
    return {"min": float(a.min()), "median": float(np.median(a)),
            "p99": float(np.percentile(a, 99)), "max": float(a.max())}


def main():
    records, commands, launch = {}, [], None
    with zipfile.ZipFile(ARCHIVE) as archive:
        with archive.open("logs/ground.jsonl") as stream:
            for line in stream:
                row = json.loads(line)
                if row["kind"] == "launch":
                    launch = row
                elif row["kind"] == "full_state" and row.get("full"):
                    records[row["session"], row["sequence"], row["sample_time_us"]] = row
                elif row["kind"] == "command_sent" and row.get("mode") == 2:
                    commands.append(row)
    spec = load_spec(DEPLOYMENT / "policy_spec.json")
    runtime = PolicyRuntime(DEPLOYMENT / "policy.onnx", spec)
    bypass_spec = copy.deepcopy(spec)
    bypass_spec["observation_schema"] = CW_SCHEMA
    hashes = {name: sha256(DEPLOYMENT / name) for name in ("policy.onnx", "policy_spec.json")}
    assert hashes == launch["policy_hashes"]
    assert gyro_transform_digest(spec) == launch["gyro_transform_sha256"]
    times, states, fulls, errors, bypass_errors = [], [], [], [], []
    for command in commands:
        record = records[command["session"], command["reference_sequence"], command["reference_sample_us"]]
        state = state_from_record(record)
        actual = np.asarray(command["wheel_torque_nm"])
        _, replayed = runtime.infer(build_observation(state, spec))
        _, bypassed = runtime.infer(build_observation(state, bypass_spec))
        times.append((command["host_monotonic_us"]-commands[0]["host_monotonic_us"])/1e6)
        states.append(state)
        fulls.append(record["full"])
        errors.append(float(np.max(np.abs(replayed-actual))))
        bypass_errors.append(float(np.max(np.abs(bypassed-actual))))
    assert max(errors) <= 2e-5
    times = np.array(times)
    pitch = np.array([rpy_from_quaternion(s["quaternion_wxyz"])[1] for s in states])
    gyro = np.array([s["gyro_body_rad_s"][1] for s in states])
    speed = np.array([common(s["wheel_velocity_rad_s"]) for s in states])
    torque = np.array([common(c["wheel_torque_nm"]) for c in commands])
    wheels = np.array([s["wheel_velocity_rad_s"] for s in states])

    def predict(state):
        _, values = runtime.infer(build_observation(state, spec))
        return common(values)

    def with_value(state, variable, value):
        changed = copy.deepcopy(state)
        if variable == "pitch_rad":
            angles = rpy_from_quaternion(state["quaternion_wxyz"])
            angles[1] = value
            changed["quaternion_wxyz"] = quaternion_from_rpy(angles)
        elif variable == "gyro_y_rad_s":
            changed["gyro_body_rad_s"][1] = value
        elif variable == "common_wheel_speed_rad_s":
            differential = sum(state["wheel_velocity_rad_s"])/2
            changed["wheel_velocity_rad_s"] = [differential-value, differential+value]
        else:
            raise ValueError(variable)
        return changed

    selected = {}

    def select(label, index):
        selected.setdefault(int(index), []).append(label)

    def nearest(t):
        return int(np.argmin(np.abs(times-t)))

    for t in (0, 0.5, 1, 2, 5, 10, 15):
        select(f"time_{t}_s", nearest(t))
    moving = np.flatnonzero(np.max(np.abs(wheels), axis=1) > 1)
    if len(moving):
        select("first_wheel_above_1_rad_s", moving[0])
    peaks = {
        "positive_common_speed_peak": np.argmax(speed),
        "negative_common_speed_peak": np.argmin(speed),
        "largest_abs_individual_wheel_speed": np.unravel_index(np.argmax(np.abs(wheels)), wheels.shape)[0],
        "positive_pitch_peak": np.argmax(pitch),
        "negative_pitch_peak": np.argmin(pitch),
        "positive_gyro_y_peak": np.argmax(gyro),
        "negative_gyro_y_peak": np.argmin(gyro),
        "positive_common_torque_peak": np.argmax(torque),
        "negative_common_torque_peak": np.argmin(torque),
    }
    for label, index in peaks.items():
        select(label, index)
    for label in ("negative_common_speed_peak", "positive_pitch_peak",
                  "negative_pitch_peak", "largest_abs_individual_wheel_speed"):
        peak_time = times[peaks[label]]
        select(label+"_minus_0_1s", nearest(peak_time-0.1))
        select(label+"_plus_0_1s", nearest(peak_time+0.1))

    samples = []
    for i in sorted(selected):
        state = states[i]
        base = predict(state)
        derivatives = {}
        for name, value, epsilon in (("pitch_rad", pitch[i], np.deg2rad(0.25)),
                                     ("gyro_y_rad_s", gyro[i], 0.05),
                                     ("common_wheel_speed_rad_s", speed[i], 0.5)):
            plus = predict(with_value(state, name, value+epsilon))
            minus = predict(with_value(state, name, value-epsilon))
            half_plus = predict(with_value(state, name, value+epsilon/2))
            half_minus = predict(with_value(state, name, value-epsilon/2))
            zero = predict(with_value(state, name, 0))
            derivatives[name] = {"current_value": float(value), "epsilon": float(epsilon),
                                 "central_derivative_nm_per_unit": (plus-minus)/(2*epsilon),
                                 "half_step_derivative_nm_per_unit": (half_plus-half_minus)/epsilon,
                                 "torque_at_minus_epsilon_nm": minus, "torque_at_plus_epsilon_nm": plus,
                                 "torque_if_only_this_input_zeroed_nm": zero,
                                 "actual_minus_zeroed_nm": base-zero}
        samples.append({"labels": selected[i], "time_since_first_run_s": float(times[i]),
                        "reference_sequence": commands[i]["reference_sequence"],
                        "pitch_deg": float(np.rad2deg(pitch[i])), "gyro_y_rad_s": float(gyro[i]),
                        "wheel_speed_right_left_rad_s": state["wheel_velocity_rad_s"],
                        "common_wheel_speed_rad_s": float(speed[i]),
                        "torque_right_left_nm": commands[i]["wheel_torque_nm"],
                        "common_forward_torque_nm": base,
                        "previous_torque_right_left_nm": state["previous_wheel_torque_nm"],
                        "hip_position_rad": state["hip_position_rad"],
                        "local_response": derivatives})
    output = {
        "archive": str(ARCHIVE), "archive_sha256": sha256(ARCHIVE), "policy_hashes": hashes,
        "gyro_transform_sha256": gyro_transform_digest(spec),
        "run_commands": len(commands), "command_span_s": float(times[-1]),
        "join": "command(session, reference_sequence, reference_sample_us) to FULL(session, sequence, sample_time_us)",
        "replay_max_per_wheel_error_nm": summarize(errors),
        "all_commands_bit_exact": max(errors) == 0,
        "omitting_gyro_adapter_max_per_wheel_error_nm": summarize(bypass_errors),
        "omitting_adapter_commands_above_1e_4_nm_error": int(np.count_nonzero(np.asarray(bypass_errors)>1e-4)),
        "ranges": {"pitch_deg": summarize(np.rad2deg(pitch)), "gyro_y_rad_s": summarize(gyro),
                   "common_wheel_speed_rad_s": summarize(speed),
                   "right_wheel_speed_rad_s": summarize(wheels[:, 0]),
                   "left_wheel_speed_rad_s": summarize(wheels[:, 1]),
                   "common_forward_torque_nm": summarize(torque)},
        "finite_difference_contract": {
            "common_forward_torque_nm": "(left_torque - right_torque) / 2",
            "common_wheel_speed_rad_s": "(left_speed - right_speed) / 2; shaft angular speed, not chassis translation speed",
            "pitch_perturbation": "Euler ZYX pitch changes while roll and yaw are held fixed; quaternion rebuilt",
            "gyro_perturbation": "body gyro_y only changes; full v3 rotation is applied before inference",
            "wheel_perturbation": "right-=delta, left+=delta; differential (left+right)/2 preserved",
            "other_inputs": "Recorded previous torque, all joint states and remaining inputs held fixed",
            "units": "N m per rad for pitch; N m per (rad/s) for body gyro_y and common wheel speed",
            "local_gain_is_not_additive_contribution": True,
            "zeroed_input_counterfactuals_are_not_additive": True,
        },
        "samples": samples,
        "limits": ["No target wheel velocity exists in this torque policy.",
                   "An air-supported body does not follow the trained wheel-ground/body dynamics.",
                   "These are local network derivatives and fixed-state counterfactuals, not measured plant gains or independent causal contributions.",
                   "Do not infer ground stability or a safe gain adjustment from this audit alone."],
        "motor_commands_sent_by_audit": False,
    }
    OUTPUT.write_text(json.dumps(output, ensure_ascii=False, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    print(json.dumps({k:v for k,v in output.items() if k not in ("samples", "limits")}, ensure_ascii=False, indent=2))
    for sample in samples:
        slopes = [sample["local_response"][key]["central_derivative_nm_per_unit"] for key in
                  ("pitch_rad", "gyro_y_rad_s", "common_wheel_speed_rad_s")]
        deltas = [sample["local_response"][key]["actual_minus_zeroed_nm"] for key in
                  ("pitch_rad", "gyro_y_rad_s", "common_wheel_speed_rad_s")]
        print(json.dumps({"labels":sample["labels"], "time_s":sample["time_since_first_run_s"],
                          "pitch_deg":sample["pitch_deg"], "gyro_y":sample["gyro_y_rad_s"],
                          "speed":sample["common_wheel_speed_rad_s"], "torque":sample["common_forward_torque_nm"],
                          "slopes_pitch_gyro_speed":slopes, "actual_minus_single_zeroed_pitch_gyro_speed":deltas}))


if __name__ == "__main__":
    main()
