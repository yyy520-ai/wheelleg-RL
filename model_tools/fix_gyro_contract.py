"""Bind the frozen v2 policy to true body gyro without changing its network.

Offline migration only. Historical directories are never overwritten, and the
workspace default spec changes only after all bounded validations pass.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shutil
import sys
import zipfile

import mujoco
import numpy as np
import onnx

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from robot_interface.observation import (  # noqa: E402
    BODY_GYRO_SCHEMA, CW_SCHEMA, build_observation, gyro_transform_digest,
    load_spec, state_from_mujoco, validate_gyro_preprocessing,
)
from robot_interface.policy_runtime import PolicyRuntime  # noqa: E402
from wheelleg_rl.env import WheelLegBalanceEnv, model_inputs  # noqa: E402

DEFAULT_SOURCE = ROOT / "outputs/wheelleg-ppo/20261101-motor-directions-v2"
DEFAULT_TARGET = ROOT / "outputs/wheelleg-ppo/20261102-body-gyro-v3"
DEFAULT_TELEMETRY = ROOT / "outputs/robot-link/telemetry-balance-20261102-01.zip"


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def dump(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2,
                                    allow_nan=False) + "\n", encoding="utf-8")


def frozen_model(path):
    xml, assets = model_inputs(str(path))
    return mujoco.MjModel.from_xml_string(xml, assets)


def legacy_state(model, data, previous_torque, sequence):
    """Explicitly reproduce the historical training adapter, never its new one."""
    state = state_from_mujoco(model, data, previous_torque, sequence)
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    velocity = np.zeros(6)
    mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, base, velocity, 1)
    state["gyro_body_rad_s"] = velocity[:3].tolist()
    return state


def derive_rotation(model):
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    if base < 0:
        raise ValueError("Frozen model has no base_link")
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, model.body_iquat[base])
    body_to_policy = rotation.reshape(3, 3).T.copy()
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    independent = data.ximat[base].reshape(3, 3).T @ data.xmat[base].reshape(3, 3)
    np.testing.assert_allclose(body_to_policy, independent, rtol=0, atol=2e-14)
    return body_to_policy


def graph_without_metadata(model):
    result = copy.deepcopy(model)
    del result.metadata_props[:]
    return result.SerializeToString()


def compare_observations(model, old_spec, new_spec, old_runtime, new_runtime):
    rng = np.random.default_rng(20261102)
    orientations = [(0, 0, 0), (15, -12, 47), (-18, 7, -123), (32, 28, 176)]
    gyros = [np.zeros(3)]
    gyros += [np.eye(3)[axis] * magnitude for axis in range(3)
              for magnitude in (-0.5, 0.5, -100, 100)]
    gyros += list(rng.normal(size=(24, 3)) * 3)
    gyros += list(rng.normal(size=(12, 3)) * 150)
    data = mujoco.MjData(model)
    max_obs = max_action = max_torque = max_gyro = 0.0
    clipped = 0
    for euler_deg in orientations:
        for gyro in gyros:
            mujoco.mj_resetDataKeyframe(model, data, 0)
            quaternion = np.zeros(4)
            mujoco.mju_euler2Quat(quaternion, np.deg2rad(euler_deg), "xyz")
            data.qpos[3:7] = quaternion
            data.qvel[3:6] = gyro
            mujoco.mj_forward(model, data)
            previous = rng.uniform(-2, 2, size=2)
            old_state = legacy_state(model, data, previous, 0)
            new_state = state_from_mujoco(model, data, previous, 0)
            expected = validate_gyro_preprocessing(new_spec) @ new_state["gyro_body_rad_s"]
            max_gyro = max(max_gyro, float(np.max(np.abs(expected - old_state["gyro_body_rad_s"]))))
            old_obs = build_observation(old_state, old_spec)
            new_obs = build_observation(new_state, new_spec)
            np.testing.assert_allclose(old_obs, new_obs, rtol=0, atol=1e-6)
            old_action, old_torque = old_runtime.infer(old_obs)
            new_action, new_torque = new_runtime.infer(new_obs)
            np.testing.assert_allclose(old_action, new_action, rtol=0, atol=2e-6)
            max_obs = max(max_obs, float(np.max(np.abs(old_obs - new_obs))))
            max_action = max(max_action, float(np.max(np.abs(old_action - new_action))))
            max_torque = max(max_torque, float(np.max(np.abs(old_torque - new_torque))))
            clipped += int(np.any(np.abs(old_obs[0, 3:6]) >= old_spec["observation_clip"]))
    if clipped == 0:
        raise AssertionError("Expected gyro clipping coverage")
    return {"cases": len(orientations) * len(gyros), "orientations_euler_xyz_deg": orientations,
            "all_three_axes_and_random_mixed_gyro": True, "clipped_cases": clipped,
            "max_raw_gyro_error_rad_s": max_gyro, "max_observation_error": max_obs,
            "max_action_error": max_action, "max_torque_error_nm": max_torque}


class HistoricalTrainingEnv(WheelLegBalanceEnv):
    def _obs(self):
        return build_observation(legacy_state(self.model, self.data,
                                             self.previous_torque, self.steps), self.policy_spec)[0]


def closed_loop(source, old_spec, new_spec, old_runtime, new_runtime):
    """Follow four old-policy trajectories, checking the new action at every step.

    Using the same physical states removes contact solver sensitivity as a
    confounder. Equality at every visited state preserves the trained controller.
    """
    results = []
    cases = [(-3, 0), (3, 0), (0, -0.5), (0, 0.5)]
    for pitch, pitch_rate in cases:
        env = HistoricalTrainingEnv(source / "model/robot.xml", source / "policy_spec.json",
                                    episode_seconds=3)
        try:
            old_obs, _ = env.reset(seed=11, options={"pitch_deg": pitch,
                                                   "roll_deg": 0, "pitch_rate_rad_s": pitch_rate})
            max_obs = max_action = max_torque = peak_pitch = 0.0
            while True:
                state = state_from_mujoco(env.model, env.data, env.previous_torque, env.steps)
                new_obs = build_observation(state, new_spec)
                np.testing.assert_allclose(old_obs[None, :], new_obs, rtol=0, atol=1e-6)
                old_action, old_torque = old_runtime.infer(old_obs[None, :])
                new_action, new_torque = new_runtime.infer(new_obs)
                np.testing.assert_allclose(old_action, new_action, rtol=0, atol=2e-6)
                max_obs = max(max_obs, float(np.max(np.abs(old_obs - new_obs[0]))))
                max_action = max(max_action, float(np.max(np.abs(old_action - new_action))))
                max_torque = max(max_torque, float(np.max(np.abs(old_torque - new_torque))))
                old_obs, _, terminated, truncated, info = env.step(old_action[0])
                peak_pitch = max(peak_pitch, abs(info.get("pitch_deg", 0)))
                if terminated or truncated:
                    break
            results.append({"initial_pitch_deg": pitch, "initial_pitch_rate_rad_s": pitch_rate,
                            "steps": env.steps, "duration_seconds": env.steps * env.dt,
                            "terminal_reason": info["reason"], "simulation_success": info["success"],
                            "peak_abs_pitch_deg": peak_pitch, "max_observation_error": max_obs,
                            "max_action_error": max_action, "max_torque_error_nm": max_torque})
        finally:
            env.close()
    return {"method": "same physical closed-loop states, historical action advances dynamics",
            "cases": results, "hardware_stability_proven": False}


def replay_telemetry(path, old_spec, new_spec, old_runtime, new_runtime):
    states = {}
    commands = []
    with zipfile.ZipFile(path) as archive:
        with archive.open("logs/ground.jsonl") as stream:
            for line in stream:
                row = json.loads(line)
                if row["kind"] == "full_state" and row.get("full"):
                    states[row["session"], row["sequence"], row["sample_time_us"]] = row
                elif row["kind"] == "command_sent" and row.get("mode") == 2:
                    commands.append(row)
    cycle = max(row["cycle"] for row in commands)
    commands = [row for row in commands if row["cycle"] == cycle]
    rows = []
    fields = ("quaternion_wxyz", "gyro_body_rad_s", "hip_position_rad", "hip_velocity_rad_s",
              "wheel_velocity_rad_s", "previous_wheel_torque_nm")
    max_logged_error = 0.0
    for command in commands:
        record = states[command["session"], command["reference_sequence"], command["reference_sample_us"]]
        full = record["full"]
        state = {name: full[name] for name in fields}
        state.update(schema="mc02_state_v1", joint_coordinate_convention="dm_cw_m3508_ccw_v2",
                     sequence=record["sequence"], sample_time_us=record["sample_time_us"],
                     imu_valid=bool(full["flags"] & 1),
                     fault_flags=full["dm_fault_mask"] | full["joint_fault_mask"])
        _, old_torque = old_runtime.infer(build_observation(state, old_spec))
        _, new_torque = new_runtime.infer(build_observation(state, new_spec))
        logged = np.asarray(command["wheel_torque_nm"])
        error = float(np.max(np.abs(old_torque - logged)))
        max_logged_error = max(max_logged_error, error)
        rows.append({"cycle_time_s": (command["host_monotonic_us"] - commands[0]["host_monotonic_us"]) / 1e6,
                     "reference_sequence": command["reference_sequence"],
                     "pitch_deg": float(np.rad2deg(full["rpy_rad"][1])),
                     "gyro_body_rad_s": full["gyro_body_rad_s"],
                     "old_incorrect_torque_right_left_nm": old_torque.tolist(),
                     "corrected_torque_right_left_nm": new_torque.tolist(),
                     "max_torque_change_nm": float(np.max(np.abs(new_torque - old_torque)))})
    # Reproducing the logged original command checks joins and replay semantics.
    if max_logged_error > 2e-5:
        raise AssertionError(f"Telemetry replay does not reproduce deployed actions: {max_logged_error}")
    changes = np.array([row["max_torque_change_nm"] for row in rows])
    last = [row for row in rows if row["cycle_time_s"] >= rows[-1]["cycle_time_s"] - 1.3]
    return {"archive": str(path), "archive_sha256": sha256(path), "cycle": cycle,
            "matched_commands": len(rows), "cycle_command_span_seconds": rows[-1]["cycle_time_s"],
            "max_original_replay_vs_logged_torque_error_nm": max_logged_error,
            "median_max_per_wheel_torque_change_nm": float(np.median(changes)),
            "p99_max_per_wheel_torque_change_nm": float(np.percentile(changes, 99)),
            "max_per_wheel_torque_change_nm": float(changes.max()),
            "last_1_3_seconds": last,
            "largest_change": rows[int(np.argmax(changes))],
            "interpretation": "Counterfactual single-step actions on identical recorded states; previous torque remains recorded. This is not a corrected closed-loop trajectory or proof of hardware stability."}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--target", type=Path, default=DEFAULT_TARGET)
    parser.add_argument("--telemetry", type=Path, default=DEFAULT_TELEMETRY)
    parser.add_argument("--keep-default-spec", action="store_true",
                        help="Generate and validate without updating robot_interface/policy_spec.json")
    args = parser.parse_args()
    source, target = args.source.resolve(), args.target.resolve()
    if target.exists():
        raise FileExistsError(f"Refusing to overwrite migration output: {target}")
    old_spec = load_spec(source / "policy_spec.json")
    if old_spec["observation_schema"] != CW_SCHEMA:
        raise ValueError("Only the frozen v2 motor-coordinate policy is supported")
    if old_spec != load_spec(source / "deployment/policy_spec.json"):
        raise ValueError("Source run and deployment policy specs differ")
    model = frozen_model(source / "model/robot.xml")
    body_to_policy = derive_rotation(model)
    provenance = {"source_run": str(source),
                  "model_sha256": sha256(source / "model/robot.xml"),
                  "onnx_sha256": sha256(source / "deployment/policy.onnx"),
                  "spec_sha256": sha256(source / "deployment/policy_spec.json"),
                  "checkpoint_sha256": sha256(source / "best_model.zip")}
    new_spec = copy.deepcopy(old_spec)
    new_spec.update(observation_schema=BODY_GYRO_SCHEMA,
                    stage="compatibility_adapter_no_retraining",
                    gyro_preprocessing={"input_frame": "base_link", "policy_frame": "legacy_base_inertial",
                                        "body_to_policy": body_to_policy.tolist()},
                    gyro_preprocessing_order="rotate true body gyro before observation scaling and clipping",
                    gyro_provenance=provenance)
    new_spec["observation_fields"][3:6] = ["gyro_policy_x", "gyro_policy_y", "gyro_policy_z"]
    validate_gyro_preprocessing(new_spec)
    digest = gyro_transform_digest(new_spec)
    target.mkdir(parents=True)
    deployment = target / "deployment"
    deployment.mkdir()
    shutil.copytree(source / "model", target / "model")
    shutil.copy2(source / "best_model.zip", target / "best_model.zip")
    shutil.copy2(ROOT / "robot_interface/policy_spec.json", target / "workspace-spec-before.json")
    for name in ("vertical-reference.json", "sample_state.json", "infer_sample.py"):
        shutil.copy2(source / "deployment" / name, deployment / name)
    shutil.copytree(ROOT / "robot_interface", deployment / "robot_interface",
                    ignore=shutil.ignore_patterns("__pycache__", "test_*.py"))
    dump(target / "policy_spec.json", new_spec)
    dump(deployment / "policy_spec.json", new_spec)
    dump(deployment / "robot_interface/policy_spec.json", new_spec)
    old_onnx = onnx.load(source / "deployment/policy.onnx")
    new_onnx = copy.deepcopy(old_onnx)
    metadata = {item.key: item.value for item in old_onnx.metadata_props}
    metadata.update(observation_schema=BODY_GYRO_SCHEMA, gyro_transform_sha256=digest,
                    purpose="trained_policy_body_gyro_compatibility_no_retraining",
                    source_onnx_sha256=provenance["onnx_sha256"],
                    source_model_sha256=provenance["model_sha256"])
    onnx.helper.set_model_props(new_onnx, metadata)
    onnx.checker.check_model(new_onnx)
    onnx.save(new_onnx, deployment / "policy.onnx")
    assert graph_without_metadata(old_onnx) == graph_without_metadata(new_onnx)
    assert sha256(target / "model/robot.xml") == provenance["model_sha256"]
    assert sha256(target / "best_model.zip") == provenance["checkpoint_sha256"]
    old_runtime = PolicyRuntime(source / "deployment/policy.onnx", old_spec)
    new_runtime = PolicyRuntime(deployment / "policy.onnx", new_spec)
    validation = {"status": "passed", "motor_commands_sent": False, "network_weights_changed": False,
                  "onnx_identical_except_metadata": True, "mujoco_version": mujoco.__version__,
                  "body_to_policy": body_to_policy.tolist(), "gyro_transform_sha256": digest,
                  "observation_equivalence": compare_observations(model, old_spec, new_spec, old_runtime, new_runtime),
                  "closed_loop": closed_loop(source, old_spec, new_spec, old_runtime, new_runtime)}
    replay = replay_telemetry(args.telemetry.resolve(), old_spec, new_spec, old_runtime, new_runtime)
    dump(target / "hardware-replay.json", replay)
    validation["hardware_replay"] = {key: value for key, value in replay.items() if key != "last_1_3_seconds"}
    dump(target / "validation.json", validation)
    config = json.loads((source / "config.json").read_text(encoding="utf-8"))
    config.update(source_run=str(source), requested_steps=0, gyro_contract_migration=True,
                  stage=new_spec["stage"], gyro_transform_sha256=digest,
                  source_provenance=provenance,
                  source_env_sha256=sha256(ROOT / "wheelleg_rl/env.py"))
    dump(target / "config.json", config)
    manifest = {"stage": new_spec["stage"], "observation_schema": BODY_GYRO_SCHEMA,
                "gyro_transform_sha256": digest, "source": provenance,
                "files": {"policy.onnx": sha256(deployment / "policy.onnx"),
                          "policy_spec.json": sha256(deployment / "policy_spec.json")},
                "validation_sha256": sha256(target / "validation.json"),
                "motor_commands_sent": False, "hardware_validation": "pending"}
    dump(deployment / "manifest.json", manifest)
    (deployment / "README.md").write_text(
        "# Body gyro compatibility deployment\n\n"
        "This v3 artifact corrects the input contract of the frozen trained v2 policy. "
        "No network nodes, weights, motor signs, torque scales or MCU protocol changed.\n\n"
        "Telemetry gyro remains base_link body-frame rad/s. The shared observation builder "
        "applies the model-specific body_to_policy rotation into the historical inertial "
        "principal-axis frame BEFORE scaling and clipping. Do not rotate telemetry upstream "
        "or apply the adapter twice. ONNX metadata binds the rotation digest to the spec.\n\n"
        "The PPO checkpoint is unchanged and must also use this v3 preprocessing when loaded. "
        "This is a compatibility adapter, not retraining in a new coordinate system.\n\n"
        "Run `python infer_sample.py` for offline inference. The parent directory contains "
        "validation.json and hardware-replay.json. Replay changes one input contract on "
        "recorded states; it does not demonstrate a stable corrected hardware trajectory. "
        "The limited simulation checks preserve historical behavior; controlled hardware "
        "validation is still pending.\n", encoding="utf-8")
    # Last mutation: never make an unvalidated artifact the workspace default.
    if not args.keep_default_spec:
        shutil.copy2(target / "policy_spec.json", ROOT / "robot_interface/policy_spec.json")
    print(json.dumps({"target": str(target), "manifest": manifest,
                      "observation_equivalence": validation["observation_equivalence"],
                      "closed_loop": validation["closed_loop"],
                      "hardware_replay_matched_commands": replay["matched_commands"],
                      "max_original_replay_vs_logged_torque_error_nm": replay["max_original_replay_vs_logged_torque_error_nm"],
                      "default_spec_updated": not args.keep_default_spec}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
