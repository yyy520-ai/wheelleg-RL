"""Meaningful interface checks: attitude convention, encoder scaling and invalid states."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_interface.observation import (BODY_GYRO_SCHEMA, CW_SCHEMA, action_to_torque,
    build_observation, gyro_transform_digest, load_spec, projected_gravity,
    state_from_mujoco, validate_gyro_preprocessing)
from robot_interface.policy_runtime import PolicyRuntime

ROOT = Path(__file__).resolve().parent
# Frozen V2 model base_link inertial axes, transposed to map body -> policy.
BODY_TO_POLICY = np.array([
    [0.9690056767065813, 0.04281138913929506, -0.24330060310320717],
    [0.04104953191784532, -0.9990812881225215, -0.012309169458946726],
    [-0.24360405259302703, 0.0019402792085465382, -0.9698728271669677],
])


class ObservationTests(unittest.TestCase):
    def setUp(self):
        self.spec = load_spec(ROOT / "policy_spec.json")
        self.state = json.loads((ROOT / "sample_state.json").read_text(encoding="utf-8"))

    def body_gyro_spec(self):
        spec = copy.deepcopy(self.spec)
        spec["observation_schema"] = BODY_GYRO_SCHEMA
        spec["gyro_preprocessing"] = {
            "input_frame": "base_link", "policy_frame": "legacy_base_inertial",
            "body_to_policy": BODY_TO_POLICY.tolist(),
        }
        return spec

    def test_gravity_frames(self):
        np.testing.assert_allclose(projected_gravity([1, 0, 0, 0]), [0, 0, -1])
        angle = np.deg2rad(10)
        q = [np.cos(angle/2), 0, np.sin(angle/2), 0]
        np.testing.assert_allclose(projected_gravity(q), [np.sin(angle), 0, -np.cos(angle)], atol=1e-8)
        np.testing.assert_allclose(projected_gravity(-np.array(q)), projected_gravity(q), atol=1e-8)
        # A pure yaw must not appear as roll/pitch to a gravity-based observation.
        np.testing.assert_allclose(projected_gravity([np.sqrt(.5), 0, 0, np.sqrt(.5)]), [0, 0, -1], atol=1e-8)

    def test_scaled_joint_and_previous_action(self):
        self.state["hip_position_rad"] = [.1, .2, .3, .4]
        self.state["wheel_velocity_rad_s"] = [20, -20]
        self.state["previous_wheel_torque_nm"] = [1.4, -2.8]
        obs = build_observation(self.state, self.spec)
        self.assertEqual(obs.shape, (1, 18))
        self.assertEqual(obs.dtype, np.float32)
        np.testing.assert_allclose(obs[0, 6:10], [.1, .2, .3, .4])
        np.testing.assert_allclose(obs[0, 14:18], [1, -1, .5, -1])

    def test_invalid_states_are_rejected(self):
        for name, value in [("fault_flags", 1), ("imu_valid", False),
                            ("quaternion_wxyz", [0, 0, 0, 0]),
                            ("gyro_body_rad_s", [0, float("nan"), 0]),
                            ("previous_wheel_torque_nm", [3.0, 0])]:
            state = copy.deepcopy(self.state)
            state[name] = value
            with self.subTest(name=name), self.assertRaises(ValueError):
                build_observation(state, self.spec)

    def test_output_scaling_and_nonfinite_rejection(self):
        np.testing.assert_allclose(action_to_torque(np.array([[.5, -2]], np.float32), self.spec), [1.4, -2.8])
        with self.assertRaises(ValueError):
            action_to_torque(np.array([[float("nan"), 0]], np.float32), self.spec)

    def test_runtime_demo_and_schema_mismatch(self):
        policy = PolicyRuntime(ROOT / "interface-demo.onnx", self.spec)
        action, torque = policy.infer(build_observation(self.state, self.spec))
        np.testing.assert_array_equal(action, np.zeros((1, 2), np.float32))
        np.testing.assert_array_equal(torque, np.zeros(2, np.float32))
        bad = dict(self.spec, observation_schema="incompatible_version")
        with self.assertRaises(ValueError):
            PolicyRuntime(ROOT / "interface-demo.onnx", bad)

    def test_full_gyro_rotation_preserves_state_and_other_channels(self):
        spec = self.body_gyro_spec()
        self.state["gyro_body_rad_s"] = [0.7, -1.3, 2.1]
        original = copy.deepcopy(self.state)
        actual = build_observation(self.state, spec)
        expected_gyro = (BODY_TO_POLICY @ np.array([0.7, -1.3, 2.1])) * np.array(spec["observation_scale"][3:6])
        np.testing.assert_allclose(actual[0, 3:6], expected_gyro, rtol=1e-6)
        self.assertEqual(self.state, original)
        legacy = build_observation(self.state, dict(spec, observation_schema=CW_SCHEMA))
        np.testing.assert_array_equal(actual[0, :3], legacy[0, :3])
        np.testing.assert_array_equal(actual[0, 6:], legacy[0, 6:])
        y_only_flip = np.array([0.7, 1.3, 2.1]) * np.array(spec["observation_scale"][3:6])
        self.assertGreater(np.linalg.norm(actual[0, 3:6] - y_only_flip), 0.5)

    def test_gyro_rotation_precedes_scaling_and_clipping(self):
        spec = self.body_gyro_spec()
        spec["observation_scale"][3:6] = [0.7, 0.2, 1.3]
        spec["observation_clip"] = 1.0
        gyro = np.array([20.0, 30.0, -8.0])
        self.state["gyro_body_rad_s"] = gyro.tolist()
        scales = np.array(spec["observation_scale"][3:6])
        actual = build_observation(self.state, spec)[0, 3:6]
        expected = np.clip((BODY_TO_POLICY @ gyro) * scales, -1, 1)
        np.testing.assert_allclose(actual, expected, atol=1e-7)
        wrong_order = np.clip(BODY_TO_POLICY @ np.clip(gyro * scales, -1, 1), -1, 1)
        self.assertGreater(np.linalg.norm(actual - wrong_order), 0.1)

    def test_invalid_gyro_contracts_are_rejected(self):
        invalid = {
            "missing": None,
            "shape": [[1, 0], [0, 1]],
            "nonfinite": [[float("nan"), 0, 0], [0, 1, 0], [0, 0, 1]],
            "nonorthogonal": [[1, 0.1, 0], [0, 1, 0], [0, 0, 1]],
            "reflection": [[1, 0, 0], [0, -1, 0], [0, 0, 1]],
        }
        for name, rotation in invalid.items():
            spec = self.body_gyro_spec()
            if rotation is None:
                spec.pop("gyro_preprocessing")
            else:
                spec["gyro_preprocessing"]["body_to_policy"] = rotation
            with self.subTest(name=name):
                with self.assertRaises(ValueError):
                    validate_gyro_preprocessing(spec)
                with self.assertRaises(ValueError):
                    build_observation(self.state, spec)
                with tempfile.TemporaryDirectory() as tmp:
                    path = Path(tmp) / "bad-spec.json"
                    path.write_text(json.dumps(spec), encoding="utf-8")
                    with self.assertRaises(ValueError):
                        load_spec(path)
        for field in ("input_frame", "policy_frame"):
            spec = self.body_gyro_spec()
            spec["gyro_preprocessing"][field] = "world"
            with self.subTest(field=field), self.assertRaises(ValueError):
                validate_gyro_preprocessing(spec)

    def test_runtime_binds_v3_to_gyro_digest(self):
        import onnx
        spec = self.body_gyro_spec()
        graph = onnx.load(ROOT / "interface-demo.onnx")
        metadata = {p.key: p.value for p in graph.metadata_props}
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "fixture.onnx"
            # Construct an explicit legacy fixture independently of the current demo.
            metadata["observation_schema"] = CW_SCHEMA
            metadata.pop("gyro_transform_sha256", None)
            onnx.helper.set_model_props(graph, metadata)
            onnx.save(graph, path)
            legacy_spec = dict(spec, observation_schema=CW_SCHEMA)
            legacy = PolicyRuntime(path, legacy_spec)
            _, torque = legacy.infer(build_observation(self.state, legacy_spec))
            np.testing.assert_array_equal(torque, np.zeros(2, np.float32))
            with self.assertRaisesRegex(ValueError, "observation schema"):
                PolicyRuntime(path, spec)
            metadata["observation_schema"] = BODY_GYRO_SCHEMA
            for digest in (None, "0" * 64, gyro_transform_digest(spec)):
                if digest is None:
                    metadata.pop("gyro_transform_sha256", None)
                else:
                    metadata["gyro_transform_sha256"] = digest
                onnx.helper.set_model_props(graph, metadata)
                onnx.save(graph, path)
                with self.subTest(digest=digest):
                    if digest == gyro_transform_digest(spec):
                        runtime = PolicyRuntime(path, spec)
                        _, torque = runtime.infer(build_observation(self.state, spec))
                        np.testing.assert_array_equal(torque, np.zeros(2, np.float32))
                    else:
                        with self.assertRaisesRegex(ValueError, "gyro preprocessing digest"):
                            PolicyRuntime(path, spec)
            changed = copy.deepcopy(spec)
            changed["gyro_preprocessing"]["body_to_policy"] = BODY_TO_POLICY.T.tolist()
            with self.assertRaisesRegex(ValueError, "gyro preprocessing digest"):
                PolicyRuntime(path, changed)

    def test_gyro_digest_is_canonical(self):
        spec = self.body_gyro_spec()
        reordered = copy.deepcopy(spec)
        reordered["gyro_preprocessing"] = dict(reversed(list(spec["gyro_preprocessing"].items())))
        self.assertEqual(gyro_transform_digest(spec), gyro_transform_digest(reordered))

    def test_mujoco_nonzero_attitude_gyro_is_body_frame(self):
        import mujoco
        names = ["1腿大腿_joint", "2腿大腿_joint", "3大腿_joint", "4大腿_joint",
                 "1腿轮_joint", "2腿轮_joint"]
        children = "".join(f'<body><joint name="{name}" axis="0 1 0"/>'
                           '<geom type="sphere" size="0.01" mass="0.01"/></body>' for name in names)
        model = mujoco.MjModel.from_xml_string(
            '<mujoco><custom><numeric name="motor_hardware_directions_v2" data="1"/></custom>'
            '<worldbody><body name="base_link"><freejoint/>'
            '<inertial pos="0 0 0" mass="1" diaginertia="1 1.2 1.4" '
            'quat="-0.003590313951878936 0.992214668304706 0.021129732238393737 -0.12268127836896364"/>'
            + children + '</body></worldbody></mujoco>')
        data = mujoco.MjData(model)
        quaternion = np.zeros(4)
        mujoco.mju_euler2Quat(quaternion, np.array([0.31, -0.42, 0.57]), "xyz")
        data.qpos[3:7] = quaternion
        base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        spec = self.body_gyro_spec()
        for axis in range(3):
            body_gyro = np.eye(3)[axis] * 0.5
            data.qvel[:] = 0
            data.qvel[3:6] = body_gyro
            mujoco.mj_forward(model, data)
            with self.subTest(axis=axis):
                state = state_from_mujoco(model, data, [0, 0], 1)
                np.testing.assert_allclose(state["gyro_body_rad_s"], body_gyro, atol=1e-12)
                world = np.zeros(6)
                local = np.zeros(6)
                mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, base, world, 0)
                mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, base, local, 1)
                self.assertGreater(np.linalg.norm(world[:3] - body_gyro), 0.1)
                self.assertGreater(np.linalg.norm(local[:3] - body_gyro), 0.1)
                np.testing.assert_allclose(local[:3], BODY_TO_POLICY @ body_gyro, atol=1e-12)
                obs = build_observation(state, spec)
                np.testing.assert_allclose(obs[0, 3:6], local[:3] * np.array(spec["observation_scale"][3:6]), atol=1e-8)

    def test_mujoco_adapter_uses_same_contract(self):
        import mujoco
        sys.path.insert(0, str(ROOT.parent / "model_tools"))
        from build_ground_scene import GROUND_TARGET
        from calibrate_mass import load_model
        model = load_model(GROUND_TARGET.read_text(encoding="utf-8"), GROUND_TARGET.parent)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        state = state_from_mujoco(model, data, [0, 0], 0)
        obs = build_observation(state, self.spec)
        np.testing.assert_allclose(obs[0, :3], [0, 0, -1], atol=1e-7)
        np.testing.assert_allclose(obs[0, 3:], np.zeros(15), atol=1e-7)


if __name__ == "__main__":
    unittest.main()
