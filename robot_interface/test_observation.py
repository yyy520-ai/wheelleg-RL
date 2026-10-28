"""Meaningful interface checks: attitude convention, encoder scaling and invalid states."""
import copy
import json
from pathlib import Path
import sys
import unittest

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_interface.observation import action_to_torque, build_observation, load_spec, projected_gravity, state_from_mujoco
from robot_interface.policy_runtime import PolicyRuntime

ROOT = Path(__file__).resolve().parent


class ObservationTests(unittest.TestCase):
    def setUp(self):
        self.spec = load_spec(ROOT / "policy_spec.json")
        self.state = json.loads((ROOT / "sample_state.json").read_text(encoding="utf-8"))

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
