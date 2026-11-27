"""Contract tests for the WALL-X adapter, checked against the official docs.

Each assertion below encodes a documented rule, so a future edit cannot silently
reintroduce the earlier mistakes (G-jaw TCP offset, 1.526 used for the H gripper,
world-Z-up treated as a mismatch, RTC chunk shifting off by one).
"""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from quanta_sim import wallx


class EmbodimentContractTests(unittest.TestCase):
    def test_documented_gripper_ranges(self):
        self.assertAlmostEqual(wallx.gripper_max("quanta_x1_pro/gripper-g"), 1.526)
        self.assertAlmostEqual(wallx.gripper_max("quanta_x1_pro/gripper-h"), 4.6)
        self.assertAlmostEqual(wallx.gripper_max("teletwin_desktop/gripper-h"), 4.6)
        # The bare body name has no gripper suffix; the docs treat it as G.
        self.assertAlmostEqual(wallx.gripper_max("quanta_x1_pro"), 1.526)

    def test_gripper_suffix_is_case_sensitive_in_docs(self):
        # "gripper-G" is documented as an unknown embodiment, so it must not be
        # silently accepted as a valid key by our own normalisation.
        self.assertEqual(wallx.gripper_key("quanta_x1_pro/gripper-G"), "gripper-g")
        self.assertNotEqual(wallx.gripper_key("quanta_x1_pro/gripper-h"), "gripper-g")

    def test_policy_simulator_mismatch_is_reported(self):
        mapping = wallx.describe_embodiment("quanta_x1_pro/gripper-g")
        self.assertIn("G", mapping["policy_gripper"])
        self.assertIn("H", mapping["simulator_gripper"])
        self.assertFalse(mapping["simulator_urdf_matches_policy"])
        self.assertTrue(mapping["warning"])

    def test_flange_round_trip(self):
        """API pose <-> simulator TCP pose must be a lossless conversion."""
        rng = np.random.default_rng(3)
        for _ in range(20):
            position = rng.uniform(-1.0, 1.0, 3)
            rotation = Rotation.from_euler("xyz", rng.uniform(-2.0, 2.0, 3))
            tcp = wallx.api_to_tcp(position, rotation.as_euler("xyz"))
            back_position, back_rpy = wallx.tcp_to_api(
                tcp, np.roll(rotation.as_quat(), 1))
            np.testing.assert_allclose(back_position, position, atol=1e-9)
            np.testing.assert_allclose(
                Rotation.from_euler("xyz", back_rpy).as_matrix(),
                rotation.as_matrix(), atol=1e-9)

    def test_state_uses_policy_gripper_range_not_simulator_range(self):
        identity = [1.0, 0.0, 0.0, 0.0]
        g = wallx.arm_state_for_request((0.5, 0.0, 0.9), identity, 1.0,
                                        embodiment="quanta_x1_pro/gripper-g")
        h = wallx.arm_state_for_request((0.5, 0.0, 0.9), identity, 1.0,
                                        embodiment="quanta_x1_pro/gripper-h")
        self.assertAlmostEqual(g["gripper"], 1.526)
        self.assertAlmostEqual(h["gripper"], 4.6)

    def test_state_reports_bare_flange(self):
        """The API pose must be the flange, 80.074 mm behind the TCP site."""
        identity = [1.0, 0.0, 0.0, 0.0]
        state = wallx.arm_state_for_request((0.58, 0.0, 0.9), identity, 0.5)
        self.assertAlmostEqual(state["position"][0], 0.58 - 0.080074, places=9)
        self.assertAlmostEqual(state["position"][1], 0.0, places=9)


class RtcContractTests(unittest.TestCase):
    def test_shift_keeps_row_zero_then_remaining_rows(self):
        actions = {
            "left_ee": {"gripper": list(range(10)), "position": [[i, 0, 0] for i in range(10)]},
            "right_ee": {"gripper": list(range(10)), "position": [[i, 1, 0] for i in range(10)]},
        }
        shifted = wallx.shift_chunk(actions, executed=6)
        # Docs: keep row 0, then rows 6.. onward; the service drops the first row.
        self.assertEqual(shifted["left_ee"]["gripper"], [0, 6, 7, 8, 9])
        self.assertEqual(shifted["right_ee"]["position"][0], [0, 1, 0])
        self.assertEqual(shifted["right_ee"]["position"][1], [6, 1, 0])

    def test_inference_delay_limits(self):
        client = wallx.WallxClient(api_key="dummy", use_history=True)
        images = {name: b"x" for name in ("front", "left_wrist", "right_wrist")}
        arm = {"position": [0.4, 0.0, 0.9], "rotation_rpy": [0.0, 1.2, 0.0], "gripper": 0.0}
        payload = client.build_payload("t", images, arm, arm, use_rtc=True,
                                       inference_delay=4, prev_action_chunk={"left_ee": {}})
        self.assertEqual(payload["inference_delay"], 4)
        self.assertEqual(payload["rtc_mode"], "training_time")
        self.assertTrue(payload["use_rtc"])
        # The service rejects 5; refuse it locally instead of spending a round trip.
        for bad in (0, 5, 6):
            with self.assertRaises(ValueError):
                client.build_payload("t", images, arm, arm, use_rtc=True,
                                     inference_delay=bad,
                                     prev_action_chunk={"left_ee": {}})

    def test_arms_only_default(self):
        client = wallx.WallxClient(api_key="dummy")
        self.assertEqual(client.return_body,
                         {"car_pose": False, "head_pose": False, "lift": False})

    def test_payload_has_documented_top_level_fields(self):
        client = wallx.WallxClient(api_key="dummy")
        images = {name: b"x" for name in ("front", "left_wrist", "right_wrist")}
        arm = {"position": [0.4, 0.0, 0.9], "rotation_rpy": [0.0, 1.2, 0.0], "gripper": 0.0}
        payload = client.build_payload("pick", images, arm, arm)
        self.assertEqual(payload["embodiment"], "quanta_x1_pro/gripper-g")
        self.assertEqual(payload["normalization"], "provided")
        self.assertEqual(set(payload["observation"]["images"]),
                         {"front", "left_wrist", "right_wrist"})
        self.assertEqual(set(payload["observation"]["state"]), {"left_ee", "right_ee"})
        for arm_state in payload["observation"]["state"].values():
            self.assertEqual(set(arm_state), {"position", "rotation_rpy", "gripper"})
        # These keys must never be sent with normalization=provided.
        for forbidden in ("dof_mask", "normalizer", "robot_id", "norm_key"):
            self.assertNotIn(forbidden, payload)


if __name__ == "__main__":
    unittest.main()
