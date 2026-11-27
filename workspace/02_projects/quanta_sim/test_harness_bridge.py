"""Contract tests for the real-robot harness middle layer.

These pin the documented protocol rules and the action clamps, so a change cannot
silently break the robot-client link or let an out-of-bounds chunk through.
"""
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

import harness_bridge as hb


def chunk(position_start=0.5, gripper_value=1.0):
    positions = [[position_start + 0.01 * i, 0.0, 0.9] for i in range(hb.HORIZON)]
    rpy = [[0.0, 1.2, 0.0] for _ in range(hb.HORIZON)]
    gripper = [gripper_value] * hb.HORIZON
    return {
        "left_ee": {"position": [r[:] for r in positions],
                    "rotation_rpy": [r[:] for r in rpy],
                    "gripper": list(gripper)},
        "right_ee": {"position": [r[:] for r in positions],
                     "rotation_rpy": [r[:] for r in rpy],
                     "gripper": list(gripper)},
    }


class GripperRangeTests(unittest.TestCase):
    def test_documented_ranges(self):
        self.assertAlmostEqual(hb.GRIPPER_MAX["quanta_x1_pro/gripper-g"], 1.526)
        self.assertAlmostEqual(hb.GRIPPER_MAX["quanta_x1_pro/gripper-h"], 4.6)
        # The bare body name is documented as the G gripper.
        self.assertAlmostEqual(hb.GRIPPER_MAX["quanta_x1_pro"], 1.526)

    def test_horizon_matches_docs(self):
        self.assertEqual(hb.HORIZON, 32)


class PredictionTests(unittest.TestCase):
    def test_passthrough_validation_keeps_full_trajectory(self):
        actions = chunk(gripper_value=1.526)
        actions["left_ee"]["position"] = np.asarray(actions["left_ee"]["position"])
        before = hb.pack(actions)
        hb.validate_actions(actions, "quanta_x1_pro/gripper-g", {"lift": False})
        self.assertEqual(hb.pack(actions), before)

    def test_invalid_sync_predictions_are_rejected(self):
        actions = chunk()
        actions["left_ee"]["position"].pop()
        with self.assertRaisesRegex(ValueError, "left_ee.position"):
            hb.validate_actions(actions, "quanta_x1_pro/gripper-g", {})
        actions = chunk()
        actions["right_ee"]["rotation_rpy"][0][0] = float("nan")
        with self.assertRaisesRegex(ValueError, "right_ee.rotation_rpy"):
            hb.validate_actions(actions, "quanta_x1_pro/gripper-g", {})
        with self.assertRaisesRegex(ValueError, "gripper out of range"):
            hb.validate_actions(chunk(gripper_value=1.527), "quanta_x1_pro/gripper-g", {})
        actions = dict(chunk(), velocity_decomposed_odom=[[0.0, 0.0, 0.0]] * hb.HORIZON)
        with self.assertRaisesRegex(ValueError, "disabled action"):
            hb.validate_actions(actions, "quanta_x1_pro/gripper-g", {"car_pose": False})


class ClampTests(unittest.TestCase):
    def test_gripper_is_clamped_to_embodiment_range(self):
        limits = hb.ClampLimits()
        log = {}
        actions = limits.apply(chunk(gripper_value=9.0),
                               "quanta_x1_pro/gripper-g", log)
        self.assertLessEqual(max(actions["left_ee"]["gripper"]), 1.526)
        self.assertGreater(log["gripper"], 0)

    def test_h_gripper_keeps_its_own_range(self):
        limits = hb.ClampLimits()
        actions = limits.apply(chunk(gripper_value=4.0),
                               "quanta_x1_pro/gripper-h", {})
        self.assertAlmostEqual(max(actions["left_ee"]["gripper"]), 4.0)

    def test_per_frame_jump_is_limited(self):
        limits = hb.ClampLimits(max_position_jump_m=0.01)
        log = {}
        # 0.08 m between rows, well above the 0.01 m limit.
        payload = chunk()
        for arm in ("left_ee", "right_ee"):
            payload[arm]["position"] = [[0.5 + 0.08 * i, 0.0, 0.9]
                                        for i in range(hb.HORIZON)]
        actions = limits.apply(payload, "quanta_x1_pro/gripper-g", log)
        steps = [np.linalg.norm(np.subtract(actions["left_ee"]["position"][i + 1],
                                            actions["left_ee"]["position"][i]))
                 for i in range(hb.HORIZON - 1)]
        self.assertLessEqual(max(steps), 0.0101)
        self.assertGreater(log["position"], 0)

    def test_workspace_box_and_min_z(self):
        limits = hb.ClampLimits(box={"x": [0.0, 0.4], "y": [-0.1, 0.1],
                                     "z": [0.0, 0.95]}, min_z_m=0.85)
        payload = chunk(position_start=0.6)          # x above the box, z below min
        actions = limits.apply(payload, "quanta_x1_pro/gripper-g", {})
        positions = np.asarray(actions["right_ee"]["position"])
        self.assertLessEqual(positions[:, 0].max(), 0.4 + 1e-9)
        self.assertGreaterEqual(positions[:, 2].min(), 0.85 - 1e-9)

    def test_bad_shapes_are_rejected(self):
        limits = hb.ClampLimits()
        payload = chunk()
        payload["left_ee"]["position"] = payload["left_ee"]["position"][:10]
        with self.assertRaises(ValueError):
            limits.apply(payload, "quanta_x1_pro/gripper-g", {})


class WallxLogTests(unittest.TestCase):
    def test_agent_vla_records_unmodified_orientation_rows_for_offline_replay(self):
        actions = chunk()
        actions["right_ee"]["rotation_rpy"] = np.asarray(actions["right_ee"]["rotation_rpy"])
        actions["right_ee"]["rotation_rpy"][-1, 2] = 0.4
        actions["right_ee"]["position"] = np.asarray(actions["right_ee"]["position"])
        actions["right_ee"]["gripper"] = np.asarray(actions["right_ee"]["gripper"])
        with TemporaryDirectory() as directory:
            root = Path(directory)
            log = hb.WallxLog(root)
            payload = {"embodiment": "quanta_x1_pro/gripper-g", "observation": {"state": {}}}
            log.record(payload, {"actions": actions}, kind="agent_vla", elapsed_s=0.1)
            log.record(payload, {"actions": actions}, kind="observation", elapsed_s=0.1)
            agent_record, observation_record = [
                json.loads(line) for line in (root / "calls.jsonl").read_text(encoding="utf-8").splitlines()
            ]
        self.assertEqual(agent_record["reply"]["rows"]["right_ee"], hb.HORIZON)
        self.assertEqual(agent_record["candidate_actions"]["right_ee"]["rotation_rpy"][-1][2], 0.4)
        self.assertNotIn("candidate_actions", observation_record)


if __name__ == "__main__":
    unittest.main()
