import unittest
from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from e27_offline import (
    EMBODIMENT, ReleaseFrame, TurnLimits, fit_socket_axis, inspect_wallx_turn, may_resume,
    plan_trial_lift, plan_turn, release_evidence,
)


class SocketAxisTests(unittest.TestCase):
    def test_calibrated_circle_recovers_tilted_socket_axis(self):
        angles = np.linspace(0, 2 * np.pi, 16, endpoint=False)
        transform = Rotation.from_euler("x", 0.3)
        center = np.array([0.4, -0.2, 0.65])
        circle = 0.018 * np.column_stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)))
        result = fit_socket_axis(center + transform.apply(circle), outward_hint=[0, 0, 1],
                                 max_plane_error_m=0.001, max_radial_error_m=0.001)
        np.testing.assert_allclose(result.point_m, center)
        np.testing.assert_allclose(result.outward, transform.apply([0, 0, 1]), atol=1e-12)
        self.assertAlmostEqual(result.radius_m, 0.018)
        with self.assertRaisesRegex(ValueError, "unobserved"):
            fit_socket_axis(circle[:6], outward_hint=[0, 0, 1],
                            max_plane_error_m=0.001, max_radial_error_m=0.001)


def observation():
    return {
        "embodiment": EMBODIMENT,
        "observation": {"state": {
            "left_ee": {"position": [0.0, 0.3, 0.2], "rotation_rpy": [0, 0, 0], "gripper": 0.5},
            "right_ee": {"position": [0.0, 0.0, 0.2], "rotation_rpy": [0, 0, 0], "gripper": 0.4},
        }},
    }


class ActionTests(unittest.TestCase):
    def turn(self, request=None, **overrides):
        parameters = {
            "arm": "right", "axis_out": [0, 0, 1], "axis_point_m": [0.2, 0, 0],
            "flange_to_grasp_m": [0.2, 0, 0], "turn_rad": np.pi / 2,
            "loosening_direction": 1, "thread_lead_m": 0.004,
            "limits": TurnLimits(1.6, 0.002, 0.001, 0.018),
        }
        parameters.update(overrides)
        return plan_turn(observation() if request is None else request, **parameters)

    def test_turn_compensates_wrist_offset_and_holds_observer(self):
        result = self.turn()
        action = result["actions"]["right_ee"]
        flange = np.asarray(action["position"])
        rotation = Rotation.from_euler("xyz", action["rotation_rpy"])
        grasp = flange + rotation.apply([0.2, 0, 0])
        np.testing.assert_array_equal(flange[0], [0, 0, 0.2])
        np.testing.assert_allclose(grasp[:, :2], np.tile([0.2, 0.0], (32, 1)), atol=1e-12)
        np.testing.assert_allclose(grasp[-1], [0.2, 0.0, 0.201])
        np.testing.assert_allclose(flange[-1], [0.2, -0.2, 0.201])
        self.assertEqual(action["gripper"], [0.4] * 32)
        self.assertEqual(result["actions"]["left_ee"]["position"], [[0.0, 0.3, 0.2]] * 32)
        self.assertEqual(result["actions"]["left_ee"]["gripper"], [0.5] * 32)

    def test_wrong_direction_missing_calibration_and_out_of_bounds_are_rejected(self):
        for overrides, message in (
            ({"turn_rad": -0.3}, "loosening direction"),
            ({"turn_rad": 2}, "angle bound"),
            ({"thread_lead_m": 0.02}, "axial bound"),
            ({"axis_point_m": [0.21, 0, 0]}, "too far"),
            ({"axis_out": [0, 0, 0]}, "nonzero"),
            ({"limits": TurnLimits(1.6, 0.002, 0.001, 0.0001)}, "flange step"),
        ):
            with self.subTest(overrides=overrides), self.assertRaisesRegex(ValueError, message):
                self.turn(**overrides)

    def test_rpy_branch_boundary_is_rejected(self):
        request = observation()
        request["observation"]["state"]["right_ee"]["rotation_rpy"][2] = 3.0
        with self.assertRaisesRegex(ValueError, "RPY branch"):
            self.turn(request, axis_point_m=[0, 0, 0], flange_to_grasp_m=[0, 0, 0], turn_rad=0.3)

    def test_trial_lift_is_a_separate_fixed_orientation_action(self):
        request = observation()
        action = plan_trial_lift(
            request, arm="right", axis_out=[1, 0, 1], lift_m=0.002,
            max_lift_m=0.003, max_flange_step_m=0.001,
        )["actions"]["right_ee"]
        np.testing.assert_allclose(np.subtract(action["position"][-1], action["position"][0]),
                                   np.array([1, 0, 1]) * 0.002 / np.sqrt(2))
        self.assertEqual(action["rotation_rpy"], [[0, 0, 0]] * 32)
        self.assertEqual(action["gripper"], [0.4] * 32)
        with self.assertRaisesRegex(ValueError, "displacement bound"):
            plan_trial_lift(request, arm="right", axis_out=[0, 0, 1], lift_m=0.02,
                            max_lift_m=0.003, max_flange_step_m=0.001)

    def test_wallx_diagnosis_distinguishes_no_turn_and_wrong_axis(self):
        request = observation()
        options = dict(arm="right", axis_out=[0, 0, 1], flange_to_grasp_m=[0.2, 0, 0])
        straight = plan_trial_lift(request, arm="right", axis_out=[0, 0, 1], lift_m=0.002,
                                   max_lift_m=0.003, max_flange_step_m=0.001)
        metrics = inspect_wallx_turn(request, straight, **options)
        self.assertAlmostEqual(metrics["net_axis_rotation_rad"], 0)
        self.assertAlmostEqual(metrics["grasp_axial_displacement_m"], 0.002)
        metrics = inspect_wallx_turn(request, self.turn(), **options)
        self.assertAlmostEqual(metrics["net_axis_rotation_rad"], np.pi / 2)
        self.assertAlmostEqual(metrics["off_axis_rotation_rad"], 0)
        straight["actions"]["right_ee"]["rotation_rpy"] = [
            [float(angle), 0, 0] for angle in np.linspace(0, 0.5, 32)
        ]
        metrics = inspect_wallx_turn(request, straight, **options)
        self.assertAlmostEqual(metrics["net_axis_rotation_rad"], 0)
        self.assertAlmostEqual(metrics["off_axis_rotation_rad"], 0.5)

    def test_rtc_request_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "sync"):
            self.turn(dict(observation(), use_rtc=True))


class EvidenceTests(unittest.TestCase):
    def frame(self, sequence):
        return ReleaseFrame(sequence, f"capture-{sequence}", "target", "socket", 0.004, 0.001,
                            0.0001, 0.0001, 0.0)

    def evidence(self, *frames):
        return release_evidence(
            frames, lift_started_after=20, min_clearance_m=0.002,
            max_grip_drift_m=0.001, max_socket_translation_m=0.001, max_socket_rotation_rad=0.02,
        )

    def test_clearance_with_uncertainty_and_two_fresh_frames(self):
        first, second = self.frame(21), self.frame(22)
        self.assertEqual(self.evidence(first, second), "released")
        self.assertEqual(self.evidence(first), "insufficient_evidence")
        self.assertEqual(self.evidence(first, first), "insufficient_evidence")
        self.assertEqual(self.evidence(replace(first, sequence=20), second), "insufficient_evidence")
        self.assertEqual(self.evidence(first, replace(second, clearance_error_m=0.003)),
                         "insufficient_evidence")
        self.assertEqual(self.evidence(first, replace(second, capture_id=first.capture_id)),
                         "insufficient_evidence")
        self.assertEqual(self.evidence(first, replace(second, bulb_id="distractor")),
                         "insufficient_evidence")

    def test_socket_motion_and_gripper_slip_do_not_count_as_release(self):
        first, second = self.frame(21), self.frame(22)
        self.assertEqual(self.evidence(first, replace(second, socket_translation_m=0.002)), "socket_moved")
        self.assertEqual(self.evidence(first, replace(second, socket_rotation_rad=0.03)), "socket_moved")
        self.assertEqual(self.evidence(first, replace(second, bulb_to_gripper_drift_m=0.003)), "grip_slipped")

    def test_case_five_requires_a_fresh_scene_after_rest_and_operator_resume(self):
        candidate = dict(paused_at=10, interference_ended_at=11, rest_observed_at=12, scene_reestimated_at=13,
                         workspace_clear=True, operator_resumed=True, movement_pending=False)
        self.assertTrue(may_resume(**candidate))
        for rejected in ({"scene_reestimated_at": 10}, {"rest_observed_at": 11},
                         {"movement_pending": True}, {"workspace_clear": False},
                         {"operator_resumed": False}):
            with self.subTest(rejected=rejected):
                self.assertFalse(may_resume(**(candidate | rejected)))


if __name__ == "__main__":
    unittest.main()
