import unittest
from copy import deepcopy
from dataclasses import replace
from unittest.mock import Mock

from e27_vla_review import ApproachLimits, SweptGeometry, review_logged_preview, review_wallx_pregrasp
from official_control import direct_prediction


BODY = "quanta_x1_pro/gripper-g"
LIMITS = ApproachLimits(
    max_translation_step_m=0.012, max_rotation_step_rad=0.1, max_lateral_departure_m=0.01,
    max_goal_error_m=0.004, max_goal_rotation_rad=0.05,
    max_observer_translation_m=0.003, max_observer_rotation_rad=0.03,
    max_gripper_delta_api=0.02, min_clearance_m=0.01, min_joint_margin_rad=0.05,
)


def request_and_candidate():
    request = {"embodiment": BODY, "observation": {"state": {
        "left_ee": {"position": [0.4, 0.2, 0.9], "rotation_rpy": [0, 0, 0], "gripper": 0.8},
        "right_ee": {"position": [0.45, -0.15, 0.87], "rotation_rpy": [0, 0, 0], "gripper": 0.7},
    }}}
    candidate = direct_prediction({"kind": "move_relative", "arm": "right", "delta_m": [0.08, 0, 0]},
                                  request, horizon=32, gripper_max=1.526)
    return request, candidate


class WallxApproachTests(unittest.TestCase):
    def review(self, request, candidate, checker=None, *, goal_rpy=(0, 0, 0), limits=LIMITS):
        return review_wallx_pregrasp(
            request, candidate, arm="right", flange_goal_m=[0.53, -0.15, 0.87],
            flange_goal_rpy=goal_rpy, limits=limits, swept_check=checker,
        )

    def test_requires_swept_geometry_even_for_good_numeric_path(self):
        request, candidate = request_and_candidate()
        review = self.review(request, candidate)
        self.assertFalse(review.accepted)
        self.assertEqual(review.reasons, ("swept_geometry_unverified",))

        checked = Mock(return_value=SweptGeometry(0.03, 0.20))
        self.assertTrue(self.review(request, candidate, checked).accepted)
        source, paired_paths = checked.call_args.args
        self.assertIs(source, request)
        self.assertEqual(set(paired_paths), {"left_ee", "right_ee"})
        self.assertEqual(paired_paths["right_ee"].position_m.shape, (33, 3))
        self.assertFalse(paired_paths["right_ee"].position_m.flags.writeable)
        issues = self.review(request, candidate, lambda *_: SweptGeometry(0.003, 0.02))
        self.assertEqual(set(issues.reasons), {"swept_clearance_below_limit", "joint_margin_below_limit"})

    def test_zero_extra_margins_still_reject_contact_and_joint_limit(self):
        request, candidate = request_and_candidate()
        limits = replace(LIMITS, min_clearance_m=0, min_joint_margin_rad=0)
        close = self.review(request, candidate, lambda *_: SweptGeometry(0.003, 0.02), limits=limits)
        self.assertTrue(close.accepted)
        touching = self.review(request, candidate, lambda *_: SweptGeometry(0, 0), limits=limits)
        self.assertEqual(set(touching.reasons), {"swept_clearance_below_limit", "joint_margin_below_limit"})

    def test_b_list_detour_and_moving_observer_are_rejected_without_rewriting(self):
        request, candidate = request_and_candidate()
        blocks = candidate["actions"]
        blocks["right_ee"]["position"][15][1] += 0.04
        blocks["left_ee"]["position"][30][2] += 0.03
        blocks["right_ee"]["gripper"][16] -= 0.2
        original = deepcopy(candidate)
        checker = Mock()
        review = self.review(request, candidate, checker)
        self.assertEqual(set(review.reasons), {
            "translation_step_m", "corridor_departure_m", "observer_translation_m", "gripper_delta_api",
        })
        self.assertEqual(candidate, original)
        checker.assert_not_called()

    def test_wrap_and_initial_jump_are_explicitly_rejected(self):
        request, candidate = request_and_candidate()
        request["observation"]["state"]["right_ee"]["rotation_rpy"][2] = 3.12
        candidate["actions"]["right_ee"]["rotation_rpy"] = [[0, 0, -3.12]] * 32
        candidate["actions"]["right_ee"]["position"][0][2] += 0.02
        review = self.review(request, candidate, goal_rpy=(0, 0, -3.12))
        self.assertIn("rpy_branch_boundary", review.reasons)
        self.assertIn("translation_step_m", review.reasons)

    def test_preview_log_preserves_version_and_rejects_other_record_types(self):
        request, candidate = request_and_candidate()
        record = {"kind": "preview", "session_id": "official-session", "observation_version": 5, "embodiment": BODY,
                  "state": request["observation"]["state"], "candidate_actions": candidate["actions"]}
        params = dict(arm="right", flange_goal_m=[0.53, -0.15, 0.87], flange_goal_rpy=[0, 0, 0], limits=LIMITS)
        self.assertEqual(review_logged_preview(record, session_id="official-session", observation_version=5, **params).reasons,
                         ("swept_geometry_unverified",))
        with self.assertRaisesRegex(ValueError, "specified EX001"):
            review_logged_preview(record, session_id="official-session", observation_version=6, **params)
        with self.assertRaisesRegex(ValueError, "logged preview"):
            review_logged_preview(record | {"kind": "agent_vla"}, session_id="official-session", observation_version=5, **params)
        with self.assertRaisesRegex(ValueError, "specified EX001"):
            review_logged_preview(record, session_id="unrelated-session", observation_version=5, **params)


if __name__ == "__main__":
    unittest.main()
