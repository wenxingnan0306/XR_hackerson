import unittest
from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from e27_transfer import HeldBulb, TransferLimits, TrayInterior, plan_transfer_step


HELD = HeldBulb("installed", "right", (0, 0, 0), (1, 0, 0, 0), (0.018, 0.022, 0.04))
TRAY = TrayInterior("tray", (0.55, 0.2, 0.70), (1, 0, 0, 0), (0.06, 0.09), 0.025)
LIMITS = TransferLimits(0.07, 0.004, 0.001, 0.006, 0.05, 0.004)


def request(position=(0.3, -0.23, 0.775), rpy=(0, 0, 0)):
    return {"embodiment": "quanta_x1_pro/gripper-g", "observation": {"state": {
        "left_ee": {"position": [0.35, 0.3, 0.88], "rotation_rpy": [0.1, 0.0, 0.0], "gripper": 0.8},
        "right_ee": {"position": list(position), "rotation_rpy": list(rpy), "gripper": 0.55},
    }}}


class TransferTests(unittest.TestCase):
    def test_raise_carry_lower_sequence_never_opens_gripper(self):
        measured = request()
        stages = []
        for _ in range(24):
            candidate = plan_transfer_step(measured, held=HELD, tray=TRAY, limits=LIMITS)
            stages.append(candidate.stage)
            if candidate.reply is None:
                break
            arms = candidate.reply["actions"]
            active = arms["right_ee"]
            self.assertEqual(arms["left_ee"]["position"], [[0.35, 0.3, 0.88]] * 32)
            self.assertEqual(active["rotation_rpy"], [[0, 0, 0]] * 32)
            self.assertEqual(active["gripper"], [0.55] * 32)
            motion = np.array(active["position"])
            self.assertLessEqual(np.linalg.norm(motion[-1] - motion[0]), LIMITS.max_segment_m + 1e-12)
            self.assertLessEqual(np.linalg.norm(np.diff(motion, axis=0), axis=1).max(),
                                 LIMITS.max_flange_step_m + 1e-12)
            measured = request(motion[-1])
        self.assertEqual(list(dict.fromkeys(stages)), [
            "raise_for_transfer", "carry_above_tray", "lower_to_hover", "assess_tray_release",
        ])
        self.assertAlmostEqual(candidate.held_bottom_in_tray_m, LIMITS.hover_gap_m)

    def test_transfer_hands_off_when_close_to_floor_without_extra_fixed_margin(self):
        limits = replace(LIMITS, position_tolerance_m=0.006, rim_margin_m=0.0)
        candidate = plan_transfer_step(request((0.55, 0.2, 0.74)), held=HELD, tray=TRAY, limits=limits)
        self.assertEqual(candidate.stage, "assess_tray_release")
        self.assertIsNone(candidate.reply)

    def test_tilted_tray_changes_xyz_and_retains_a_selected_zone(self):
        tray_rotation = Rotation.from_euler("x", 0.25)
        tilted = replace(TRAY, quaternion_wxyz=tuple(np.roll(tray_rotation.as_quat(), 1)),
                         target_xy_m=(0.015, -0.02))
        start = np.array(TRAY.floor_center_m) + tray_rotation.apply([0.015, -0.02, 0.15])
        candidate = plan_transfer_step(request(start), held=HELD, tray=tilted, limits=LIMITS)
        self.assertEqual(candidate.stage, "lower_to_hover")
        movement = np.asarray(candidate.reply["actions"]["right_ee"]["position"][-1]) - start
        local = tray_rotation.inv().apply(movement)
        np.testing.assert_allclose(local[:2], [0, 0], atol=1e-10)
        self.assertLess(local[2], 0)

    def test_oriented_footprint_and_rim_reject_narrow_or_unreachable_target(self):
        long = replace(HELD, half_extents_m=(0.042, 0.018, 0.04))
        narrow = replace(TRAY, half_extents_xy_m=(0.03, 0.065))
        with self.assertRaisesRegex(ValueError, "footprint"):
            plan_transfer_step(request(), held=long, tray=narrow, limits=LIMITS)
        turned = plan_transfer_step(request(rpy=(0, 0, np.pi / 2)), held=long, tray=narrow, limits=LIMITS)
        self.assertIsNotNone(turned.reply)
        with self.assertRaisesRegex(ValueError, "clear the tray rim"):
            plan_transfer_step(request(), held=HELD, tray=TRAY, limits=replace(LIMITS, transit_height_m=0.02))
        with self.assertRaisesRegex(ValueError, "footprint"):
            plan_transfer_step(request(), held=HELD, tray=replace(TRAY, target_xy_m=(0.048, 0)), limits=LIMITS)


if __name__ == "__main__":
    unittest.main()
