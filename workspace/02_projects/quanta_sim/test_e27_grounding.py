from dataclasses import replace
import unittest

import numpy as np

from e27_grounding import BODY_FRAME, ground_depth_rim, ground_rgb_rim
from uni_robot_agent.services.environment.snapshots import CameraFrame, CapturedObservation


K = np.array([[500, 0, 120], [0, 500, 100], [0, 0, 1]], dtype=float)
RIM = [(100 + row, 120 + col) for row, col in (
    (-20, 0), (-12, -16), (0, -20), (12, -16), (20, 0), (12, 16), (0, 20), (-12, 16),
)]
FIT = dict(outward_hint=[0, 0, 1], max_plane_error_m=0.0002, max_radial_error_m=0.0002)


def camera(baseline_m=0, *, depth=None):
    transform = np.eye(4)
    transform[0, 3] = baseline_m
    rgb = np.zeros((200, 240, 3), dtype=np.uint8)
    return CameraFrame(rgb=rgb, depth_m=depth, intrinsic_K=K, T_world_from_optical=transform,
                       calibration={"status": "valid", "world_frame": BODY_FRAME, "rectified": True,
                                    "depth_aligned_to_rgb": depth is not None})


def snapshot(**cameras):
    return CapturedObservation("observed-episode", 42, 1.0, {}, cameras).freeze()


class GroundingTests(unittest.TestCase):
    def test_depth_rim_is_in_ex001_coordinates_and_keeps_provenance(self):
        aligned_depth = np.ones((200, 240))
        snap = snapshot(front=camera(0.15, depth=aligned_depth))
        grounded = ground_depth_rim(snap, socket_id="seated-socket", camera="front", pixels_rc=RIM, **FIT)
        np.testing.assert_allclose(grounded.axis.point_m, [0.15, 0, 1], atol=1e-8)
        self.assertAlmostEqual(grounded.axis.radius_m, 0.04)
        self.assertEqual((grounded.socket_id, grounded.state_version, grounded.source),
                         ("seated-socket", 42, "aligned_depth"))
        with self.assertRaisesRegex(ValueError, "six distinct"):
            ground_depth_rim(snap, socket_id="seated-socket", camera="front",
                             pixels_rc=[RIM[0]] * 8, **FIT)

    def test_two_calibrated_rgb_views_recover_same_socket_without_depth(self):
        snap = snapshot(front=camera(), left_wrist=camera(0.15))
        pairs = [((row, col), (row, col - 75)) for row, col in RIM]
        grounded = ground_rgb_rim(snap, socket_id="seated-socket", cameras=("front", "left_wrist"),
                                  correspondences_rc=pairs, stationary=True, **FIT)
        np.testing.assert_allclose(grounded.axis.point_m, [0, 0, 1], atol=1e-8)
        self.assertEqual(grounded.cameras, ("front", "left_wrist"))
        self.assertEqual(grounded.point_count, len(RIM))

        pairs[0] = ((80, 120), (120, 45))
        with self.assertRaisesRegex(ValueError, "reprojection"):
            ground_rgb_rim(snap, socket_id="seated-socket", cameras=("front", "left_wrist"),
                           correspondences_rc=pairs, stationary=True, **FIT)

    def test_uncalibrated_moving_or_unregistered_views_are_rejected(self):
        no_calibration = CameraFrame(rgb=np.zeros((200, 240, 3), dtype=np.uint8))
        with self.assertRaisesRegex(ValueError, "valid rectified"):
            ground_depth_rim(snapshot(front=no_calibration), socket_id="socket", camera="front",
                             pixels_rc=RIM, **FIT)
        not_aligned = replace(camera(depth=np.ones((200, 240))),
                              calibration={"status": "valid", "world_frame": BODY_FRAME, "rectified": True})
        with self.assertRaisesRegex(ValueError, "aligned"):
            ground_depth_rim(snapshot(front=not_aligned), socket_id="socket", camera="front",
                             pixels_rc=RIM, **FIT)
        with self.assertRaisesRegex(ValueError, "stationary"):
            ground_rgb_rim(snapshot(front=camera(), left_wrist=camera(0.15)), socket_id="socket",
                           cameras=("front", "left_wrist"), correspondences_rc=[], stationary=False, **FIT)


if __name__ == "__main__":
    unittest.main()
