import io
import json
import unittest
from contextlib import redirect_stdout
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from e27_grounding import BODY_FRAME, ground_depth_rim, ground_recorded_rgb_rim, ground_rgb_rim, main
from harness_bridge import WallxLog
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


def write_grounding_capture(root, *, state, extra_state, reference, socket_id, center):
    images = {}
    for camera_name, color in (("front", (10, 20, 30)), ("right_wrist", (40, 50, 60))):
        stream = io.BytesIO()
        Image.new("RGB", (240, 200), color).save(stream, format="JPEG")
        images[camera_name] = stream.getvalue()
    index = WallxLog(root).record_capture({"state": state, "extra_state": extra_state, "images": images}, **reference)
    body_from_front = np.diag([1.0, -1.0, -1.0, 1.0])
    body_from_front[:3, 3] = np.asarray(center) + [0, 0, 1]
    body_from_wrist_camera = body_from_front.copy()
    body_from_wrist_camera[0, 3] += 0.15
    right = state["right_ee"]
    flange_from_body = np.eye(4)
    flange_from_body[:3, :3] = Rotation.from_euler("xyz", right["rotation_rpy"]).as_matrix().T
    flange_from_body[:3, 3] = -flange_from_body[:3, :3] @ np.asarray(right["position"])
    base = {"intrinsic_K": K.tolist(), "image_size": [240, 200], "status": "valid", "rectified": True}
    calibrations = {
        "front": dict(base, mount=BODY_FRAME, T_mount_from_optical=body_from_front.tolist()),
        "right_wrist": dict(base, mount="right_ee",
                            T_mount_from_optical=(flange_from_body @ body_from_wrist_camera).tolist()),
    }
    options = {"socket_id": socket_id, "cameras": ["front", "right_wrist"], "calibrations": calibrations,
               "correspondences_rc": [[(row, col), (row, col - 75)] for row, col in RIM],
               "stationary": True, "fit_options": FIT}
    return index, options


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

    def test_replays_original_images_and_uses_matched_wrist_pose_for_body_axis(self):
        pose = {"position": [0.32, -0.08, 0.71], "rotation_rpy": [0.2, -0.3, 1.2], "gripper": 0.5}
        center = [0.42, 0.21, 0.77]
        reference = {"session_id": "moved-fixture", "observation_version": 18}
        with TemporaryDirectory() as directory:
            root = Path(directory)
            index, options = write_grounding_capture(root, state={"right_ee": pose}, extra_state={},
                                                     reference=reference, socket_id="higher-socket", center=center)
            calls = root / "calls.jsonl"
            record = json.loads(calls.read_text(encoding="utf-8"))
            settings = root / "grounding.json"
            settings.write_text(json.dumps(reference | options), encoding="utf-8")
            stdout = io.StringIO()
            with redirect_stdout(stdout):
                self.assertEqual(main([str(settings), str(calls), "--index", str(index)]), 0)
            result = json.loads(stdout.getvalue())
            self.assertEqual((result["socket_id"], result["episode_id"], result["state_version"]),
                             ("higher-socket", "moved-fixture", 18))
            np.testing.assert_allclose(result["axis"]["point_m"], center, atol=1e-8)
            np.testing.assert_allclose(result["axis"]["outward"], [0, 0, 1], atol=1e-8)
            self.assertAlmostEqual(result["axis"]["radius_m"], 0.04)

            with self.assertRaisesRegex(ValueError, "specified EX001 observation"):
                ground_recorded_rgb_rim(record, root, **(reference | options | {"observation_version": 17}))
            calibration = options["calibrations"]["right_wrist"]
            calibration["image_size"] = [120, 100]
            with self.assertRaisesRegex(ValueError, "size does not match"):
                ground_recorded_rgb_rim(record, root, **(reference | options))
            calibration["image_size"] = [240, 200]
            image_path = root / record["images"]["right_wrist"]["file"]
            original_image = image_path.read_bytes()
            image_path.write_bytes(original_image[:-1] + bytes([original_image[-1] ^ 1]))
            with self.assertRaisesRegex(ValueError, "does not match the selected capture"):
                ground_recorded_rgb_rim(record, root, **(reference | options))


if __name__ == "__main__":
    unittest.main()
