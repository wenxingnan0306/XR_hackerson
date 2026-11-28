import io
import json
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image

from e27_grounding import BODY_FRAME
from e27_offline import ReleaseFrame, release_evidence
from e27_release_replay import main, replay_release
from e27_workflow import E27Workflow, Fact, Observation, ProbeLimits, Step, select_target
from harness_bridge import WallxLog


def make_capture(root, *, flange_rise=0.006, bulb_rise=0.006, clearance=0.004, visible=True):
    cameras = ("front", "wrist")
    stream = io.BytesIO()
    Image.new("RGB", (400, 300)).save(stream, format="JPEG")
    images = {name: stream.getvalue() for name in cameras}
    intrinsics = [[1000, 0, 200], [0, 1000, 150], [0, 0, 1]]
    calibrations = {}
    for name, shift in zip(cameras, (0, 0.15), strict=True):
        optical = np.eye(4)
        optical[0, 3] = shift
        calibrations[name] = {"mount": BODY_FRAME, "intrinsic_K": intrinsics, "T_mount_from_optical": optical.tolist(),
                              "image_size": [400, 300], "status": "valid", "rectified": True}

    def views(x):
        return [[150, round(200 + 1000 * x)], [150, round(200 + 1000 * (x - 0.15))]]

    log = WallxLog(root)
    before_pose = {"position": [0.012, 0, 1], "rotation_rpy": [0, 0, 0], "gripper": 0.4}
    after_pose = dict(before_pose, position=[0.012 + flange_rise, 0, 1])
    samples = []
    for version, pose, mark, end in ((6, before_pose, 0.02, None),
                                    (7, after_pose, 0.02 + bulb_rise, clearance if visible else None)):
        index = log.record_capture({"state": {"right_ee": pose}, "images": images},
                                   session_id="bench", observation_version=version)
        samples.append({"index": index, "observation_version": version, "stationary": True,
                        "bulb_marker_rc": views(mark), "thread_end_rc": None if end is None else views(end)})
    axis = {"socket_id": "fixed", "episode_id": "bench", "state_version": 4,
            "axis": {"point_m": [0, 0, 1], "outward": [1, 0, 0]}}
    options = {"session_id": "bench", "bulb_id": "target", "arm": "right", "cameras": cameras,
               "calibrations": calibrations, "grounded_axis": axis, "baseline": samples[0], "after": samples[1:],
               "min_clearance_m": 0.001, "clearance_error_m": 0.0004, "max_grip_drift_m": 0.001,
               "min_probe_rise_m": 0.002}
    return root / "calls.jsonl", options


class ReleaseReplayTests(unittest.TestCase):
    def test_before_after_raw_capture_can_prove_release_without_socket_motion_readings(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            log, options = make_capture(root)
            setup = root / "probe.json"
            setup.write_text(json.dumps(options), encoding="utf-8")
            stdout = io.StringIO()
            with redirect_stdout(stdout):
                self.assertEqual(main([str(setup), str(log)]), 0)
            result = json.loads(stdout.getvalue())
            self.assertEqual(result["status"], "released")
            self.assertAlmostEqual(result["samples"][0]["flange_rise_m"], 0.006)
            self.assertAlmostEqual(result["samples"][0]["bulb_rise_m"], 0.006)
            self.assertAlmostEqual(result["samples"][0]["thread_clearance_m"], 0.004)
            proof = dict(result["release"])
            frames = [ReleaseFrame(**frame) for frame in proof.pop("frames")]
            self.assertEqual(proof.pop("session_id"), "bench")
            self.assertIsNone(frames[0].socket_translation_m)
            self.assertEqual(release_evidence(frames, **proof), "released")
            self.assertEqual(release_evidence(frames, **(proof | {"min_probe_rise_m": 0.007})),
                             "insufficient_evidence")
            target = select_target([("target", "fixed")], "tray")
            scene_facts = frozenset({Fact.WORKSPACE_CLEAR, Fact.ALIGNED, Fact.HELD, Fact.SOCKET_STABLE, Fact.STOPPED})
            seated_facts = scene_facts | {Fact.THREAD_ENGAGED, Fact.SUPPORTED_BY_SOCKET}
            workflow = E27Workflow(Observation(3, "bench:3", target, seated_facts))
            for version, step in enumerate((Step.ALIGN, Step.GRASP, Step.TURN), 4):
                ticket = workflow.begin(step, version=version - 1)
                workflow.finish(ticket, Observation(version, f"bench:{version}", target, seated_facts),
                                verified_loosening_rad=0.4)
            probe = workflow.begin(Step.TRIAL_LIFT, version=6)
            limits = ProbeLimits(**{key: value for key, value in proof.items() if key != "lift_started_after"})
            self.assertEqual(workflow.finish(probe, Observation(7, "bench:7", target, scene_facts),
                                             probe_frames=tuple(frames), probe_limits=limits), "observed")
            self.assertIn(Step.TRANSFER, workflow.allowed_steps)

    def test_drift_occlusion_and_lower_thread_crossing_prevent_false_release(self):
        for changes, expected in (
            ({"bulb_rise": 0}, "grip_slipped"),
            ({"visible": False}, "insufficient_evidence"),
            ({"clearance": 0.001}, "insufficient_evidence"),
            ({"bulb_rise": 0, "flange_rise": 0}, "insufficient_evidence"),
        ):
            with self.subTest(changes=changes), TemporaryDirectory() as directory:
                log, options = make_capture(Path(directory), **changes)
                result = replay_release(log, **options)
                self.assertEqual(result["status"], expected)
                self.assertIsNone(result["release"])

    def test_replayed_before_frame_and_unrelated_axis_are_rejected(self):
        with TemporaryDirectory() as directory:
            log, options = make_capture(Path(directory))
            unrelated = dict(options["grounded_axis"], episode_id="other-fixture")
            with self.assertRaisesRegex(ValueError, "same EX001 scene"):
                replay_release(log, **(options | {"grounded_axis": unrelated}))
            with self.assertRaisesRegex(ValueError, "distinct and in acquisition order"):
                replay_release(log, **(options | {"after": [options["baseline"]]}))


if __name__ == "__main__":
    unittest.main()
