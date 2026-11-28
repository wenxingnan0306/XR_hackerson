import json
import unittest
from dataclasses import asdict, replace
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from e27_geometry import ArmBinding, PairedArmSweep, SweepLimits, review_setup
from e27_vla_review import ApproachLimits, ArmPath, review_logged_preview
from test_e27_grounding import write_grounding_capture
from test_e27_urdf import FLANGES, OBSTACLES, URDF


LIMITS = SweepLimits(0.00001, 0.00002, 0.8, 0.003, 0.0005, 0.3, 3000)
LEFT = ArmBinding(("left_joint",), "left_flange", "follow1_joints", (1,), (0,), ((-0.8, 0.8),))
RIGHT = ArmBinding(("right_joint",), "right_flange", "follow2_joints", (-1,), (0.2,), ((-0.75, 0.75),))
ARMS = {"left_ee": LEFT, "right_ee": RIGHT}


def model_xml(obstacle_y):
    return f"""
      <mujoco>
        <compiler angle="radian"/>
        <worldbody>
          <geom name="fixture" type="sphere" pos=".35 {obstacle_y} .70" size=".04"
                contype="4" conaffinity="4"/>
          <body name="left_arm" pos="0 -.50 .70">
            <joint name="left_joint" type="hinge" axis="0 0 1" range="-1 1"/>
            <geom name="left_pad" type="sphere" pos=".35 0 0" size=".035" contype="1" conaffinity="1"/>
            <site name="left_flange" pos=".3 0 0"/>
          </body>
          <body name="right_arm" pos="0 .50 .70">
            <joint name="right_joint" type="hinge" axis="0 0 1" range="-1 1"/>
            <geom name="right_pad" type="sphere" pos=".35 0 0" size=".035" contype="2" conaffinity="2"/>
            <site name="right_flange" pos=".3 0 0"/>
          </body>
        </worldbody>
      </mujoco>
    """


def model(*, obstacle_y=0.5):
    return mujoco.MjModel.from_xml_string(model_xml(obstacle_y))


def recorded_path(m, angles):
    data = mujoco.MjData(m)
    positions = {arm: [] for arm in ARMS}
    orientations = {arm: [] for arm in ARMS}
    for angle in angles:
        data.qpos[:] = [0, angle]
        mujoco.mj_kinematics(m, data)
        for arm, binding in ARMS.items():
            site = m.site(binding.flange_site).id
            positions[arm].append(data.site_xpos[site].copy())
            orientations[arm].append(Rotation.from_matrix(data.site_xmat[site].reshape(3, 3)).as_euler("xyz"))
    paths = {arm: ArmPath(np.array(positions[arm]), np.array(orientations[arm]), np.full(len(angles), 0.6))
             for arm in ARMS}
    state = {arm: {"position": path.position_m[0].tolist(), "rotation_rpy": path.rotation_rpy[0].tolist(),
                   "gripper": 0.6} for arm, path in paths.items()}
    request = {"embodiment": "quanta_x1_pro/gripper-g", "observation": {
        "state": state, "session_id": "capture-session", "state_version": 7,
        "extra_state": {"follow1_joints": [0], "follow2_joints": [0.2 - angles[0]]},
    }}
    return request, paths


def preview_record(request, paths):
    return {"kind": "preview", "session_id": "capture-session", "observation_version": 7, "index": 3,
            "embodiment": request["embodiment"], "state": request["observation"]["state"],
            "extra_state": request["observation"]["extra_state"], "candidate_actions": {
                arm: {"position": path.position_m[1:].tolist(), "rotation_rpy": path.rotation_rpy[1:].tolist(),
                      "gripper": path.gripper_api[1:].tolist()} for arm, path in paths.items()
            }}


def checker(m, **overrides):
    settings = dict(arms=ARMS, fixed_qpos=m.qpos0, measured_grippers={arm: 0.6 for arm in ARMS},
                    session_id="capture-session", observation_version=7, obstacles=("fixture",), limits=LIMITS)
    return PairedArmSweep(m, **(settings | overrides))


class GeometrySweepTests(unittest.TestCase):
    def test_sweep_finds_collision_between_two_clear_waypoints(self):
        m = model()
        request, paths = recorded_path(m, [-0.35, 0.35])
        sweep = checker(m)
        scratch = mujoco.MjData(m)
        self.assertGreater(sweep._distance(scratch, [0, -0.35]), 0.025)
        self.assertGreater(sweep._distance(scratch, [0, 0.35]), 0.025)
        report = sweep.inspect(request, paths)
        self.assertIsNone(report.reason)
        self.assertLess(report.geometry.min_clearance_m, 0)
        self.assertGreater(report.sample_count, 2)
        self.assertAlmostEqual(report.geometry.min_joint_margin_rad, 0.4, places=4)

    def test_same_path_can_pass_an_obstacle_shift_with_a_conservative_bound(self):
        m = model(obstacle_y=0.8)
        request, paths = recorded_path(m, [-0.35, 0.35])
        sweep = checker(m)
        report = sweep.inspect(request, paths)
        self.assertGreater(report.geometry.min_clearance_m, 0.09)
        nominal_nearest = sweep._distance(mujoco.MjData(m), [0, 0.35])
        self.assertLess(report.geometry.min_clearance_m, nominal_nearest)
        np.testing.assert_array_equal(m.qpos0, [0, 0])

    def test_wrong_capture_wrong_seed_and_opening_changes_cannot_pass(self):
        m = model()
        request, paths = recorded_path(m, [-0.25, -0.2])
        sweep = checker(m)
        request["observation"]["state_version"] = 6
        self.assertIn("another EX001 observation", sweep.inspect(request, paths).reason)
        request["observation"]["state_version"] = 7
        request["observation"]["extra_state"]["follow2_joints"] = []
        self.assertIn("missing measured joint seed", sweep.inspect(request, paths).reason)
        request["observation"]["extra_state"]["follow2_joints"] = [0.2]
        self.assertIn("measured flange does not match", sweep.inspect(request, paths).reason)
        request["observation"]["extra_state"]["follow2_joints"] = [0.45]
        changed = replace(paths["right_ee"], gripper_api=np.array([0.60, 0.61]))
        self.assertIn("cannot certify an opening change",
                      sweep.inspect(request, paths | {"right_ee": changed}).reason)

    def test_no_branch_jump_or_skipped_obstacle_check(self):
        m = model()
        request, paths = recorded_path(m, [-0.35, 0.35])
        bounded = checker(m, limits=replace(LIMITS, max_joint_step_rad=0.2))
        self.assertIn("discontinuous IK", bounded.inspect(request, paths).reason)
        tiny_budget = checker(m, limits=replace(LIMITS, max_samples=2))
        self.assertIn("sample budget", tiny_budget.inspect(request, paths).reason)
        with self.assertRaisesRegex(ValueError, "never a cross-arm or obstacle pair"):
            checker(m, attached_pairs=(("fixture", "right_pad"),))
        with self.assertRaisesRegex(ValueError, "never a cross-arm or obstacle pair"):
            checker(m, attached_pairs=(("left_pad", "right_pad"),))

    def test_logged_preview_supplies_version_and_joint_seed_to_geometry(self):
        m = model(obstacle_y=0.8)
        request, paths = recorded_path(m, np.linspace(-0.45, -0.3, 33))
        record = preview_record(request, paths)
        right = paths["right_ee"]
        result = review_logged_preview(
            record, session_id="capture-session", observation_version=7, arm="right",
            flange_goal_m=right.position_m[-1], flange_goal_rpy=right.rotation_rpy[-1],
            limits=ApproachLimits(0.02, 0.02, 0.01, 0.004, 0.05, 0.003, 0.03, 0.02, 0.01, 0.05),
            swept_check=checker(m),
        )
        self.assertTrue(result.accepted, result.reasons)
        self.assertGreater(result.metrics["min_clearance_m"], 0.15)

    def test_saved_setup_model_and_preview_run_as_a_repeatable_review(self):
        m = model(obstacle_y=0.8)
        request, paths = recorded_path(m, np.linspace(-0.45, -0.3, 33))
        right = paths["right_ee"]
        setup = {
            "model_xml": "fixture.xml", "session_id": "capture-session", "observation_version": 7,
            "arms": {key: asdict(value) for key, value in ARMS.items()}, "fixed_joint_positions": {},
            "measured_grippers": {key: 0.6 for key in ARMS}, "obstacles": ["fixture"],
            "sweep_limits": asdict(LIMITS),
            "approach_limits": asdict(ApproachLimits(0.02, 0.02, 0.01, 0.004, 0.05, 0.003, 0.03, 0.02, 0.01, 0.05)),
            "arm": "right", "flange_goal_m": right.position_m[-1].tolist(),
            "flange_goal_rpy": right.rotation_rpy[-1].tolist(),
        }
        with TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "fixture.xml").write_text(model_xml(0.8), encoding="utf-8")
            (root / "site.json").write_text(json.dumps(setup), encoding="utf-8")
            (root / "calls.jsonl").write_text(json.dumps(preview_record(request, paths)) + "\n", encoding="utf-8")
            result = review_setup(root / "site.json", root / "calls.jsonl", 3)
            self.assertTrue(result["accepted_model_path"], result)
            self.assertEqual(len(result["compiled_model_sha256"]), 64)
            self.assertGreater(result["samples"], 33)
            with self.assertRaisesRegex(ValueError, "exactly one record"):
                review_setup(root / "site.json", root / "calls.jsonl", 4)
            setup.pop("model_xml")
            setup.update(robot_urdf="fixture.urdf", flange_mounts=FLANGES, scene_obstacles=OBSTACLES,
                         required_collision_links=["left_arm", "right_arm"])
            (root / "site.json").write_text(json.dumps(setup), encoding="utf-8")
            (root / "fixture.urdf").write_text(URDF, encoding="utf-8")
            result = review_setup(root / "site.json", root / "calls.jsonl", 3)
            self.assertTrue(result["accepted_model_path"], result)

    def test_search_compares_best_harness_grasp_with_same_capture_wallx(self):
        m = model(obstacle_y=0.8)
        request, paths = recorded_path(m, [0] * 33)
        jaw = dict(flange_to_grasp_m=[0, 0, 0], approach_axis_flange=[0, 0, -1],
                   closing_axis_flange=[1, 0, 0], measured_opening_m=0.08,
                   min_contact_diameter_m=0.01, top_pad_span_on_axis_m=0.01, side_pad_span_on_axis_m=0.01)
        search = {
            "session_id": "capture-session", "observation_version": 7, "seated_pairs": [["bulb", "socket"]],
            "tray_id": "tray", "protected_ids": ["lookalike"],
            "socket_axis": dict(point_m=[0.3, 0.5, 0.6], outward=[0, 0, 1], radius_m=0.014,
                                plane_error_m=0.0005, radial_error_m=0.0005),
            "contact_band": dict(bulb_id="bulb", socket_id="socket", center_m=[0.3, 0.5, 0.66],
                                 diameter_m=0.04, usable_axial_span_m=0.02, overhead_diameter_m=0.06),
            "jaws": {"left": jaw, "right": jaw}, "azimuths_rad": [0], "standoff_m": 0.04,
            "pad_clearance_m": 0.003, "max_coaxial_error_m": 0.002,
        }
        setup = {
            "model_xml": "fixture.xml", "session_id": "capture-session", "observation_version": 7,
            "arms": {key: asdict(value) for key, value in ARMS.items()}, "fixed_joint_positions": {},
            "measured_grippers": {key: 0.6 for key in ARMS}, "obstacles": ["fixture"], "grasp_search": search,
            "sweep_limits": asdict(LIMITS),
            "approach_limits": asdict(ApproachLimits(0.1, 0.2, 0.005, 0.003, 0.05, 0.002, 0.02, 0.01, 0.01, 0.05)),
        }
        with TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "fixture.xml").write_text(model_xml(0.8), encoding="utf-8")
            (root / "site.json").write_text(json.dumps(setup), encoding="utf-8")
            record = preview_record(request, paths)
            (root / "calls.jsonl").write_text(json.dumps(record) + "\n", encoding="utf-8")
            result = review_setup(root / "site.json", root / "calls.jsonl", 3, search_grasps=True)
            self.assertTrue(result["accepted_model_path"], result)
            self.assertTrue(result["wallx_review"]["accepted"])
            self.assertEqual((result["selected_grasp"]["arm"], result["selected_grasp"]["mode"]), ("right", "top"))
            record["candidate_actions"]["left_ee"]["position"][5][1] += 0.02
            (root / "calls.jsonl").write_text(json.dumps(record) + "\n", encoding="utf-8")
            result = review_setup(root / "site.json", root / "calls.jsonl", 3, search_grasps=True)
            self.assertTrue(result["accepted_model_path"])
            self.assertFalse(result["wallx_review"]["accepted"])
            record.pop("candidate_actions")
            (root / "calls.jsonl").write_text(json.dumps(record) + "\n", encoding="utf-8")
            result = review_setup(root / "site.json", root / "calls.jsonl", 3, search_grasps=True)
            self.assertTrue(result["accepted_model_path"])
            self.assertEqual(result["wallx_review"]["reasons"], ("invalid_wallx_candidate",))
            captures = root / "captures"
            index, grounding = write_grounding_capture(
                captures, state=record["state"], extra_state=record["extra_state"],
                reference={"session_id": "capture-session", "observation_version": 7},
                socket_id="socket", center=[0.3, 0.5, 0.6],
            )
            search["socket_grounding"] = grounding
            search.pop("socket_axis")
            (root / "site.json").write_text(json.dumps(setup), encoding="utf-8")
            result = review_setup(root / "site.json", captures / "calls.jsonl", index, search_grasps=True)
            self.assertTrue(result["accepted_model_path"], result)
            self.assertEqual(result["wallx_review"], {"status": "unavailable"})
            self.assertEqual(result["grounded_socket_axis"]["socket_id"], "socket")
            np.testing.assert_allclose(result["grounded_socket_axis"]["axis"]["point_m"], [0.3, 0.5, 0.6], atol=1e-8)
            grounding["socket_id"] = "lookalike"
            (root / "site.json").write_text(json.dumps(setup), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "selected socket"):
                review_setup(root / "site.json", captures / "calls.jsonl", index, search_grasps=True)
            search["observation_version"] = 6
            (root / "site.json").write_text(json.dumps(setup), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "different EX001 observation"):
                review_setup(root / "site.json", root / "calls.jsonl", 3, search_grasps=True)


if __name__ == "__main__":
    unittest.main()
