import json
import unittest
from contextlib import redirect_stdout
from dataclasses import asdict
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco
from scipy.spatial.transform import Rotation

from e27_geometry import ArmBinding, HeldContacts, main, review_setup
from e27_offline import EMBODIMENT, ReleaseFrame, SocketAxis, TurnLimits
from e27_transfer import HeldBulb, TransferLimits, TrayInterior
from e27_urdf import HELD_BULB_GEOM, attach_held_bulb
from e27_vla_review import ApproachLimits
from test_e27_geometry import ARMS, LIMITS, checker, model, model_xml, preview_record, recorded_path
from test_e27_grounding import write_grounding_capture


def contact_model_xml(socket_z):
    return f"""
      <mujoco>
        <compiler angle="radian"/>
        <worldbody>
          <geom name="socket_shell" type="sphere" pos="0 .5 {socket_z}" size=".027"/>
          <body name="left_arm" pos="0 -.5 .7">
            <joint name="left_joint" axis="0 0 1" range="-1 1"/>
            <geom name="left_pad" type="sphere" pos=".35 0 0" size=".035"/>
            <site name="left_flange" pos=".3 0 0"/>
          </body>
          <body name="right_arm" pos="0 .5 .7">
            <inertial pos="0 0 0" mass="1" diaginertia=".01 .01 .01"/>
            <joint name="right_joint" axis="0 0 1" range="-1 1"/>
            <body name="forearm">
              <inertial pos="0 0 0" mass="1" diaginertia=".01 .01 .01"/>
              <joint name="right_pitch" axis="0 1 0" range="-1 1"/>
              <body name="wrist" pos=".3 0 0">
                <joint name="right_wrist" axis="0 1 0" range="-1 1"/>
                <geom name="right_pad" type="sphere" pos=".04 0 0" size=".025"/>
                <site name="right_flange"/>
              </body>
            </body>
          </body>
        </worldbody>
      </mujoco>
    """


class CarryGeometryTests(unittest.TestCase):
    def test_bulb_envelope_hits_obstacle_that_fingers_clear(self):
        baseline = model(obstacle_y=0.66)
        request, paths = recorded_path(baseline, [0, 0])
        unloaded = checker(baseline).inspect(request, paths)
        self.assertGreater(unloaded.geometry.min_clearance_m, 0.07)

        spec = mujoco.MjSpec.from_string(model_xml(0.66))
        held = HeldBulb("bulb", "right", (0.05, 0.02, 0), (1, 0, 0, 0), (0.05, 0.13, 0.05))
        attach_held_bulb(spec, held, "right_flange")
        loaded = spec.compile()
        sweep = checker(loaded, held_contacts=HeldContacts("right", ("right_pad",)))
        bound = sweep.inspect(request, paths)
        self.assertLess(bound.geometry.min_clearance_m, 0)
        self.assertIn((loaded.geom("fixture").id, loaded.geom(HELD_BULB_GEOM).id), sweep.pairs)

        with self.assertRaisesRegex(ValueError, "carrying arm"):
            checker(loaded, held_contacts=HeldContacts("right", ("left_pad",)))
        with self.assertRaisesRegex(ValueError, "carrying arm"):
            checker(loaded, held_contacts=HeldContacts("right", ("fixture",)))
        with self.assertRaisesRegex(ValueError, "measured pad contacts"):
            checker(loaded, attached_pairs=(("right_pad", HELD_BULB_GEOM),))

    def test_transfer_cli_uses_a_proven_release_and_leaves_landing_for_observation(self):
        m = model(obstacle_y=0.8)
        request, paths = recorded_path(m, [0] * 33)
        record = preview_record(request, paths)
        record.pop("candidate_actions")
        hold = HeldBulb("bulb", "right", (0, 0, 0), (1, 0, 0, 0), (0.018, 0.022, 0.04))
        tray = TrayInterior("tray", (0.3, 0.5, 0.656), (1, 0, 0, 0), (0.08, 0.08), 0.025)
        release = {
            "session_id": "capture-session", "lift_started_after": 3, "min_clearance_m": 0.002,
            "max_grip_drift_m": 0.001, "max_socket_translation_m": 0.001, "max_socket_rotation_rad": 0.02,
            "frames": [asdict(ReleaseFrame(version, f"trial-{version}", "bulb", "socket",
                                          0.006, 0.0005, 0.0001, 0.0001, 0.001)) for version in (4, 5)],
        }
        carry = {"held": asdict(hold), "tray": asdict(tray), "tray_geoms": ["fixture"], "release": release,
                 "source_socket_id": "socket", "contact_pad_geoms": ["right_pad"], "bulb_currently_held": True,
                 "session_id": "capture-session", "observation_version": 7,
                 "limits": asdict(TransferLimits(0.07, 0.004, 0.001, 0.006, 0.05, 0.004))}
        setup = {
            "model_xml": "fixture.xml", "session_id": "capture-session", "observation_version": 7,
            "arms": {key: asdict(value) for key, value in ARMS.items()}, "fixed_joint_positions": {},
            "measured_grippers": {key: 0.6 for key in ARMS}, "obstacles": ["fixture"], "carry_plan": carry,
            "sweep_limits": asdict(LIMITS),
            "approach_limits": asdict(ApproachLimits(0.1, 0.2, 0.005, 0.003, 0.05, 0.002, 0.02, 0.01, 0.01, 0.05)),
        }
        with TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "fixture.xml").write_text(model_xml(0.8), encoding="utf-8")
            (root / "site.json").write_text(json.dumps(setup), encoding="utf-8")
            (root / "calls.jsonl").write_text(json.dumps(record) + "\n", encoding="utf-8")
            result = review_setup(root / "site.json", root / "calls.jsonl", 3, plan_transfer=True)
            self.assertEqual(result["carry_stage"], "assess_tray_release")
            self.assertEqual(result["reasons"], ("tray_release_unverified",))

            carry["tray"]["floor_center_m"] = [0.4, 0.55, 0.64]
            (root / "site.json").write_text(json.dumps(setup), encoding="utf-8")
            result = review_setup(root / "site.json", root / "calls.jsonl", 3, plan_transfer=True)
            self.assertEqual(result["carry_stage"], "raise_for_transfer")
            self.assertFalse(result["accepted_model_path"])
            self.assertIn("unreachable", result["geometry_reason"])

            release["frames"][0]["thread_clearance_m"] = 0
            (root / "site.json").write_text(json.dumps(setup), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "physically detached"):
                review_setup(root / "site.json", root / "calls.jsonl", 3, plan_transfer=True)

    def test_contact_review_checks_turn_and_probe_against_socket_on_the_same_saved_capture(self):
        bindings = {**ARMS, "right_ee": ArmBinding(
            ("right_joint", "right_pitch", "right_wrist"), "right_flange", "follow2_joints",
            (1, 1, 1), (0, 0, 0), ((-0.75, 0.75), (-0.8, 0.8), (-0.8, 0.8)),
        )}
        m = mujoco.MjModel.from_xml_string(contact_model_xml(0.671))
        data = mujoco.MjData(m)
        mujoco.mj_kinematics(m, data)
        reference = {"session_id": "field-mock", "observation_version": 9}
        state = {}
        for arm, binding in bindings.items():
            site = m.site(binding.flange_site).id
            state[arm] = {
                "position": data.site_xpos[site].tolist(),
                "rotation_rpy": Rotation.from_matrix(data.site_xmat[site].reshape(3, 3)).as_euler("xyz").tolist(),
                "gripper": 0.6,
            }
        record = {"kind": "preview", **reference, "index": 4, "embodiment": EMBODIMENT, "state": state,
                  "extra_state": {"follow1_joints": [0], "follow2_joints": [0, 0, 0]},
                  "candidate_actions": {
                      arm: {key: [value] * 32 for key, value in pose.items()} for arm, pose in state.items()
                  }}
        measured_turn = {
            "turn_rad": 0.4, "loosening_direction": 1, "thread_lead_m": 0.0036,
            "limits": asdict(TurnLimits(0.6, 0.002, 0.001, 0.02)),
        }
        contact_plan = {
            **reference, "phase": "turn", "socket_id": "moved-socket", "socket_geoms": ["socket_shell"],
            "contact_pad_geoms": ["right_pad"], "bulb_currently_held": True,
            "socket_axis": asdict(SocketAxis((0, 0.5, 0.698), (0, 0, 1), 0.013, 0.0002, 0.0003)),
            "flange_to_grasp_m": [-0.3, 0, 0.04], "parameters": measured_turn,
            "exposed_bulb": asdict(HeldBulb("installed", "right", (-0.3, 0, 0.04), (1, 0, 0, 0), (0.02, 0.02, 0.019))),
        }
        setup = {
            **reference, "model_xml": "fixture.xml", "arms": {arm: asdict(item) for arm, item in bindings.items()},
            "fixed_joint_positions": {}, "measured_grippers": {arm: 0.6 for arm in bindings},
            "obstacles": ["socket_shell"], "sweep_limits": asdict(LIMITS),
            "approach_limits": {"min_clearance_m": 0, "min_joint_margin_rad": 0},
            "contact_plan": contact_plan,
        }
        with TemporaryDirectory() as directory:
            root = Path(directory)
            scene, calls, geometry = root / "site.json", root / "calls.jsonl", root / "fixture.xml"
            scene.write_text(json.dumps(setup), encoding="utf-8")
            calls.write_text(json.dumps(record) + "\n", encoding="utf-8")
            geometry.write_text(contact_model_xml(0.671), encoding="utf-8")

            result = review_setup(scene, calls, 4, plan_contact=True)
            self.assertTrue(result["accepted_model_path"], result)
            self.assertFalse(result["thread_contact_modeled"])
            self.assertAlmostEqual(result["candidate_motion"]["net_axis_rotation_rad"], 0.4)
            self.assertGreater(result["candidate_motion"]["grasp_axial_displacement_m"], 0)
            self.assertAlmostEqual(result["wallx_motion"]["net_axis_rotation_rad"], 0)

            record["kind"] = "capture"
            record.pop("candidate_actions")
            calls.write_text(json.dumps(record) + "\n", encoding="utf-8")
            independent = review_setup(scene, calls, 4, plan_contact=True)
            self.assertTrue(independent["accepted_model_path"], independent)
            self.assertEqual(independent["candidate_motion"], result["candidate_motion"])
            self.assertEqual(independent["wallx_motion"], {"status": "unavailable"})
            captures = root / "captures"
            index, grounding = write_grounding_capture(
                captures, state=state, extra_state=record["extra_state"], reference=reference,
                socket_id="moved-socket", center=[0, 0.5, 0.698],
            )
            contact_plan["socket_grounding"] = grounding
            saved_axis = contact_plan.pop("socket_axis")
            scene.write_text(json.dumps(setup), encoding="utf-8")
            result = review_setup(scene, captures / "calls.jsonl", index, plan_contact=True)
            self.assertTrue(result["accepted_model_path"], result)
            self.assertAlmostEqual(result["candidate_motion"]["net_axis_rotation_rad"], 0.4)
            self.assertEqual(result["grounded_socket_axis"]["state_version"], reference["observation_version"])
            contact_plan.pop("socket_grounding")
            contact_plan["socket_axis"] = saved_axis

            contact_plan.update(phase="trial_lift",
                                parameters={"lift_m": 0.001, "max_lift_m": 0.002, "max_flange_step_m": 0.001})
            scene.write_text(json.dumps(setup), encoding="utf-8")
            result = review_setup(scene, calls, 4, plan_contact=True)
            self.assertTrue(result["accepted_model_path"], result)
            self.assertAlmostEqual(result["candidate_motion"]["net_axis_rotation_rad"], 0)
            self.assertAlmostEqual(result["candidate_motion"]["grasp_axial_displacement_m"], 0.001)

            geometry.write_text(contact_model_xml(0.718), encoding="utf-8")
            result = review_setup(scene, calls, 4, plan_contact=True)
            self.assertFalse(result["accepted_model_path"])
            self.assertIn("swept_clearance_below_limit", result["reasons"])
            stdout = StringIO()
            with redirect_stdout(stdout):
                self.assertEqual(main([str(scene), str(calls), "--index", "4", "--plan-contact"]), 1)
            self.assertEqual(json.loads(stdout.getvalue())["reasons"], ["swept_clearance_below_limit"])

            contact_plan["observation_version"] = 8
            scene.write_text(json.dumps(setup), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "from this EX001 capture"):
                review_setup(scene, calls, 4, plan_contact=True)


if __name__ == "__main__":
    unittest.main()
