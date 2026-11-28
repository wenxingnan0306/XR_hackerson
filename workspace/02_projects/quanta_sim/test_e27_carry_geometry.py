import json
import unittest
from dataclasses import asdict
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco

from e27_geometry import HeldContacts, review_setup
from e27_offline import ReleaseFrame
from e27_transfer import HeldBulb, TransferLimits, TrayInterior
from e27_urdf import HELD_BULB_GEOM, attach_held_bulb
from e27_vla_review import ApproachLimits
from test_e27_geometry import ARMS, LIMITS, checker, model, model_xml, preview_record, recorded_path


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


if __name__ == "__main__":
    unittest.main()
