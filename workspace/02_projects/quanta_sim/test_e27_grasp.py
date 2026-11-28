import unittest
from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from e27_grasp import ContactBand, JawCalibration, generate_pregrasps, pregrasp_prediction, rank_pregrasps
from e27_offline import SocketAxis
from e27_vla_review import ApproachLimits
from e27_workflow import select_target
from test_e27_geometry import checker, model, recorded_path


TARGET = select_target([("installed", "socket")], "tray", protected_ids=["lookalike"])
AXIS = SocketAxis((0.3, 0.5, 0.6), (0, 0, 1), 0.0135, 0.0005, 0.0005)
BAND = ContactBand("installed", "socket", (0.3, 0.5, 0.66), 0.04, 0.02, 0.06)
JAW = JawCalibration((0, 0, 0), (0, 0, -1), (1, 0, 0), 0.08, 0.01, 0.01, 0.01)
OPTIONS = dict(azimuths_rad=[0], standoff_m=0.04, pad_clearance_m=0.003, max_coaxial_error_m=0.002)
APPROACH = ApproachLimits(0.1, 0.2, 0.005, 0.003, 0.05, 0.002, 0.02, 0.01, 0.01, 0.05)


class GraspCandidateTests(unittest.TestCase):
    def test_measured_noise_near_vertical_preserves_grasp_azimuth(self):
        expected = generate_pregrasps(TARGET, AXIS, BAND, {"right": JAW}, **OPTIONS)
        for outward in ((1e-8, -1e-9, 1), (-1e-9, 1e-8, 1)):
            measured = generate_pregrasps(TARGET, replace(AXIS, outward=outward), BAND,
                                          {"right": JAW}, **OPTIONS)
            for candidate, reference in zip(measured, expected, strict=True):
                actual = Rotation.from_euler("xyz", candidate.rotation_rpy)
                nominal = Rotation.from_euler("xyz", reference.rotation_rpy)
                self.assertLess((nominal.inv() * actual).magnitude(), 1e-7)
                np.testing.assert_allclose(candidate.pregrasp_position_m, reference.pregrasp_position_m, atol=1e-8)

    def test_tilted_socket_keeps_contact_center_and_uses_local_jaw_axes(self):
        outward = Rotation.from_euler("y", 0.25).apply([0, 0, 1])
        point = np.array(AXIS.point_m)
        center = tuple((point + 0.06 * outward).tolist())
        offset = (0.18, -0.01, 0.016)
        jaw = replace(JAW, flange_to_grasp_m=offset)
        candidates = generate_pregrasps(TARGET, replace(AXIS, outward=tuple(outward)),
                                       replace(BAND, center_m=center), {"right": jaw}, **OPTIONS)
        self.assertEqual({candidate.mode for candidate in candidates}, {"top", "side"})
        for candidate in candidates:
            r = Rotation.from_euler("xyz", candidate.rotation_rpy)
            approach = r.apply(jaw.approach_axis_flange)
            np.testing.assert_allclose(np.add(candidate.contact_position_m, r.apply(offset)), center, atol=1e-10)
            np.testing.assert_allclose(np.subtract(candidate.contact_position_m, candidate.pregrasp_position_m),
                                       0.04 * approach, atol=1e-10)
            self.assertAlmostEqual(float(approach @ outward), -1.0 if candidate.mode == "top" else 0.0)

    def test_wide_bulb_overhang_rejects_top_but_keeps_side_candidates(self):
        results = generate_pregrasps(TARGET, AXIS, replace(BAND, overhead_diameter_m=0.09),
                                     {"right": JAW, "left": replace(JAW, measured_opening_m=0.045)}, **OPTIONS)
        self.assertEqual([(item.arm, item.mode) for item in results], [("right", "side")])
        self.assertEqual(generate_pregrasps(TARGET, AXIS, replace(BAND, usable_axial_span_m=0.008),
                                           {"right": JAW}, **OPTIONS), ())

    def test_unrelated_bulb_off_axis_band_and_socket_overlap_are_rejected(self):
        for contact_band, message in (
            (replace(BAND, bulb_id="lookalike"), "locked bulb"),
            (replace(BAND, center_m=(0.32, 0.5, 0.66)), "not sufficiently coaxial"),
            (replace(BAND, center_m=(0.3, 0.5, 0.604)), "extends into the socket"),
        ):
            with self.subTest(contact_band=contact_band), self.assertRaisesRegex(ValueError, message):
                generate_pregrasps(TARGET, AXIS, contact_band, {"right": JAW}, **OPTIONS)

    def test_rank_uses_both_arms_and_selects_reachable_role_from_actual_fixture_model(self):
        fixture = model(obstacle_y=0.8)
        request, _ = recorded_path(fixture, [0, 0])
        right_candidates = generate_pregrasps(TARGET, AXIS, BAND, {"left": JAW, "right": JAW}, **OPTIONS)
        unverified = rank_pregrasps(request, right_candidates, limits=APPROACH)
        self.assertFalse(any(candidate.review.accepted for candidate in unverified))
        sweep = checker(fixture)
        for arm, y, observer_arm in (("right", 0.5, "left"), ("left", -0.5, "right")):
            with self.subTest(arm=arm):
                candidates = generate_pregrasps(
                    TARGET, replace(AXIS, point_m=(0.3, y, 0.6)), replace(BAND, center_m=(0.3, y, 0.66)),
                    {"left": JAW, "right": JAW}, **OPTIONS,
                )
                ranked = rank_pregrasps(request, candidates, limits=APPROACH, swept_check=sweep)
                winner = ranked[0]
                self.assertEqual((winner.candidate.arm, winner.candidate.mode), (arm, "top"))
                self.assertTrue(winner.review.accepted)
                self.assertFalse(any(x.review.accepted for x in ranked if x.candidate.arm == observer_arm))
                block = pregrasp_prediction(request, winner.candidate)["actions"]
                self.assertEqual(len(block[f"{arm}_ee"]["position"]), 32)
                self.assertEqual(block[f"{observer_arm}_ee"]["position"], [[0.3, -y, 0.7]] * 32)
                self.assertEqual(block[f"{observer_arm}_ee"]["gripper"], [0.6] * 32)


if __name__ == "__main__":
    unittest.main()
