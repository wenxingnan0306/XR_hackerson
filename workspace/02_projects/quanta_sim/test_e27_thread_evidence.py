import unittest
from dataclasses import replace
from math import pi, tau

from e27_thread_evidence import BulbMarker, ThreadFrame, TurnEvidenceLimits, assess_thread_turn


LIMITS = TurnEvidenceLimits(0.0036, 0.00005, 0.06, 0.001, 0.02, 0.001)


def frame(version, position=0.01, *, marker=None):
    return ThreadFrame(version, f"capture-{version}", "installed", "socket", position, 0.00002,
                       0.0001, 0.001, 0.0001, True, marker)


class ThreadEvidenceTests(unittest.TestCase):
    def observe(self, before, after, *, signed_turn=0.5, direction=1):
        return assess_thread_turn(before, after, commanded_turn_rad=signed_turn,
                                  loosening_direction=direction, limits=LIMITS)

    def test_marker_rotation_across_wrap_is_checked_against_measured_lead(self):
        before = frame(1, marker=BulbMarker("printed-mark", 3, 0.02))
        turn = tau - 6
        after = frame(2, position=0.01 + LIMITS.measured_lead_m * turn / tau,
                      marker=BulbMarker("printed-mark", -3, 0.02))
        measurement = self.observe(before, after)
        self.assertEqual(measurement.status, "verified_rotation")
        self.assertAlmostEqual(measurement.rotation_interval_rad[0], turn - 0.04)
        reverse = self.observe(before, after, signed_turn=-0.5, direction=-1)
        self.assertEqual(reverse.status, "wrong_direction")

    def test_axial_only_needs_confirmed_engagement_and_does_not_report_angle(self):
        start, end = frame(1), frame(2, position=0.01019)
        measurement = self.observe(start, end)
        self.assertEqual(measurement.status, "axial_progress_only")
        self.assertIsNone(measurement.rotation_interval_rad)
        self.assertEqual(self.observe(start, replace(end, thread_engaged=None)).status, "insufficient_evidence")
        self.assertEqual(self.observe(start, frame(2, position=0.01004)).status, "insufficient_evidence")
        self.assertEqual(self.observe(start, frame(2, position=0.011)).status, "contradictory_axial_motion")

    def test_fixed_socket_does_not_require_unmeasured_fixture_displacement(self):
        before, after = (replace(frame(version, position=position), socket_translation_m=None,
                                 socket_rotation_rad=None)
                         for version, position in ((1, 0.01), (2, 0.01019)))
        limits = replace(LIMITS, max_socket_translation_m=None, max_socket_rotation_rad=None)
        result = assess_thread_turn(before, after, commanded_turn_rad=0.5, loosening_direction=1,
                                    limits=limits, socket_fixed=True)
        self.assertEqual(result.status, "axial_progress_only")
        with self.assertRaisesRegex(ValueError, "bounds"):
            assess_thread_turn(before, after, commanded_turn_rad=0.5, loosening_direction=1, limits=limits)

    def test_apparent_rotation_cannot_hide_moving_socket_slip_or_wrong_pitch(self):
        before = frame(1, marker=BulbMarker("print", 0, 0.01))
        after = frame(2, marker=BulbMarker("print", 0.48, 0.01))
        self.assertEqual(self.observe(before, after).status, "contradictory_axial_motion")
        self.assertEqual(self.observe(before, replace(after, socket_rotation_rad=0.03)).status, "socket_moved")
        self.assertEqual(self.observe(before, replace(after, grip_drift_m=0.002)).status, "grip_slipped")
        self.assertEqual(self.observe(before, replace(after, marker=BulbMarker("other", 0.48, 0.01))).status,
                         "insufficient_evidence")

    def test_exact_half_turn_stale_frames_and_replaced_bulbs_are_rejected(self):
        before = frame(1, marker=BulbMarker("print", 0, 0.02))
        after = frame(2, marker=BulbMarker("print", 3.12, 0.02))
        self.assertEqual(self.observe(before, after).status, "ambiguous_marker_rotation")
        with self.assertRaisesRegex(ValueError, "sub-half-turn"):
            self.observe(before, after, signed_turn=pi)
        with self.assertRaisesRegex(ValueError, "increasing captures"):
            self.observe(before, replace(after, capture_id=before.capture_id))
        with self.assertRaisesRegex(ValueError, "same bulb"):
            self.observe(before, replace(after, bulb_id="loose-bulb"))


if __name__ == "__main__":
    unittest.main()
