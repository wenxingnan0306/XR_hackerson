import unittest
from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from e27_offline import ReleaseFrame, TurnLimits
from e27_thread_evidence import BulbMarker
from e27_transfer import TrayLanding
from e27_workflow import E27Workflow, Fact, Observation, PAUSE_FACTS, ProbeLimits, Step, score_a_case, select_target
from test_e27_thread_evidence import LIMITS as TURN_EVIDENCE_LIMITS, frame as thread_frame
from test_e27_transfer import HELD as CARRIED_BULB, LIMITS as CARRY_LIMITS, TRAY as CARRY_TRAY, request as carry_request


SEATED = {Fact.SUPPORTED_BY_SOCKET, Fact.THREAD_ENGAGED}
HOLD = {Fact.HELD, Fact.ALIGNED, Fact.SOCKET_STABLE, Fact.STOPPED}
TRAY = {Fact.SUPPORTED_BY_TRAY, Fact.INSIDE_TRAY}
PROBE_LIMITS = ProbeLimits(0.002, 0.001, 0.001, 0.02)


def observation(target, version, *facts):
    return Observation(version, f"capture-{version}", target, frozenset({Fact.WORKSPACE_CLEAR, *facts}))


class WorkflowTests(unittest.TestCase):
    def new_episode(self, target=None):
        if target is None:
            target = select_target([("installed", "socket")], "tray", protected_ids={"similar"})
        return E27Workflow(observation(target, 0))

    def advance(self, episode, step, facts, *, source="harness", **details):
        frame = observation(episode.observation.target, episode.observation.version + 1, *facts)
        ticket = episode.begin(step, version=episode.observation.version, source=source,
                               candidate_reviewed=source == "wallx")
        return episode.finish(ticket, frame, **details)

    def engaged_episode(self, episode, *, source="wallx"):
        self.advance(episode, Step.ALIGN, SEATED | {Fact.ALIGNED}, source=source)
        self.advance(episode, Step.GRASP, SEATED | HOLD)
        self.advance(episode, Step.TURN, SEATED | HOLD, verified_loosening_rad=0.4)
        return episode

    def regrasp(self, episode, *, intervene=False):
        self.advance(episode, Step.OPEN_FOR_REGRASP, SEATED | {Fact.GRIPPER_OPEN})
        self.advance(episode, Step.CLEAR_FINGERS, PAUSE_FACTS)
        if intervene:
            episode.pause_for_interference()
            first_post_interference = episode.observation.version + 2
            fresh = observation(episode.observation.target, first_post_interference,
                                *PAUSE_FACTS, Fact.RELOCALIZED)
            episode.resume(fresh, interference_ended_at=first_post_interference - 1, operator_resumed=True)
        self.advance(episode, Step.RESET_WRIST, PAUSE_FACTS | {Fact.WRIST_RESET})
        self.advance(episode, Step.ALIGN, SEATED | {Fact.ALIGNED})
        self.advance(episode, Step.GRASP, SEATED | HOLD)
        self.advance(episode, Step.TURN, SEATED | HOLD, verified_loosening_rad=0.3)

    def probe(self, episode, *, measured_gap=0.006):
        target = episode.observation.target
        start = episode.observation.version
        ticket = episode.begin(Step.TRIAL_LIFT, version=start)
        frames = tuple(
            ReleaseFrame(version, f"capture-{version}", target.bulb_id, target.socket_id,
                         measured_gap, 0.0005, 0.0001, 0.0001, 0.001)
            for version in (start + 1, start + 2)
        )
        physically_engaged = SEATED if measured_gap < PROBE_LIMITS.min_clearance_m else set()
        return episode.finish(ticket, observation(target, start + 2, *HOLD, *physically_engaged),
                              probe_frames=frames, probe_limits=PROBE_LIMITS)

    def place(self, episode, *, stable=True, protected=True):
        self.advance(episode, Step.TRANSFER, TRAY | HOLD)
        self.advance(episode, Step.OPEN_AT_TRAY, TRAY | {Fact.GRIPPER_OPEN})
        next_version = episode.observation.version + 1
        ticket = episode.begin(Step.VERIFY_PLACEMENT, version=episode.observation.version)
        evidence = TRAY | {Fact.BULB_INTACT, Fact.SOCKET_UNCHANGED_DURING_TASK, Fact.FINGERS_CLEAR}
        if stable:
            evidence.add(Fact.PLACEMENT_STABLE)
        final = observation(episode.observation.target, next_version, *evidence)
        if protected:
            final = replace(final, observed_unchanged_ids=episode.observation.target.protected_ids)
        return episode.finish(ticket, final)

    def test_six_a_list_scores_from_verified_milestones(self):
        for case in range(1, 7):
            with self.subTest(case=case):
                episode = self.engaged_episode(self.new_episode(), source="harness" if case == 4 else "wallx")
                if case in (2, 3, 4, 5, 6):
                    self.regrasp(episode, intervene=case == 5)
                self.assertEqual(self.probe(episode), "observed")
                self.assertEqual(self.place(episode), "observed")
                self.assertEqual(score_a_case(case, episode.evidence)["score"], 10)
                self.assertEqual(episode.allowed_steps, ())

    def test_blind_scene_with_two_sockets_requires_instruction_grounding(self):
        pairs = [("left_bulb", "rear_socket"), ("right_bulb", "front_socket")]
        with self.assertRaisesRegex(ValueError, "single intended"):
            select_target(pairs, "new_tray")
        target = select_target(pairs, "new_tray", socket_hint="rear_socket",
                               protected_ids=("right_bulb", "loose_lookalike"))
        episode = self.engaged_episode(self.new_episode(target))
        self.regrasp(episode, intervene=True)
        self.assertEqual(episode.epoch, 1)
        self.assertEqual(self.probe(episode), "observed")
        self.assertEqual(self.place(episode, protected=False), "observed")
        self.assertEqual(score_a_case(6, episode.evidence)["score"], 8)

    def test_grip_cannot_open_while_unsupported_or_before_clean_separation(self):
        episode = self.engaged_episode(self.new_episode())
        target = episode.observation.target
        episode.refresh(observation(target, episode.observation.version + 1, *HOLD))
        with self.assertRaisesRegex(ValueError, "physical preconditions"):
            episode.begin(Step.OPEN_FOR_REGRASP, version=episode.observation.version)
        with self.assertRaisesRegex(ValueError, "cannot start"):
            episode.begin(Step.TRANSFER, version=episode.observation.version)
        self.assertEqual(self.probe(episode, measured_gap=0.001), "insufficient_evidence")
        self.assertNotIn("fully_out", episode.evidence)
        self.assertIn(Step.TURN, episode.allowed_steps)

    def test_client_receipt_reuse_stale_capture_and_slip_cannot_advance(self):
        episode = self.engaged_episode(self.new_episode())
        start = episode.observation
        ticket = episode.begin(Step.TURN, version=start.version)
        with self.assertRaisesRegex(ValueError, "cannot start"):
            episode.begin(Step.TURN, version=start.version)
        with self.assertRaisesRegex(ValueError, "non-replayed"):
            episode.finish(ticket, replace(start, version=start.version + 1), verified_loosening_rad=0.5)
        other_target = replace(start.target, bulb_id="loose-distractor")
        with self.assertRaisesRegex(ValueError, "locked"):
            episode.finish(ticket, observation(other_target, start.version + 1, *HOLD),
                           verified_loosening_rad=0.5)
        with self.assertRaisesRegex(ValueError, "observed loosening"):
            episode.finish(ticket, observation(start.target, start.version + 1, *HOLD),
                           verified_loosening_rad=0.0)
        episode.mark_unknown(ticket)
        self.assertTrue(episode.halted)
        self.assertEqual(episode.allowed_steps, ())

    def test_human_pause_requires_relocalization_and_operator_clearance(self):
        episode = self.engaged_episode(self.new_episode())
        self.advance(episode, Step.OPEN_FOR_REGRASP, SEATED | {Fact.GRIPPER_OPEN})
        self.advance(episode, Step.CLEAR_FINGERS, PAUSE_FACTS)
        episode.pause_for_interference()
        self.assertTrue(episode.interference_ready)
        old = episode.observation
        with self.assertRaisesRegex(ValueError, "relocalized"):
            episode.resume(observation(old.target, old.version + 2, *PAUSE_FACTS),
                           interference_ended_at=old.version + 1, operator_resumed=True)
        with self.assertRaisesRegex(ValueError, "operator"):
            episode.resume(observation(old.target, old.version + 2, *PAUSE_FACTS, Fact.RELOCALIZED),
                           interference_ended_at=old.version + 1, operator_resumed=False)
        self.assertEqual(score_a_case(5, {"fully_out", "in_tray_stable", "no_damage"})["score"], 5)

    def test_pause_request_blocks_new_actions_while_in_flight_step_is_resolved(self):
        episode = self.engaged_episode(self.new_episode())
        start = episode.observation
        ticket = episode.begin(Step.TURN, version=start.version)
        episode.pause_for_interference()
        self.assertEqual(episode.allowed_steps, ())
        self.assertFalse(episode.interference_ready)
        newer = observation(start.target, start.version + 1, *HOLD, *SEATED, Fact.QUEUE_EMPTY)
        with self.assertRaisesRegex(ValueError, "pending action"):
            episode.resume_without_interference(newer, operator_resumed=True)
        self.assertEqual(episode.finish(ticket, newer, verified_loosening_rad=0.3), "observed")
        self.assertEqual(episode.allowed_steps, ())
        self.assertFalse(episode.interference_ready)
        resumed = replace(newer, version=newer.version + 1, capture_id="after-pause")
        episode.resume_without_interference(resumed, operator_resumed=True)
        self.assertIn(Step.TURN, episode.allowed_steps)
        self.assertEqual(episode.epoch, 1)
        self.assertNotIn("turn_after_interference", episode.evidence)

    def test_parked_arm_can_wait_for_judge_when_fixture_support_is_observed_but_engagement_is_unknown(self):
        episode = self.engaged_episode(self.new_episode())
        self.advance(episode, Step.OPEN_FOR_REGRASP, SEATED | {Fact.GRIPPER_OPEN})
        self.advance(episode, Step.CLEAR_FINGERS, PAUSE_FACTS)
        episode.pause_for_interference()
        old = episode.observation
        newer = observation(old.target, old.version + 1, *(PAUSE_FACTS - {Fact.THREAD_ENGAGED}))
        episode.refresh(newer)
        self.assertTrue(episode.interference_ready)
        self.assertEqual(episode.allowed_steps, ())
        post_human = observation(old.target, newer.version + 1, *PAUSE_FACTS, Fact.RELOCALIZED)
        episode.resume(post_human, interference_ended_at=newer.version, operator_resumed=True)
        self.assertEqual(episode.allowed_steps, (Step.RESET_WRIST,))

    def test_axial_progress_permits_replanning_without_fabricating_first_turn_score(self):
        episode = self.new_episode()
        self.advance(episode, Step.ALIGN, SEATED | {Fact.ALIGNED})
        self.advance(episode, Step.GRASP, SEATED | HOLD)
        start = episode.observation
        finish = observation(start.target, start.version + 1, *SEATED, *HOLD)
        ticket = episode.begin(Step.TURN, version=start.version)
        before, after = thread_frame(start.version), thread_frame(finish.version, position=0.0102)
        result = episode.finish_observed_turn(ticket, finish, before, after, commanded_turn_rad=0.5,
                                              loosening_direction=1, limits=TURN_EVIDENCE_LIMITS)
        self.assertEqual(result.status, "axial_progress_only")
        self.assertNotIn("first_turn", episode.evidence)
        self.assertIn(Step.OPEN_FOR_REGRASP, episode.allowed_steps)
        self.regrasp(episode)
        self.assertNotIn("first_turn", episode.evidence)
        self.assertIn("regrasp_and_continue", episode.evidence)
        self.assertEqual(score_a_case(2, episode.evidence)["score"], 3)

    def test_rotation_capture_cannot_use_an_older_turn_or_replay_wrong_direction(self):
        episode = self.engaged_episode(self.new_episode())
        self.regrasp(episode, intervene=True)
        start = episode.observation
        ticket = episode.begin(Step.TURN, version=start.version)
        finish = observation(start.target, start.version + 1, *SEATED, *HOLD)
        before = thread_frame(start.version, marker=BulbMarker("local-mark", 0, 0.02))
        after = thread_frame(finish.version, position=0.0098, marker=BulbMarker("local-mark", -0.35, 0.02))
        with self.assertRaisesRegex(ValueError, "pending step"):
            episode.finish_observed_turn(ticket, finish, replace(before, sequence=2), after, commanded_turn_rad=0.5,
                                         loosening_direction=1, limits=TURN_EVIDENCE_LIMITS)
        result = episode.finish_observed_turn(ticket, finish, before, after, commanded_turn_rad=0.5,
                                              loosening_direction=1, limits=TURN_EVIDENCE_LIMITS)
        self.assertEqual(result.status, "wrong_direction")
        self.assertTrue(episode.halted)

    def test_contradictory_turn_holds_and_consistent_marker_can_prove_first_segment(self):
        episode = self.new_episode()
        self.advance(episode, Step.ALIGN, SEATED | {Fact.ALIGNED})
        self.advance(episode, Step.GRASP, SEATED | HOLD)
        start = episode.observation
        ticket = episode.begin(Step.TURN, version=start.version)
        before = thread_frame(start.version, marker=BulbMarker("print", 0, 0.01))
        pose = BulbMarker("print", 0.4, 0.01)
        first = observation(start.target, start.version + 1, *SEATED, *HOLD)
        result = episode.finish_observed_turn(
            ticket, first, before, thread_frame(first.version, marker=pose),
            commanded_turn_rad=0.5, loosening_direction=1, limits=TURN_EVIDENCE_LIMITS,
        )
        self.assertEqual(result.status, "contradictory_axial_motion")
        self.assertEqual(episode.pending, ticket)
        self.assertEqual(episode.allowed_steps, ())

        later = observation(start.target, start.version + 2, *SEATED, *HOLD)
        result = episode.finish_observed_turn(
            ticket, later, before, thread_frame(later.version, position=0.01023, marker=pose),
            commanded_turn_rad=0.5, loosening_direction=1, limits=TURN_EVIDENCE_LIMITS,
        )
        self.assertEqual(result.status, "verified_rotation")
        self.assertEqual(score_a_case(2, episode.evidence)["criteria"]["first_turn"], 2)

    def test_placement_must_stay_in_tray_after_opening(self):
        episode = self.engaged_episode(self.new_episode())
        self.probe(episode)
        with self.assertRaisesRegex(ValueError, "verify_placement"):
            self.place(episode, stable=False)
        self.assertNotIn("in_tray_stable", episode.evidence)

    def test_transfer_replans_from_fresh_capture_and_requires_support_before_open(self):
        episode = self.engaged_episode(self.new_episode())
        self.probe(episode)
        start = episode.observation
        ticket = episode.begin(Step.TRANSFER, version=start.version)
        candidate = episode.preview_transfer(ticket, carry_request(), capture_id=start.capture_id,
                                             held=CARRIED_BULB, tray=CARRY_TRAY, limits=CARRY_LIMITS)
        self.assertEqual(candidate.stage, "raise_for_transfer")
        with self.assertRaisesRegex(ValueError, "locked tray"):
            episode.preview_transfer(ticket, carry_request(), capture_id=start.capture_id,
                                     held=CARRIED_BULB, tray=replace(CARRY_TRAY, tray_id="wrong"), limits=CARRY_LIMITS)
        fresh = observation(start.target, start.version + 1, Fact.HELD, Fact.STOPPED)
        self.assertEqual(episode.observe_transfer_segment(ticket, fresh), "observed_transfer_segment")
        self.assertEqual(episode.allowed_steps, (Step.TRANSFER,))
        with self.assertRaisesRegex(ValueError, "cannot start"):
            episode.begin(Step.OPEN_AT_TRAY, version=fresh.version)
        reacquired = episode.begin(Step.TRANSFER, version=fresh.version)
        with self.assertRaisesRegex(ValueError, "exact starting capture"):
            episode.preview_transfer(reacquired, carry_request(), capture_id=start.capture_id,
                                     held=CARRIED_BULB, tray=CARRY_TRAY, limits=CARRY_LIMITS)
        with self.assertRaisesRegex(ValueError, "retained bulb"):
            episode.observe_transfer_segment(reacquired, observation(start.target, fresh.version + 1, Fact.STOPPED))

    def test_low_release_clears_the_hover_deadlock_without_claiming_placement(self):
        episode = self.engaged_episode(self.new_episode())
        self.probe(episode)
        start = episode.observation
        ticket = episode.begin(Step.TRANSFER, version=start.version)
        hover = observation(start.target, start.version + 1, Fact.HELD, Fact.STOPPED)
        tray = CARRY_TRAY
        landing = TrayLanding(hover.version, hover.capture_id, start.target.bulb_id, tray.tray_id,
                              (0.003, 0.005), (-0.02, -0.025), (0.03, 0.04))
        with self.assertRaisesRegex(ValueError, "landing measurements"):
            episode.finish(ticket, hover)
        with self.assertRaisesRegex(ValueError, "current capture"):
            episode.finish(ticket, hover, landing=replace(landing, capture_id=start.capture_id),
                           landing_tray=tray, max_release_gap_m=0.006)
        self.assertEqual(episode.finish(ticket, hover, landing=landing, landing_tray=tray,
                                        max_release_gap_m=0.004), "tray_release_unverified")
        overhang = replace(landing, footprint_max_xy_m=(0.07, 0.04))
        self.assertEqual(episode.finish(ticket, hover, landing=overhang, landing_tray=tray,
                                        max_release_gap_m=0.006), "tray_release_unverified")
        self.assertEqual(episode.finish(ticket, hover, landing=landing, landing_tray=tray,
                                        max_release_gap_m=0.006), "observed")
        self.assertNotIn(Fact.SUPPORTED_BY_TRAY, episode.observation.facts)
        self.assertNotIn("in_tray", episode.evidence)

        refreshed = observation(start.target, hover.version + 1, Fact.HELD, Fact.STOPPED)
        episode.refresh(refreshed)
        with self.assertRaisesRegex(ValueError, "verified release gap"):
            episode.begin(Step.OPEN_AT_TRAY, version=refreshed.version)
        recheck = episode.begin(Step.TRANSFER, version=refreshed.version)
        actual = observation(start.target, refreshed.version + 1, Fact.HELD, Fact.STOPPED)
        episode.finish(recheck, actual, landing=replace(landing, sequence=actual.version, capture_id=actual.capture_id),
                       landing_tray=tray, max_release_gap_m=0.006)
        opened = episode.begin(Step.OPEN_AT_TRAY, version=actual.version)
        with self.assertRaisesRegex(ValueError, "physical evidence"):
            episode.finish(opened, observation(start.target, actual.version + 1, Fact.GRIPPER_OPEN))
        self.assertEqual(episode.finish(opened, observation(start.target, actual.version + 2,
                                                          *TRAY, Fact.GRIPPER_OPEN)), "observed")
        self.assertIn("in_tray", episode.evidence)
        self.assertNotIn("in_tray_stable", episode.evidence)

    def test_moved_lookalike_cannot_earn_points_after_it_is_returned(self):
        episode = self.engaged_episode(self.new_episode())
        latest = episode.observation
        updated = observation(latest.target, latest.version + 1, *latest.facts)
        episode.refresh(replace(updated, observed_moved_ids=frozenset({"similar"})))
        self.probe(episode)
        self.place(episode)
        self.assertEqual(score_a_case(6, episode.evidence)["score"], 8)

    def test_unreviewed_proposals_and_socket_motion_do_not_advance(self):
        episode = self.new_episode()
        with self.assertRaisesRegex(ValueError, "review the WALL-X"):
            episode.begin(Step.ALIGN, version=episode.observation.version, source="wallx")
        self.engaged_episode(episode)
        ticket = episode.begin(Step.TURN, version=episode.observation.version)
        moved = observation(episode.observation.target, episode.observation.version + 1, Fact.SOCKET_MOVED)
        self.assertEqual(episode.finish(ticket, moved, verified_loosening_rad=0.5), "socket_moved")
        self.assertTrue(episode.halted)

    def test_shifted_tilted_blind_scene_generates_bound_ex001_contact_block(self):
        locked = select_target([("bulb-on-riser", "higher-socket")], "rear-tray")
        episode = self.engaged_episode(self.new_episode(locked))
        start = episode.observation
        with self.assertRaisesRegex(ValueError, "free-space"):
            episode.begin(Step.TURN, version=start.version, source="wallx")
        ticket = episode.begin(Step.TURN, version=start.version)
        axis = Rotation.from_euler("y", 0.2).apply([0, 0, 1])
        offset = np.array([0.2, 0, 0])
        pivot = np.array([0.45, 0.16, 0.82])
        request = {"embodiment": "quanta_x1_pro/gripper-g", "observation": {"state": {
            "left_ee": {"position": (pivot - offset + 0.05 * axis).tolist(), "rotation_rpy": [0]*3, "gripper": 0.4},
            "right_ee": {"position": [0.4, -0.3, 0.8], "rotation_rpy": [0]*3, "gripper": 0.7},
        }}}
        geometry = dict(arm="left", axis_point_m=pivot, axis_out=axis, flange_to_grasp_m=offset,
                        turn_rad=0.35, loosening_direction=1, thread_lead_m=0.0036,
                        limits=TurnLimits(0.5, 0.002, 0.001, 0.01))
        with self.assertRaisesRegex(ValueError, "exact observation"):
            episode.preview_contact(ticket, request, capture_id="older-frame", **geometry)
        block = episode.preview_contact(ticket, request, capture_id=start.capture_id, **geometry)["actions"]
        poses = block["left_ee"]
        grasp = np.asarray(poses["position"]) + Rotation.from_euler("xyz", poses["rotation_rpy"]).apply(offset)
        rise = geometry["thread_lead_m"] * geometry["turn_rad"] / (2 * np.pi)
        np.testing.assert_allclose(grasp[-1] - grasp[0], rise * axis, atol=1e-10)
        self.assertEqual(block["right_ee"]["position"], [[0.4, -0.3, 0.8]] * 32)


if __name__ == "__main__":
    unittest.main()
