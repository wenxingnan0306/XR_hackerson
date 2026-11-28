"""Evidence-driven E27 episode workflow for plan review and recorded runs.

This module neither sends commands nor treats a client receipt as a physical
observation. The caller supplies calibrated observations and verified outcomes.
"""

from dataclasses import dataclass
from enum import StrEnum
from math import isfinite

from e27_offline import ReleaseFrame, may_resume, plan_trial_lift, plan_turn, release_evidence
from e27_thread_evidence import ThreadFrame, TurnAssessment, assess_thread_turn
from e27_transfer import HeldBulb, TransferLimits, TrayInterior, TrayLanding, low_release_ready, plan_transfer_step


class Step(StrEnum):
    ALIGN = "align"
    GRASP = "grasp"
    TURN = "turn"
    OPEN_FOR_REGRASP = "open_for_regrasp"
    CLEAR_FINGERS = "clear_fingers"
    RESET_WRIST = "reset_wrist"
    TRIAL_LIFT = "trial_lift"
    TRANSFER = "transfer"
    OPEN_AT_TRAY = "open_at_tray"
    VERIFY_PLACEMENT = "verify_placement"


class Fact(StrEnum):
    WORKSPACE_CLEAR = "workspace_clear"
    ALIGNED = "aligned"
    HELD = "held"
    SUPPORTED_BY_SOCKET = "supported_by_socket"
    THREAD_ENGAGED = "thread_engaged"
    SOCKET_STABLE = "socket_stable"
    GRIPPER_OPEN = "gripper_open"
    FINGERS_CLEAR = "fingers_clear"
    STOPPED = "stopped"
    QUEUE_EMPTY = "queue_empty"
    WRIST_RESET = "wrist_reset"
    SUPPORTED_BY_TRAY = "supported_by_tray"
    INSIDE_TRAY = "inside_tray"
    PLACEMENT_STABLE = "placement_stable"
    SOCKET_UNCHANGED_DURING_TASK = "socket_unchanged_during_task"
    SOCKET_MOVED = "socket_moved"
    BULB_INTACT = "bulb_intact"
    BULB_DAMAGED = "bulb_damaged"
    RELOCALIZED = "relocalized"


@dataclass(frozen=True)
class Target:
    bulb_id: str
    socket_id: str
    tray_id: str
    protected_ids: frozenset[str] = frozenset()


def select_target(
    seated_pairs, tray_id: str, *, socket_hint=None, bulb_hint=None, protected_ids=(),
) -> Target:
    """Resolve the bulb by its current socket relationship and the instruction."""
    matches = {
        (bulb, socket) for bulb, socket in seated_pairs
        if (socket_hint is None or socket == socket_hint)
        and (bulb_hint is None or bulb == bulb_hint)
    }
    protected = frozenset(protected_ids)
    if len(matches) != 1:
        raise ValueError("observe or clarify the single intended socket-mounted bulb")
    bulb, socket = matches.pop()
    if not all((bulb, socket, tray_id)) or len({bulb, socket, tray_id}) != 3 or bulb in protected:
        raise ValueError("target, socket and tray must have distinct compatible identities")
    return Target(bulb, socket, tray_id, protected)


@dataclass(frozen=True)
class Observation:
    version: int
    capture_id: str
    target: Target
    facts: frozenset[Fact]
    observed_unchanged_ids: frozenset[str] = frozenset()
    observed_moved_ids: frozenset[str] = frozenset()


@dataclass(frozen=True)
class Ticket:
    step: Step
    source: str
    epoch: int
    action_id: int
    start_version: int
    start_capture_id: str


@dataclass(frozen=True)
class ProbeLimits:
    min_clearance_m: float
    max_grip_drift_m: float
    max_socket_translation_m: float | None = None
    max_socket_rotation_rad: float | None = None
    socket_fixed: bool = False
    min_probe_rise_m: float | None = None


NEXT = {
    None: (Step.ALIGN,),
    Step.ALIGN: (Step.GRASP,),
    Step.GRASP: (Step.TURN,),
    Step.TURN: (Step.TURN, Step.TRIAL_LIFT, Step.OPEN_FOR_REGRASP),
    Step.OPEN_FOR_REGRASP: (Step.CLEAR_FINGERS,),
    Step.CLEAR_FINGERS: (Step.RESET_WRIST,),
    Step.RESET_WRIST: (Step.ALIGN,),
    Step.TRIAL_LIFT: (Step.TRANSFER,),
    Step.TRANSFER: (Step.OPEN_AT_TRAY, Step.TRANSFER),
    Step.OPEN_AT_TRAY: (Step.VERIFY_PLACEMENT,),
    Step.VERIFY_PLACEMENT: (),
}
BEFORE = {
    Step.GRASP: {Fact.ALIGNED, Fact.SUPPORTED_BY_SOCKET},
    Step.TURN: {Fact.ALIGNED, Fact.HELD, Fact.SOCKET_STABLE, Fact.THREAD_ENGAGED},
    Step.TRIAL_LIFT: {Fact.HELD, Fact.STOPPED, Fact.SOCKET_STABLE},
    Step.OPEN_FOR_REGRASP: {Fact.HELD, Fact.STOPPED, Fact.SUPPORTED_BY_SOCKET, Fact.THREAD_ENGAGED},
    Step.CLEAR_FINGERS: {Fact.GRIPPER_OPEN, Fact.SUPPORTED_BY_SOCKET, Fact.THREAD_ENGAGED},
    Step.RESET_WRIST: {Fact.GRIPPER_OPEN, Fact.SUPPORTED_BY_SOCKET, Fact.THREAD_ENGAGED, Fact.FINGERS_CLEAR},
    Step.TRANSFER: {Fact.HELD},
    Step.OPEN_AT_TRAY: {Fact.HELD, Fact.STOPPED},
    Step.VERIFY_PLACEMENT: {Fact.GRIPPER_OPEN, Fact.SUPPORTED_BY_TRAY},
}
AFTER = {
    Step.ALIGN: {Fact.ALIGNED, Fact.SUPPORTED_BY_SOCKET},
    Step.GRASP: {Fact.ALIGNED, Fact.HELD, Fact.SOCKET_STABLE},
    Step.TURN: {Fact.HELD, Fact.SOCKET_STABLE},
    Step.OPEN_FOR_REGRASP: BEFORE[Step.CLEAR_FINGERS],
    Step.CLEAR_FINGERS: BEFORE[Step.RESET_WRIST],
    Step.RESET_WRIST: BEFORE[Step.RESET_WRIST] | {Fact.WRIST_RESET},
    Step.TRIAL_LIFT: {Fact.HELD},
    Step.TRANSFER: {Fact.HELD, Fact.STOPPED},
    Step.OPEN_AT_TRAY: {Fact.GRIPPER_OPEN, Fact.SUPPORTED_BY_TRAY, Fact.INSIDE_TRAY},
    Step.VERIFY_PLACEMENT: {Fact.FINGERS_CLEAR, Fact.SUPPORTED_BY_TRAY, Fact.INSIDE_TRAY, Fact.PLACEMENT_STABLE},
}
PARKED_FOR_INTERFERENCE = {Fact.GRIPPER_OPEN, Fact.FINGERS_CLEAR, Fact.SUPPORTED_BY_SOCKET,
                           Fact.STOPPED, Fact.QUEUE_EMPTY}
PAUSE_FACTS = PARKED_FOR_INTERFERENCE | {Fact.THREAD_ENGAGED}
TRAY_SUPPORT = {Fact.SUPPORTED_BY_TRAY, Fact.INSIDE_TRAY}
HAZARDS = {Fact.SOCKET_MOVED, Fact.BULB_DAMAGED}


class E27Workflow:
    def __init__(self, initial: Observation):
        if not initial.capture_id or type(initial.version) is not int:
            raise ValueError("the initial scene must have a capture ID and observation version")
        self.observation = initial
        self.last_step = None
        self.epoch = 0
        self.pending = None
        self.halted = bool(HAZARDS.intersection(initial.facts))
        self.paused = False
        self._action_id = 0
        self._captures = {initial.capture_id}
        self._moved_ids = set(initial.observed_moved_ids)
        self._regrabbed = False
        self._observed_turn_segments = 0
        self._did_intervene = False
        self._pause_version = None
        self._tray_release_capture = None
        self.evidence = set()

    @property
    def allowed_steps(self):
        if self.halted or self.paused or self.pending is not None:
            return ()
        return NEXT[self.last_step]

    def begin(self, step: Step, *, version: int, source: str = "harness", candidate_reviewed: bool = False) -> Ticket:
        step = Step(step)
        if step not in self.allowed_steps:
            raise ValueError("step cannot start in the current workflow state")
        if version != self.observation.version or Fact.WORKSPACE_CLEAR not in self.observation.facts:
            raise ValueError("the step needs the latest observation and a clear workspace")
        if not BEFORE.get(step, set()) <= self.observation.facts:
            raise ValueError(f"missing physical preconditions for {step.value}")
        if (step == Step.OPEN_AT_TRAY and not TRAY_SUPPORT <= self.observation.facts
                and self._tray_release_capture != self.observation.capture_id):
            raise ValueError("observe tray support or a verified release gap before opening")
        if source not in ("harness", "wallx"):
            raise ValueError("unknown action source")
        if source == "wallx" and step != Step.ALIGN:
            raise ValueError("WALL-X is limited to a verified free-space approach in this workflow")
        if source == "wallx" and candidate_reviewed is not True:
            raise ValueError("review the WALL-X action block before using it")
        self._action_id += 1
        self.pending = Ticket(step, source, self.epoch, self._action_id, version, self.observation.capture_id)
        return self.pending

    def _fresh(self, newer: Observation):
        if (type(newer.version) is not int or newer.version <= self.observation.version
                or not newer.capture_id or newer.capture_id in self._captures):
            raise ValueError("a fresh, non-replayed observation is required")
        if newer.target != self.observation.target:
            raise ValueError("the locked bulb, socket, tray or protected objects changed")

    def _accept(self, newer: Observation):
        self.observation = newer
        self._captures.add(newer.capture_id)
        self._moved_ids.update(newer.observed_moved_ids)
        self.halted |= bool(HAZARDS.intersection(newer.facts))

    def refresh(self, newer: Observation):
        if self.pending is not None or self.halted:
            raise ValueError("resolve the current action or halt before refreshing the plan")
        self._fresh(newer)
        self._accept(newer)

    def _require_ticket(self, ticket):
        if self.pending is None or ticket != self.pending:
            raise ValueError("no matching in-flight step")

    def preview_contact(self, ticket: Ticket, request, *, capture_id: str, **geometry):
        """Produce an EX001 action-block candidate from the triggering capture."""
        self._require_ticket(ticket)
        if capture_id != ticket.start_capture_id:
            raise ValueError("candidate requires the exact observation that started the step")
        if ticket.step == Step.TURN:
            return plan_turn(request, **geometry)
        if ticket.step == Step.TRIAL_LIFT:
            return plan_trial_lift(request, **geometry)
        raise ValueError("this step does not have an offline contact planner")

    def preview_transfer(
        self, ticket: Ticket, request, *, capture_id: str, held: HeldBulb, tray: TrayInterior, limits: TransferLimits,
    ):
        """Preview one carry segment for the already verified, released target."""
        self._require_ticket(ticket)
        target = self.observation.target
        if (ticket.step != Step.TRANSFER or capture_id != ticket.start_capture_id
                or held.bulb_id != target.bulb_id or tray.tray_id != target.tray_id
                or "fully_out" not in self.evidence):
            raise ValueError("transfer needs the released target, locked tray and exact starting capture")
        return plan_transfer_step(request, held=held, tray=tray, limits=limits)

    def observe_transfer_segment(self, ticket: Ticket, newer: Observation):
        """Rebind the next carry segment without claiming the tray supports the bulb."""
        self._require_ticket(ticket)
        self._fresh(newer)
        if ticket.step != Step.TRANSFER:
            raise ValueError("the pending action is not a transfer segment")
        if HAZARDS.intersection(newer.facts):
            return self.finish(ticket, newer)
        if not {Fact.HELD, Fact.STOPPED} <= newer.facts:
            raise ValueError("the stopped arm and retained bulb must be observed before continuing transfer")
        self.pending = None
        self._accept(newer)
        return "observed_transfer_segment"

    def _finish(self, step, newer):
        self.last_step = step
        self.pending = None
        self._accept(newer)

    def finish_observed_turn(
        self, ticket: Ticket, newer: Observation, before: ThreadFrame, after: ThreadFrame, **turn_options,
    ):
        """Use independent video or measurement evidence for a pending turn."""
        self._require_ticket(ticket)
        self._fresh(newer)
        if (ticket.step != Step.TURN
                or (before.sequence, before.capture_id) != (ticket.start_version, ticket.start_capture_id)
                or (after.sequence, after.capture_id) != (newer.version, newer.capture_id)
                or (before.bulb_id, before.socket_id) != (newer.target.bulb_id, newer.target.socket_id)):
            raise ValueError("turn evidence does not match the pending step and its locked scene")
        if (Fact.THREAD_ENGAGED in newer.facts) != (after.thread_engaged is True):
            raise ValueError("turn capture contradicts the current thread engagement evidence")
        assessment = assess_thread_turn(before, after, **turn_options)
        if HAZARDS.intersection(newer.facts):
            return TurnAssessment(self.finish(ticket, newer))
        if assessment.status in {"socket_moved", "grip_slipped", "wrong_direction"}:
            self._accept(newer)
            self.mark_unknown(ticket)
        elif assessment.status in {"verified_rotation", "axial_progress_only"}:
            if not AFTER[Step.TURN] <= newer.facts or Fact.STOPPED not in newer.facts:
                raise ValueError("verify the socket, grip and stopped state before accepting turning evidence")
            if assessment.status == "verified_rotation":
                self.finish(ticket, newer, verified_loosening_rad=assessment.rotation_interval_rad[0])
            else:
                self.evidence.add("axial_thread_progress")
                self._observed_turn_segments += 1
                self._finish(Step.TURN, newer)
        return assessment

    def finish(
        self, ticket: Ticket, newer: Observation, *, verified_loosening_rad=None,
        probe_frames: tuple[ReleaseFrame, ...] = (), probe_limits: ProbeLimits | None = None,
        landing: TrayLanding | None = None, landing_tray: TrayInterior | None = None,
        max_release_gap_m: float | None = None,
    ):
        """Accept measured evidence for one step, or preserve the uncertainty."""
        self._require_ticket(ticket)
        self._fresh(newer)
        step = ticket.step
        if HAZARDS.intersection(newer.facts):
            self._accept(newer)
            self.mark_unknown(ticket)
            return "socket_moved" if Fact.SOCKET_MOVED in newer.facts else "bulb_damaged"
        if not AFTER[step] <= newer.facts:
            raise ValueError(f"missing physical evidence for {step.value}")
        if step == Step.TURN:
            if verified_loosening_rad is None or not isfinite(verified_loosening_rad) or verified_loosening_rad <= 0:
                raise ValueError("need observed loosening of the bulb relative to the socket")
            if self._observed_turn_segments == 0:
                self.evidence.add("first_turn")
            self._observed_turn_segments += 1
            if self._regrabbed:
                self.evidence.add("regrasp_and_continue")
            if self._did_intervene:
                self.evidence.add("turn_after_interference")
        elif step == Step.TRIAL_LIFT:
            if probe_limits is None or not probe_frames or probe_frames[-1].sequence != newer.version:
                raise ValueError("need trial-lift evidence ending at the accepted observation")
            target = self.observation.target
            if any(frame.bulb_id != target.bulb_id or frame.socket_id != target.socket_id for frame in probe_frames):
                raise ValueError("trial lift observed a different bulb or socket")
            if any(frame.capture_id in self._captures for frame in probe_frames):
                raise ValueError("trial lift reused a previous capture")
            if probe_frames[-1].capture_id != newer.capture_id:
                raise ValueError("trial lift evidence does not match the accepted capture")
            result = release_evidence(
                probe_frames, lift_started_after=ticket.start_version,
                min_clearance_m=probe_limits.min_clearance_m,
                max_grip_drift_m=probe_limits.max_grip_drift_m,
                max_socket_translation_m=probe_limits.max_socket_translation_m,
                max_socket_rotation_rad=probe_limits.max_socket_rotation_rad,
                socket_fixed=probe_limits.socket_fixed,
                min_probe_rise_m=probe_limits.min_probe_rise_m,
            )
            if result in {"socket_moved", "grip_slipped"}:
                self._accept(newer)
                self.mark_unknown(ticket)
                return result
            if result != "released":
                if {Fact.STOPPED, Fact.THREAD_ENGAGED, Fact.SUPPORTED_BY_SOCKET} <= newer.facts:
                    self._finish(Step.TURN, newer)
                return result
            if Fact.THREAD_ENGAGED in newer.facts:
                return "insufficient_evidence"
            self.evidence.add("fully_out")
        elif step == Step.GRASP:
            self.evidence.add("grasp_secure")
            self._regrabbed = self._observed_turn_segments > 0
        elif step == Step.TRANSFER and not TRAY_SUPPORT <= newer.facts:
            target = newer.target
            if (landing is None or landing_tray is None or max_release_gap_m is None
                    or (landing.sequence, landing.capture_id) != (newer.version, newer.capture_id)
                    or (landing.bulb_id, landing.tray_id) != (target.bulb_id, target.tray_id)):
                raise ValueError("need tray support or landing measurements for the current capture")
            if not low_release_ready(landing, landing_tray, max_release_gap_m):
                return "tray_release_unverified"
            self._tray_release_capture = newer.capture_id
        elif step == Step.OPEN_AT_TRAY:
            self.evidence.add("in_tray")
        elif step == Step.VERIFY_PLACEMENT:
            self.evidence.add("in_tray_stable")
            if Fact.SOCKET_UNCHANGED_DURING_TASK in newer.facts:
                self.evidence.add("socket_not_moved")
            if Fact.BULB_INTACT in newer.facts:
                self.evidence.add("no_damage")
            protected = newer.target.protected_ids
            if (protected and protected <= newer.observed_unchanged_ids
                    and not protected.intersection(self._moved_ids | newer.observed_moved_ids)):
                self.evidence.add("other_bulb_untouched")
        self._finish(step, newer)
        return "observed"

    def mark_unknown(self, ticket: Ticket):
        """A dispatched step with no reliable outcome cannot be replayed."""
        self._require_ticket(ticket)
        self.pending = None
        self.halted = True

    def pause_for_interference(self):
        """Prevent scheduling new steps while the current outcome is resolved."""
        if not self.paused:
            self._pause_version = self.observation.version
            self.paused = True

    @property
    def interference_ready(self):
        return (self.paused and not self.halted and self.pending is None
                and self.last_step in {Step.CLEAR_FINGERS, Step.RESET_WRIST}
                and PARKED_FOR_INTERFERENCE <= self.observation.facts)

    def resume(self, newer: Observation, *, interference_ended_at: int, operator_resumed: bool):
        if not self.interference_ready:
            raise ValueError("observe the parked arm and supported bulb before resuming after interference")
        self._fresh(newer)
        if HAZARDS.intersection(newer.facts):
            self._accept(newer)
            raise ValueError("socket movement or bulb damage prevents resuming")
        if not (PAUSE_FACTS | {Fact.RELOCALIZED}) <= newer.facts or not may_resume(
            paused_at=self._pause_version, interference_ended_at=interference_ended_at,
            rest_observed_at=newer.version, scene_reestimated_at=newer.version,
            workspace_clear=Fact.WORKSPACE_CLEAR in newer.facts,
            operator_resumed=operator_resumed, movement_pending=Fact.QUEUE_EMPTY not in newer.facts,
        ):
            raise ValueError("resume requires operator clearance and a fresh stopped and relocalized scene")
        self._accept(newer)
        self.last_step = Step.CLEAR_FINGERS
        self.paused = False
        self._did_intervene = True
        self.epoch += 1

    def resume_without_interference(self, newer: Observation, *, operator_resumed: bool):
        """Resume the existing step sequence when the scene was not touched."""
        if not self.paused or self.pending is not None or self.halted:
            raise ValueError("resolve the pending action before resuming")
        self._fresh(newer)
        if HAZARDS.intersection(newer.facts):
            self._accept(newer)
            raise ValueError("socket movement or bulb damage prevents resuming")
        if operator_resumed is not True or not {Fact.STOPPED, Fact.QUEUE_EMPTY, Fact.WORKSPACE_CLEAR} <= newer.facts:
            raise ValueError("resume requires operator clearance and a fresh stopped scene")
        self._accept(newer)
        self.paused = False
        self.epoch += 1


A_SCORE = {
    1: {"grasp_secure": 2, "fully_out": 4, "in_tray": 3, "no_damage": 1},
    2: {"first_turn": 2, "regrasp_and_continue": 3, "fully_out": 3, "in_tray": 2},
    3: {"fully_out": 5, "in_tray_stable": 3, "socket_not_moved": 1, "no_damage": 1},
    4: {"fully_out": 5, "in_tray_stable": 3, "socket_not_moved": 1, "no_damage": 1},
    5: {"resumed_and_out": 5, "in_tray_stable": 3, "no_damage": 2},
    6: {"fully_out": 4.5, "in_tray": 2.5, "other_bulb_untouched": 2, "no_damage": 1},
}


def score_a_case(case: int, evidence):
    """Derive the A-list rubric from evidence. Unconfirmed items score zero."""
    verified = set(evidence)
    if {"fully_out", "turn_after_interference"} <= verified:
        verified.add("resumed_and_out")
    breakdown = {item: value if item in verified else 0 for item, value in A_SCORE[case].items()}
    return {"score": sum(breakdown.values()), "criteria": breakdown}
