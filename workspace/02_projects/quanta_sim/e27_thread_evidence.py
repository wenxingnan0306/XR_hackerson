"""Assess physically observed bulb progress, independently of EX001 receipts."""

from dataclasses import dataclass
from math import atan2, cos, isfinite, pi, sin, tau


@dataclass(frozen=True)
class BulbMarker:
    identity: str
    azimuth_rad: float
    error_rad: float


@dataclass(frozen=True)
class ThreadFrame:
    sequence: int
    capture_id: str
    bulb_id: str
    socket_id: str
    axial_position_m: float
    axial_error_m: float
    socket_translation_m: float | None
    socket_rotation_rad: float | None
    grip_drift_m: float
    thread_engaged: bool | None
    marker: BulbMarker | None = None


@dataclass(frozen=True)
class TurnEvidenceLimits:
    measured_lead_m: float
    axial_slack_m: float
    angular_slack_rad: float
    max_socket_translation_m: float | None
    max_socket_rotation_rad: float | None
    max_grip_drift_m: float


@dataclass(frozen=True)
class TurnAssessment:
    status: str
    axial_interval_m: tuple[float, float] | None = None
    rotation_interval_rad: tuple[float, float] | None = None


def assess_thread_turn(
    before: ThreadFrame, after: ThreadFrame, *, commanded_turn_rad: float, loosening_direction: int,
    limits: TurnEvidenceLimits, socket_fixed: bool = False,
) -> TurnAssessment:
    """Compare two valid captures of the same bulb and socket.

    Axial positions are bulb-landmark distances along the same outward socket
    axis. Marker azimuths are relative to the socket, with the same reference
    direction in both frames. Errors describe bounds, rather than variances.
    This function accepts observations of the bulb; wrist yaw is not an input.
    """
    socket_limits = (limits.max_socket_translation_m, limits.max_socket_rotation_rad)
    check_socket = socket_fixed is not True or any(limit is not None for limit in socket_limits)
    error_limits = (limits.measured_lead_m, limits.axial_slack_m, limits.angular_slack_rad, limits.max_grip_drift_m)
    if check_socket:
        error_limits += socket_limits
    if (not all(value is not None and isfinite(value) and value >= 0 for value in error_limits)
            or limits.measured_lead_m <= 0 or type(loosening_direction) is not int
            or loosening_direction not in (-1, 1) or not isfinite(commanded_turn_rad)
            or not 0 < commanded_turn_rad * loosening_direction < pi):
        raise ValueError("need measured thread lead, error bounds and a sub-half-turn loosening command")
    if ((before.bulb_id, before.socket_id) != (after.bulb_id, after.socket_id)
            or not before.bulb_id or not before.socket_id):
        raise ValueError("turn evidence must follow the same bulb and socket")
    if (type(before.sequence) is not int or type(after.sequence) is not int
            or after.sequence <= before.sequence or not before.capture_id or not after.capture_id
            or before.capture_id == after.capture_id):
        raise ValueError("turn evidence needs separate, increasing captures")
    for frame in (before, after):
        errors = (frame.axial_error_m, frame.grip_drift_m)
        if check_socket:
            errors += (frame.socket_translation_m, frame.socket_rotation_rad)
        if (not isfinite(frame.axial_position_m)
                or not all(value is not None and isfinite(value) and value >= 0 for value in errors)):
            raise ValueError("position and measurement error bounds must be finite")
        marker = frame.marker
        if marker is not None and (not marker.identity or not isfinite(marker.azimuth_rad)
                                   or not isfinite(marker.error_rad) or marker.error_rad < 0):
            raise ValueError("invalid bulb marker observation")
    if check_socket and any(frame.socket_translation_m > limits.max_socket_translation_m
                            or frame.socket_rotation_rad > limits.max_socket_rotation_rad
                            for frame in (before, after)):
        return TurnAssessment("socket_moved")
    if any(frame.grip_drift_m > limits.max_grip_drift_m for frame in (before, after)):
        return TurnAssessment("grip_slipped")
    if before.thread_engaged is not True:
        return TurnAssessment("initial_engagement_unverified")

    rise = after.axial_position_m - before.axial_position_m
    uncertainty = before.axial_error_m + after.axial_error_m
    axial = (rise - uncertainty, rise + uncertainty)
    start, end = before.marker, after.marker
    marker_matches = start is not None and end is not None and start.identity == end.identity
    engaged = after.thread_engaged is True
    lead_per_rad = limits.measured_lead_m / tau
    if not marker_matches:
        if not engaged:
            return TurnAssessment("insufficient_evidence", axial)
        if axial[1] < -limits.axial_slack_m:
            return TurnAssessment("wrong_direction", axial)
        max_rise = (abs(commanded_turn_rad) + limits.angular_slack_rad) * lead_per_rad + limits.axial_slack_m
        if axial[0] > max_rise:
            return TurnAssessment("contradictory_axial_motion", axial)
        if axial[0] > limits.axial_slack_m:
            return TurnAssessment("axial_progress_only", axial)
        return TurnAssessment("insufficient_evidence", axial)

    delta = end.azimuth_rad - start.azimuth_rad
    turn = atan2(sin(delta), cos(delta)) * loosening_direction
    error = start.error_rad + end.error_rad
    if abs(turn) + error >= pi:
        return TurnAssessment("ambiguous_marker_rotation", axial)
    angular = (turn - error, turn + error)
    if angular[1] < 0:
        return TurnAssessment("wrong_direction", axial, angular)
    if angular[0] > abs(commanded_turn_rad) + limits.angular_slack_rad:
        return TurnAssessment("contradictory_marker_rotation", axial, angular)
    if engaged:
        predicted = (angular[0] * lead_per_rad - limits.axial_slack_m,
                     angular[1] * lead_per_rad + limits.axial_slack_m)
        if axial[0] > predicted[1] or axial[1] < predicted[0]:
            return TurnAssessment("contradictory_axial_motion", axial, angular)
    if angular[0] > 0:
        return TurnAssessment("verified_rotation", axial, angular)
    return TurnAssessment("insufficient_evidence", axial, angular)
