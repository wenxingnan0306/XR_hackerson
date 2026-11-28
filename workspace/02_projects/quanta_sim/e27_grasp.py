"""Generate and review top and side pre-grasps in the EX001 body frame."""

import warnings
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from e27_offline import ARMS, EMBODIMENT, SocketAxis, _action_rows, _measured_pose, _progress, _sync_state, _unit_axis, _vector
from e27_vla_review import ApproachLimits, ApproachReview, review_wallx_pregrasp
from e27_workflow import Target
from wallx_action_contract import HORIZON


@dataclass(frozen=True)
class ContactBand:
    """Measured axis-relative contact region and outer envelope on the bulb."""

    bulb_id: str
    socket_id: str
    center_m: tuple[float, float, float]
    diameter_m: float
    usable_axial_span_m: float
    overhead_diameter_m: float


@dataclass(frozen=True)
class JawCalibration:
    flange_to_grasp_m: tuple[float, float, float]
    approach_axis_flange: tuple[float, float, float]
    closing_axis_flange: tuple[float, float, float]
    measured_opening_m: float
    min_contact_diameter_m: float
    top_pad_span_on_axis_m: float
    side_pad_span_on_axis_m: float


@dataclass(frozen=True)
class GraspCandidate:
    arm: str
    mode: str
    azimuth_rad: float
    bulb_id: str
    socket_id: str
    axis_point_m: tuple[float, float, float]
    axis_out: tuple[float, float, float]
    grasp_center_m: tuple[float, float, float]
    flange_to_grasp_m: tuple[float, float, float]
    pregrasp_position_m: tuple[float, float, float]
    contact_position_m: tuple[float, float, float]
    rotation_rpy: tuple[float, float, float]


@dataclass(frozen=True)
class ReviewedGrasp:
    candidate: GraspCandidate
    review: ApproachReview


def _basis(approach, closing):
    forward = _unit_axis(approach)
    inward = _unit_axis(closing)
    if abs(forward @ inward) > 1e-6:
        raise ValueError("jaw approach and closing axes must be perpendicular")
    side = np.cross(forward, inward)
    side /= np.linalg.norm(side)
    return np.column_stack((forward, np.cross(side, forward), side))


def _rpy(rotation):
    with warnings.catch_warnings():
        warnings.filterwarnings("error", message="Gimbal lock detected.*", category=UserWarning)
        try:
            return rotation.as_euler("xyz")
        except UserWarning as error:
            raise ValueError("pre-grasp needs an EX001 pose away from an RPY singularity") from error


def generate_pregrasps(
    target: Target, axis: SocketAxis, band: ContactBand, jaws, *,
    azimuths_rad, standoff_m: float, pad_clearance_m: float, max_coaxial_error_m: float,
):
    """Enumerate candidates with a body-frame azimuth reference tilted to the socket."""
    if (target.bulb_id, target.socket_id) != (band.bulb_id, band.socket_id):
        raise ValueError("contact band does not belong to the locked bulb and socket")
    if not set(jaws) or not set(jaws) <= set(ARMS):
        raise ValueError("provide jaw calibration for at least one named arm")
    dims = (band.diameter_m, band.usable_axial_span_m, band.overhead_diameter_m,
            standoff_m, max_coaxial_error_m)
    if not all(np.isfinite(value) and value > 0 for value in dims):
        raise ValueError("band measurements and standoff must be finite and positive")
    if band.overhead_diameter_m < band.diameter_m or not np.isfinite(pad_clearance_m) or pad_clearance_m < 0:
        raise ValueError("overhead envelope or pad clearance is invalid")
    angles = tuple(azimuths_rad)
    if not angles or not all(np.isfinite(angle) for angle in angles):
        raise ValueError("provide at least one finite approach azimuth")

    outward = _unit_axis(axis.outward)
    point = _vector(axis.point_m, "socket mouth")
    # Tilt both body reference axes together so measurement noise cannot swap them.
    tilt, _ = Rotation.align_vectors([outward], [[0, 0, 1]])
    radial_x, radial_y = tilt.apply([[1, 0, 0], [0, 1, 0]])
    center = _vector(band.center_m, "measured bulb contact center")
    axial_height = (center - point) @ outward
    if axial_height < band.usable_axial_span_m / 2:
        raise ValueError("the measured contact band extends into the socket")
    if np.linalg.norm(np.cross(center - point, outward)) > max_coaxial_error_m:
        raise ValueError("measured bulb is not sufficiently coaxial with the registered socket")
    candidates = []
    for arm, jaw in jaws.items():
        jaw_dims = (jaw.measured_opening_m, jaw.min_contact_diameter_m,
                    jaw.top_pad_span_on_axis_m, jaw.side_pad_span_on_axis_m)
        if not all(np.isfinite(value) and value > 0 for value in jaw_dims):
            raise ValueError(f"{arm} jaw dimensions must be finite and positive")
        if jaw.min_contact_diameter_m >= jaw.measured_opening_m:
            raise ValueError(f"{arm} measured opening cannot establish the jaw geometry")
        if band.diameter_m < jaw.min_contact_diameter_m:
            continue
        local = _basis(jaw.approach_axis_flange, jaw.closing_axis_flange)
        offset = _vector(jaw.flange_to_grasp_m, "flange-to-grasp offset")
        for angle in angles:
            radial = np.cos(angle) * radial_x + np.sin(angle) * radial_y
            tangent = np.cross(outward, radial)
            modes = (
                ("top", -outward, radial, band.overhead_diameter_m, jaw.top_pad_span_on_axis_m),
                ("side", -radial, tangent, band.diameter_m, jaw.side_pad_span_on_axis_m),
            )
            for mode, approach, closing, envelope, span in modes:
                if jaw.measured_opening_m < envelope + 2 * pad_clearance_m or band.usable_axial_span_m < span:
                    continue
                rotation = Rotation.from_matrix(_basis(approach, closing) @ local.T)
                try:
                    rpy = _rpy(rotation)
                except ValueError:
                    # Other azimuths remain available at this approach family.
                    continue
                contact = center - rotation.apply(offset)
                candidates.append(GraspCandidate(
                    arm=arm, mode=mode, azimuth_rad=float(angle), bulb_id=band.bulb_id, socket_id=band.socket_id,
                    axis_point_m=tuple(point.tolist()), axis_out=tuple(outward.tolist()),
                    grasp_center_m=tuple(center.tolist()), flange_to_grasp_m=tuple(offset.tolist()),
                    pregrasp_position_m=tuple((contact - standoff_m * approach).tolist()),
                    contact_position_m=tuple(contact.tolist()), rotation_rpy=tuple(rpy.tolist()),
                ))
    return tuple(candidates)


def pregrasp_prediction(request, candidate: GraspCandidate):
    """Build a candidate to the clearance pose while holding both jaw openings."""
    active = ARMS[candidate.arm]
    state = _sync_state(request)
    progress = _progress()
    actions = {}
    for name in ARMS.values():
        position, rpy, grip = _measured_pose(state, name)
        if name == active:
            goal = np.asarray(candidate.pregrasp_position_m)
            positions = position + progress[:, None] * (goal - position)
            endpoints = Rotation.from_euler("xyz", np.vstack((rpy, candidate.rotation_rpy)))
            orientations = _rpy(Slerp([0, 1], endpoints)(progress))
            orientations[0] = rpy
        else:
            positions = np.repeat(position[None, :], HORIZON, axis=0)
            orientations = np.repeat(rpy[None, :], HORIZON, axis=0)
        actions[name] = _action_rows(positions, orientations, grip)
    return {"embodiment": EMBODIMENT, "actions": actions}


def rank_pregrasps(request, candidates, *, limits: ApproachLimits, swept_check=None):
    """Keep rejected reasons and rank only passing candidates by physical margins."""
    reviews = []
    for candidate in candidates:
        try:
            reply = pregrasp_prediction(request, candidate)
        except ValueError as error:
            review = ApproachReview((str(error),), {})
        else:
            review = review_wallx_pregrasp(
                request, reply, arm=candidate.arm, flange_goal_m=candidate.pregrasp_position_m,
                flange_goal_rpy=candidate.rotation_rpy, limits=limits, swept_check=swept_check,
            )
        reviews.append(ReviewedGrasp(candidate, review))

    def order(entry):
        metrics = entry.review.metrics
        return (not entry.review.accepted, -metrics.get("min_clearance_m", 0.0),
                -metrics.get("min_joint_margin_rad", 0.0), metrics.get("translation_step_m", float("inf")))

    return tuple(sorted(reviews, key=order))
