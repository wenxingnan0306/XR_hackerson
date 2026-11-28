"""Plan and inspect E27 action blocks offline. This module has no robot client."""

import argparse
import json
import warnings
from dataclasses import dataclass
from math import pi, tau
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from wallx_action_contract import GRIPPER_MAX, HORIZON, validate_actions


EMBODIMENT = "quanta_x1_pro/gripper-g"
DISABLED_BODY = {"car_pose": False, "head_pose": False, "lift": False}
ARMS = {"left": "left_ee", "right": "right_ee"}


@dataclass(frozen=True)
class TurnLimits:
    max_turn_rad: float
    max_axial_rise_m: float
    max_grasp_axis_error_m: float
    max_flange_step_m: float


@dataclass(frozen=True)
class SocketAxis:
    point_m: tuple[float, float, float]
    outward: tuple[float, float, float]
    radius_m: float
    plane_error_m: float
    radial_error_m: float


def _vector(value, label):
    vector = np.asarray(value, dtype=float)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise ValueError(f"{label} must be a finite XYZ vector")
    return vector


def _unit_axis(value):
    axis = _vector(value, "socket axis")
    length = np.linalg.norm(axis)
    if not np.isfinite(length) or length == 0:
        raise ValueError("socket axis must have a nonzero finite norm")
    return axis / length


def fit_socket_axis(
    rim_points_m, *, outward_hint, max_plane_error_m, max_radial_error_m,
):
    """Fit a circular socket rim from calibrated 3D points in the body frame."""
    points = np.asarray(rim_points_m, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 6 or not np.isfinite(points).all():
        raise ValueError("expected at least six finite 3D rim points")
    points = np.unique(points, axis=0)
    if len(points) < 6:
        raise ValueError("expected at least six distinct 3D rim points")
    tolerances = (max_plane_error_m, max_radial_error_m)
    if not all(np.isfinite(value) and value > 0 for value in tolerances):
        raise ValueError("rim tolerances must be finite and positive")
    centroid = points.mean(axis=0)
    centered = points - centroid
    _, _, basis = np.linalg.svd(centered, full_matrices=False)
    plane_axes, normal = basis[:2], basis[2]
    plane_error = float(np.max(np.abs(centered @ normal)))
    if plane_error > max_plane_error_m:
        raise ValueError("rim points are not sufficiently planar")
    orientation = float(normal @ _unit_axis(outward_hint))
    if abs(orientation) <= np.finfo(float).eps * 16:
        raise ValueError("outward hint cannot orient the socket normal")
    normal *= np.sign(orientation)
    uv = centered @ plane_axes.T
    radial_squared = np.einsum("ij,ij->i", uv, uv)
    circle, _, rank, _ = np.linalg.lstsq(
        np.column_stack([2 * uv, np.ones(len(uv))]), radial_squared, rcond=None,
    )
    if rank != 3:
        raise ValueError("rim points do not determine a circle")
    in_plane = uv - circle[:2]
    radii = np.linalg.norm(in_plane, axis=1)
    radius = float(np.mean(radii))
    radial_error = float(np.max(np.abs(radii - radius)))
    if radial_error > max_radial_error_m:
        raise ValueError("rim points do not fit a single circular edge")
    angles = np.sort(np.arctan2(in_plane[:, 1], in_plane[:, 0]))
    if np.max(np.diff(np.r_[angles, angles[0] + tau])) >= pi:
        raise ValueError("rim samples leave at least half the circle unobserved")
    center = centroid + circle[:2] @ plane_axes
    return SocketAxis(tuple(center.tolist()), tuple(normal.tolist()), radius, plane_error, radial_error)


def _sync_state(request):
    if request.get("embodiment") != EMBODIMENT or {
        "use_rtc", "prev_action_chunk", "inference_delay"
    }.intersection(request):
        raise ValueError("expected an EX001 G sync observation")
    return request["observation"]["state"]


def _measured_pose(state, arm_key):
    pose = state[arm_key]
    position = _vector(pose["position"], f"{arm_key}.position")
    rpy = _vector(pose["rotation_rpy"], f"{arm_key}.rotation_rpy")
    grip = float(pose["gripper"])
    if not np.isfinite(grip):
        raise ValueError(f"{arm_key}.gripper must be finite")
    # Measured zero can be slightly negative on EX001. Commands use API units.
    return position, rpy, float(np.clip(grip, 0, GRIPPER_MAX[EMBODIMENT]))


def _progress():
    fraction = np.linspace(0, 1, HORIZON)
    return fraction**2 * (3 - 2 * fraction)


def _action_rows(positions, orientations, gripper):
    return {
        "position": positions.tolist(),
        "rotation_rpy": orientations.tolist(),
        "gripper": [gripper] * HORIZON,
    }


def plan_turn(
    request, *, arm, axis_point_m, axis_out, flange_to_grasp_m,
    turn_rad, loosening_direction, thread_lead_m, limits: TurnLimits,
):
    """Generate one candidate EX001 block, starting at the measured flange.

    The axis is expressed in the robot body frame and points out of the socket.
    The grasp offset is expressed in flange coordinates. The lead is measured
    axial advance per full revolution. The signed turn must match the verified
    loosening direction. This block does not perform IK or collision checking.
    """
    active_key = ARMS.get(arm)
    if active_key is None:
        raise ValueError("arm must be left or right")
    bounds = (
        limits.max_turn_rad, limits.max_axial_rise_m,
        limits.max_grasp_axis_error_m, limits.max_flange_step_m,
    )
    if not all(np.isfinite(value) and value > 0 for value in bounds):
        raise ValueError("turn limits must be finite and positive")
    if not np.isfinite(turn_rad) or not 0 < abs(turn_rad) < pi or abs(turn_rad) > limits.max_turn_rad:
        raise ValueError("turn exceeds the segment angle bound")
    if loosening_direction not in (-1, 1) or turn_rad * loosening_direction <= 0:
        raise ValueError("turn does not match the verified loosening direction")
    if not np.isfinite(thread_lead_m) or thread_lead_m <= 0:
        raise ValueError("thread lead must be measured and positive")
    rise = thread_lead_m * abs(turn_rad) / tau
    if rise > limits.max_axial_rise_m:
        raise ValueError("thread rise exceeds the segment axial bound")

    axis = _unit_axis(axis_out)
    pivot = _vector(axis_point_m, "axis point")
    offset = _vector(flange_to_grasp_m, "flange-to-grasp offset")
    state = _sync_state(request)
    actions = {}
    for arm_key in ARMS.values():
        position, rpy, grip = _measured_pose(state, arm_key)
        if arm_key == active_key:
            measured_orientation = Rotation.from_euler("xyz", rpy)
            grasp = position + measured_orientation.apply(offset)
            radial_error = np.linalg.norm(np.cross(grasp - pivot, axis))
            if radial_error > limits.max_grasp_axis_error_m:
                raise ValueError("measured grasp center is too far from the socket axis")
            progress = _progress()
            turns = Rotation.from_rotvec(progress[:, None] * turn_rad * axis)
            orientation = turns * measured_orientation
            grasp_path = pivot + turns.apply(grasp - pivot) + progress[:, None] * rise * axis
            positions = grasp_path - orientation.apply(offset)
            if np.any(np.linalg.norm(np.diff(positions, axis=0), axis=1) > limits.max_flange_step_m):
                raise ValueError("flange step exceeds the segment displacement bound")
            with warnings.catch_warnings():
                warnings.filterwarnings("error", message="Gimbal lock detected.*", category=UserWarning)
                try:
                    orientations = orientation.as_euler("xyz")
                except UserWarning as error:
                    raise ValueError("turn crosses an RPY singularity") from error
            if np.any(np.abs(np.diff(np.vstack([rpy, orientations]), axis=0)) >= pi):
                raise ValueError("turn crosses an EX001 RPY branch boundary")
            positions[0] = position
            orientations[0] = rpy
        else:
            positions = np.repeat(position[None, :], HORIZON, axis=0)
            orientations = np.repeat(rpy[None, :], HORIZON, axis=0)
        actions[arm_key] = _action_rows(positions, orientations, grip)
    validate_actions(actions, EMBODIMENT, DISABLED_BODY)
    return {"embodiment": EMBODIMENT, "actions": actions}


def plan_trial_lift(
    request, *, arm, axis_out, lift_m, max_lift_m, max_flange_step_m,
):
    """Generate a separate bounded axial probe with fixed orientation and grip."""
    active_key = ARMS.get(arm)
    if active_key is None:
        raise ValueError("arm must be left or right")
    if not np.isfinite(lift_m) or not np.isfinite(max_lift_m) or not 0 < lift_m <= max_lift_m:
        raise ValueError("trial lift exceeds the configured displacement bound")
    if not np.isfinite(max_flange_step_m) or max_flange_step_m <= 0:
        raise ValueError("flange step bound must be finite and positive")
    axis = _unit_axis(axis_out)
    state = _sync_state(request)
    actions = {}
    for arm_key in ARMS.values():
        position, rpy, grip = _measured_pose(state, arm_key)
        positions = np.repeat(position[None, :], HORIZON, axis=0)
        if arm_key == active_key:
            positions += _progress()[:, None] * lift_m * axis
            if np.any(np.linalg.norm(np.diff(positions, axis=0), axis=1) > max_flange_step_m):
                raise ValueError("trial lift exceeds the flange step bound")
        orientations = np.repeat(rpy[None, :], HORIZON, axis=0)
        actions[arm_key] = _action_rows(positions, orientations, grip)
    validate_actions(actions, EMBODIMENT, DISABLED_BODY)
    return {"embodiment": EMBODIMENT, "actions": actions}


def inspect_wallx_turn(request, reply, *, arm, axis_out, flange_to_grasp_m):
    """Measure a WALL-X prediction relative to the socket axis, without dispatch."""
    arm_key = ARMS.get(arm)
    if arm_key is None or reply.get("embodiment") != EMBODIMENT:
        raise ValueError("expected an EX001 G reply and a valid arm")
    actions = reply["actions"]
    validate_actions(actions, EMBODIMENT, DISABLED_BODY)
    axis = _unit_axis(axis_out)
    offset = _vector(flange_to_grasp_m, "flange-to-grasp offset")
    position, rpy, measured_gripper = _measured_pose(_sync_state(request), arm_key)
    block = actions[arm_key]
    rotations = Rotation.from_euler("xyz", np.vstack([rpy, block["rotation_rpy"]]))
    rotation_steps = (rotations[1:] * rotations[:-1].inv()).as_rotvec()
    along_axis = rotation_steps @ axis
    off_axis = rotation_steps - along_axis[:, None] * axis
    grasp = np.vstack([position, block["position"]]) + rotations.apply(offset)
    displacement = grasp - grasp[0]
    axial = displacement @ axis
    lateral = displacement - axial[:, None] * axis
    return {
        "net_axis_rotation_rad": float(np.sum(along_axis)),
        "off_axis_rotation_rad": float(np.sum(np.linalg.norm(off_axis, axis=1))),
        "max_rotation_step_rad": float(np.max(np.linalg.norm(rotation_steps, axis=1))),
        "grasp_axial_displacement_m": float(axial[-1]),
        "max_grasp_lateral_displacement_m": float(np.max(np.linalg.norm(lateral, axis=1))),
        "gripper_delta_api": float(block["gripper"][-1]) - measured_gripper,
    }


@dataclass(frozen=True)
class ReleaseFrame:
    sequence: int
    capture_id: str
    bulb_id: str
    socket_id: str
    thread_clearance_m: float
    clearance_error_m: float
    bulb_to_gripper_drift_m: float
    socket_translation_m: float | None = None
    socket_rotation_rad: float | None = None
    flange_rise_m: float | None = None
    bulb_rise_m: float | None = None


def release_evidence(
    frames, *, lift_started_after: int, min_clearance_m: float,
    max_grip_drift_m: float, max_socket_translation_m: float | None = None,
    max_socket_rotation_rad: float | None = None, socket_fixed: bool = False,
    min_probe_rise_m: float | None = None,
):
    """Classify independent measurements taken during a bounded trial lift.

    Clearance is the lowest thread point relative to the socket mouth along
    the socket axis. The measurements must track the same bulb and socket.
    A measured rise references the pre-probe frame for both flange and bulb.
    Without that independent baseline, require two post-probe observations.
    """
    socket_limits = (max_socket_translation_m, max_socket_rotation_rad)
    check_socket = socket_fixed is not True or any(limit is not None for limit in socket_limits)
    thresholds = (min_clearance_m, max_grip_drift_m) + (socket_limits if check_socket else ())
    if not all(value is not None and np.isfinite(value) and value >= 0 for value in thresholds):
        raise ValueError("release thresholds must be finite and nonnegative")
    if min_probe_rise_m is not None and (not np.isfinite(min_probe_rise_m) or min_probe_rise_m <= 0):
        raise ValueError("the minimum observed probe rise must be positive")
    frames = tuple(frames)
    if not frames or (min_probe_rise_m is None and len(frames) < 2):
        return "insufficient_evidence"
    previous = lift_started_after
    captures = set()
    identity = (frames[0].bulb_id, frames[0].socket_id)
    for frame in frames:
        nonnegative = (frame.clearance_error_m, frame.bulb_to_gripper_drift_m)
        if check_socket:
            nonnegative += (frame.socket_translation_m, frame.socket_rotation_rad)
        if (type(frame.sequence) is not int or frame.sequence <= previous
                or not all(identity) or (frame.bulb_id, frame.socket_id) != identity
                or not frame.capture_id or frame.capture_id in captures
                or not np.isfinite(frame.thread_clearance_m)
                or not all(value is not None and np.isfinite(value) and value >= 0 for value in nonnegative)):
            return "insufficient_evidence"
        captures.add(frame.capture_id)
        previous = frame.sequence
        if check_socket and (frame.socket_translation_m > max_socket_translation_m
                             or frame.socket_rotation_rad > max_socket_rotation_rad):
            return "socket_moved"
        if frame.bulb_to_gripper_drift_m > max_grip_drift_m:
            return "grip_slipped"
    if min_probe_rise_m is not None and not all(
        rise is not None and np.isfinite(rise) and rise >= min_probe_rise_m
        for frame in frames for rise in (frame.flange_rise_m, frame.bulb_rise_m)
    ):
        return "insufficient_evidence"
    if all(frame.thread_clearance_m - frame.clearance_error_m > min_clearance_m for frame in frames):
        return "released"
    return "insufficient_evidence"


def may_resume(
    *, paused_at: int, interference_ended_at: int, rest_observed_at: int, scene_reestimated_at: int,
    workspace_clear: bool, operator_resumed: bool, movement_pending: bool,
):
    """Gate a planned recovery using new stop and scene observations."""
    return (
        paused_at <= interference_ended_at < rest_observed_at <= scene_reestimated_at
        and workspace_clear is True
        and operator_resumed is True
        and movement_pending is False
    )


def main():
    parser = argparse.ArgumentParser(description="Inspect saved EX001 G sync predictions without connecting to WALL-X.")
    parser.add_argument("log", type=Path, help="calls.jsonl from the existing WALL-X recorder")
    parser.add_argument("--arm", choices=ARMS, required=True)
    parser.add_argument("--axis-out", nargs=3, type=float, required=True)
    parser.add_argument("--flange-to-grasp-m", nargs=3, type=float, required=True)
    args = parser.parse_args()
    analyzed = 0
    with args.log.open(encoding="utf-8") as log:
        for line in log:
            if not line.strip():
                continue
            record = json.loads(line)
            if not record.get("candidate_actions") or record.get("embodiment") != EMBODIMENT:
                continue
            request = {"embodiment": EMBODIMENT, "observation": {"state": record["state"]}}
            reply = {"embodiment": EMBODIMENT, "actions": record["candidate_actions"]}
            try:
                result = inspect_wallx_turn(
                    request, reply, arm=args.arm, axis_out=args.axis_out,
                    flange_to_grasp_m=args.flange_to_grasp_m,
                )
            except (KeyError, TypeError, ValueError) as error:
                result = {"error": str(error)}
            else:
                analyzed += 1
            print(json.dumps({"index": record.get("index"), **result}))
    if not analyzed:
        parser.exit(1, "No valid EX001 G candidate blocks found. Older logs saved only the summary.\n")


if __name__ == "__main__":
    main()
