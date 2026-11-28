"""Read-only review of WALL-X EX001 free-space pre-grasp predictions."""

import json
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from e27_offline import ARMS, DISABLED_BODY, EMBODIMENT, _measured_pose, _sync_state, _vector
from wallx_action_contract import validate_actions


@dataclass(frozen=True)
class ApproachLimits:
    max_translation_step_m: float
    max_rotation_step_rad: float
    max_lateral_departure_m: float
    max_goal_error_m: float
    max_goal_rotation_rad: float
    max_observer_translation_m: float
    max_observer_rotation_rad: float
    max_gripper_delta_api: float
    min_clearance_m: float
    min_joint_margin_rad: float


@dataclass(frozen=True)
class ArmPath:
    position_m: np.ndarray
    rotation_rpy: np.ndarray
    gripper_api: np.ndarray


@dataclass(frozen=True)
class SweptGeometry:
    """Lower bounds from the caller's paired-arm IK and swept-volume checker."""

    min_clearance_m: float
    min_joint_margin_rad: float


@dataclass(frozen=True)
class ApproachReview:
    reasons: tuple[str, ...]
    metrics: dict[str, float]

    @property
    def accepted(self) -> bool:
        return not self.reasons


def _paths(request, reply):
    if reply.get("embodiment") != EMBODIMENT:
        raise ValueError("candidate must be for the EX001 G sync body")
    actions = reply["actions"]
    validate_actions(actions, EMBODIMENT, DISABLED_BODY)
    state = _sync_state(request)
    paths = {}
    for arm in ARMS.values():
        position, rpy, grip = _measured_pose(state, arm)
        block = actions[arm]
        paths[arm] = ArmPath(
            position_m=np.vstack([position, block["position"]]),
            rotation_rpy=np.vstack([rpy, block["rotation_rpy"]]),
            gripper_api=np.r_[grip, block["gripper"]],
        )
        for values in vars(paths[arm]).values():
            values.setflags(write=False)
    return paths


def review_wallx_pregrasp(
    request, reply, *, arm, flange_goal_m, flange_goal_rpy, limits: ApproachLimits, swept_check=None,
) -> ApproachReview:
    """Review a full candidate including its transition from the measured state.

    The pre-grasp goal and corridor are already grounded in metric EX001 body
    coordinates. A swept checker must consider both arms, the fixture and other
    obstacles, in between as well as at submitted rows. This produces a review;
    no candidate is rewritten or dispatched.
    """
    if arm not in ARMS:
        raise ValueError("arm must be left or right")
    if not all(np.isfinite(value) and value >= 0 for value in vars(limits).values()):
        raise ValueError("approach limits must be finite and nonnegative")
    goal = _vector(flange_goal_m, "flange goal position")
    goal_rotation = Rotation.from_euler("xyz", _vector(flange_goal_rpy, "flange goal rotation"))
    paths = _paths(request, reply)
    active = paths[ARMS[arm]]
    observer_key = ARMS["right" if arm == "left" else "left"]
    observer = paths[observer_key]
    active_rotation = Rotation.from_euler("xyz", active.rotation_rpy)
    observer_rotation = Rotation.from_euler("xyz", observer.rotation_rpy)
    delta = goal - active.position_m[0]
    length = np.linalg.norm(delta)
    if length > 0:
        fraction = np.clip((active.position_m - active.position_m[0]) @ (delta / length) / length, 0, 1)
        corridor_points = active.position_m[0] + fraction[:, None] * delta
    else:
        corridor_points = active.position_m[0]
    metrics = {
        "translation_step_m": float(np.linalg.norm(np.diff(active.position_m, axis=0), axis=1).max()),
        "rotation_step_rad": float((active_rotation[1:] * active_rotation[:-1].inv()).magnitude().max()),
        "corridor_departure_m": float(np.linalg.norm(active.position_m - corridor_points, axis=1).max()),
        "goal_error_m": float(np.linalg.norm(active.position_m[-1] - goal)),
        "goal_rotation_rad": float((active_rotation[-1] * goal_rotation.inv()).magnitude()),
        "observer_translation_m": float(np.linalg.norm(observer.position_m - observer.position_m[0], axis=1).max()),
        "observer_rotation_rad": float((observer_rotation * observer_rotation[0].inv()).magnitude().max()),
        "gripper_delta_api": max(float(np.abs(path.gripper_api - path.gripper_api[0]).max())
                                 for path in paths.values()),
    }
    thresholds = {
        "translation_step_m": limits.max_translation_step_m,
        "rotation_step_rad": limits.max_rotation_step_rad,
        "corridor_departure_m": limits.max_lateral_departure_m,
        "goal_error_m": limits.max_goal_error_m,
        "goal_rotation_rad": limits.max_goal_rotation_rad,
        "observer_translation_m": limits.max_observer_translation_m,
        "observer_rotation_rad": limits.max_observer_rotation_rad,
        "gripper_delta_api": limits.max_gripper_delta_api,
    }
    if not all(np.isfinite(value) for value in metrics.values()):
        return ApproachReview(("nonfinite_path_metrics",), {
            name: value for name, value in metrics.items() if np.isfinite(value)
        })
    reasons = [name for name, upper in thresholds.items() if metrics[name] > upper]
    if any(np.any(np.abs(np.diff(path.rotation_rpy, axis=0)) >= np.pi) for path in paths.values()):
        reasons.append("rpy_branch_boundary")
    if reasons:
        return ApproachReview(tuple(reasons), metrics)
    measured = None if swept_check is None else swept_check(request, paths)
    if (not isinstance(measured, SweptGeometry) or not np.isfinite(measured.min_clearance_m)
            or not np.isfinite(measured.min_joint_margin_rad)):
        return ApproachReview(("swept_geometry_unverified",), metrics)
    metrics["min_clearance_m"] = measured.min_clearance_m
    metrics["min_joint_margin_rad"] = measured.min_joint_margin_rad
    if measured.min_clearance_m <= 0 or measured.min_clearance_m < limits.min_clearance_m:
        reasons.append("swept_clearance_below_limit")
    if measured.min_joint_margin_rad <= 0 or measured.min_joint_margin_rad < limits.min_joint_margin_rad:
        reasons.append("joint_margin_below_limit")
    return ApproachReview(tuple(reasons), metrics)


def read_logged_record(log_path, index):
    with log_path.open(encoding="utf-8") as log:
        records = (json.loads(line) for line in log if line.strip())
        selected = [record for record in records if record.get("index") == index]
    if len(selected) != 1:
        raise ValueError("the index must identify exactly one record in the log")
    return selected[0]


def logged_observation(record, *, session_id, observation_version):
    """Recover the request state from a preview or independently saved capture."""
    if (record.get("kind") not in {"preview", "capture"} or not session_id or record.get("session_id") != session_id
            or type(observation_version) is not int
            or observation_version < 1 or record.get("observation_version") != observation_version):
        raise ValueError("need a capture bound to the specified EX001 observation")
    return {"embodiment": record.get("embodiment"), "observation": {
        "state": record["state"], "extra_state": record.get("extra_state") or {},
        "session_id": session_id, "state_version": observation_version,
    }}


def logged_preview_inputs(record, *, session_id, observation_version):
    """Recover the exact request state and action block stored for a preview."""
    if record.get("kind") != "preview":
        raise ValueError("need a logged preview bound to the specified EX001 observation")
    request = logged_observation(record, session_id=session_id, observation_version=observation_version)
    reply = {"embodiment": record.get("embodiment"), "actions": record.get("candidate_actions")}
    return request, reply


def review_logged_preview(record, *, session_id, observation_version, **options) -> ApproachReview:
    request, reply = logged_preview_inputs(record, session_id=session_id, observation_version=observation_version)
    return review_wallx_pregrasp(request, reply, **options)
