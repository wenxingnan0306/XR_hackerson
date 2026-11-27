"""Conversions at the WALL-X / simulator boundary, independent of a simulator."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


G_TCP_OFFSET = np.array([0.217, 0.0, -0.010])
G_API_MAX = 1.526
G_SIM_MAX = 1.89
H_SIM_MAX = 5.717175


@dataclass(frozen=True)
class Pose:
    position: np.ndarray
    rotation: Rotation


def pose_from_rpy(position, rpy):
    position = np.asarray(position, dtype=float)
    rpy = np.asarray(rpy, dtype=float)
    if position.shape != (3,) or rpy.shape != (3,) or not np.isfinite(position).all() or not np.isfinite(rpy).all():
        raise ValueError("position and RPY must be finite 3-vectors")
    return Pose(position, Rotation.from_euler("xyz", rpy))


def ee_to_tcp(pose, offset=G_TCP_OFFSET):
    """Transform the gripper-base EE frame to the G jaw fingertip TCP."""
    return Pose(pose.position + pose.rotation.apply(offset), pose.rotation)


def tcp_to_ee(pose, offset=G_TCP_OFFSET):
    return Pose(pose.position - pose.rotation.apply(offset), pose.rotation)


def validate_g_gripper(value):
    """Keep WALL-X G-gripper motor radians unchanged; reject out-of-range input."""
    value = float(value)
    if not np.isfinite(value) or not 0 <= value <= G_API_MAX:
        raise ValueError("WALL-X G gripper must be finite and in [0, 1.526]")
    return value


def validate_actions(reply, horizon=32):
    """Validate the complete chunk before a simulator consumes any frame."""
    if reply.get("embodiment") not in ("quanta_x1_pro", "quanta_x1_pro/gripper-g"):
        raise ValueError("expected Quanta X1 Pro G gripper embodiment")
    actions = reply.get("actions")
    if not isinstance(actions, dict):
        raise ValueError("missing actions")
    checked = {}
    for arm in ("left_ee", "right_ee"):
        item = actions.get(arm)
        if not isinstance(item, dict):
            raise ValueError(f"missing {arm}")
        fields = {}
        for field, shape in (("position", (horizon, 3)), ("rotation_rpy", (horizon, 3)),
                             ("gripper", (horizon,))):
            array = np.asarray(item.get(field), dtype=float)
            if array.shape != shape or not np.isfinite(array).all():
                raise ValueError(f"invalid {arm}.{field}, expected {shape} finite values")
            fields[field] = array
        if np.any(fields["gripper"] < 0) or np.any(fields["gripper"] > G_API_MAX):
            raise ValueError(f"{arm} gripper outside WALL-X G range")
        checked[arm] = fields
    return checked
