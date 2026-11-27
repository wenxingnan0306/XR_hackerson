"""Numerical inverse kinematics for the local MuJoCo simulation."""
import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from wallx_adapter import Pose


def arm_indices(model, side):
    if side not in ("left", "right"):
        raise ValueError("side must be left or right")
    joint_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_arm_joint{i}")
                 for i in range(1, 7)]
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_arm_gripper_base_link")
    if min(joint_ids) < 0 or body_id < 0:
        raise ValueError("arm joints or EE frame missing from simulator model")
    return np.asarray(joint_ids), body_id


def ee_pose(model, data, side):
    """Read the gripper-base frame in the MuJoCo world frame."""
    _, body = arm_indices(model, side)
    return Pose(data.xpos[body].copy(), Rotation.from_matrix(data.xmat[body].reshape(3, 3).copy()))


def solve_ee(model, data, side, target, position_tolerance=0.002, rotation_tolerance=0.03):
    """Solve an absolute world-frame EE pose without mutating the live state."""
    ids, _ = arm_indices(model, side)
    qaddresses = model.jnt_qposadr[ids]
    limits = model.jnt_range[ids]
    scratch = mujoco.MjData(model)
    scratch.qpos[:] = data.qpos
    scratch.qvel[:] = 0
    initial = np.clip(data.qpos[qaddresses], limits[:, 0], limits[:, 1])

    def residual(q):
        scratch.qpos[qaddresses] = q
        mujoco.mj_forward(model, scratch)
        current = ee_pose(model, scratch, side)
        position_error = current.position - target.position
        rotation_error = (target.rotation * current.rotation.inv()).as_rotvec()
        return np.concatenate((position_error, 0.2 * rotation_error))

    result = least_squares(residual, initial, bounds=(limits[:, 0], limits[:, 1]), max_nfev=150,
                           ftol=1e-9, xtol=1e-9, gtol=1e-9)
    error = residual(result.x)
    if not result.success or np.linalg.norm(error[:3]) > position_tolerance or np.linalg.norm(error[3:]) / 0.2 > rotation_tolerance:
        raise ValueError(f"{side} IK did not reach target within tolerances")
    return result.x
