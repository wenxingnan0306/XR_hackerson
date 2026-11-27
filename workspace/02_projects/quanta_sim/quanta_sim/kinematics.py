"""Numerical IK for the kinematic arm used by the rehearsal simulator."""
from __future__ import annotations

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def solve_tcp(model: mujoco.MjModel, data: mujoco.MjData, robot,
              side: str, position: np.ndarray, rotation: Rotation,
              position_tolerance: float = 0.004,
              rotation_tolerance: float = 0.06) -> np.ndarray:
    """Solve one arm so its registered TCP site reaches a world pose.

    The arm is kinematic in this simulator, so a solution is a joint vector to
    write into qpos.  Several seeds are tried because a single seed can get
    trapped at the edge of this arm's workspace.
    """
    position = np.asarray(position, dtype=float)
    if position.shape != (3,) or not np.isfinite(position).all():
        raise ValueError("target position must be a finite 3-vector")
    joint_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_arm_joint{i}")
                 for i in range(1, 7)]
    if min(joint_ids) < 0:
        raise ValueError(f"{side} arm joints missing")
    qadr = model.jnt_qposadr[np.asarray(joint_ids)]
    limits = model.jnt_range[np.asarray(joint_ids, dtype=int)]
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_tcp")
    scratch = mujoco.MjData(model)
    scratch.qpos[:] = data.qpos
    scratch.qvel[:] = 0.0

    def residual(q):
        scratch.qpos[qadr] = q
        mujoco.mj_forward(model, scratch)
        current_position = scratch.site_xpos[site]
        current_rotation = Rotation.from_matrix(scratch.site_xmat[site].reshape(3, 3))
        return np.concatenate((current_position - position,
                               0.25 * (rotation * current_rotation.inv()).as_rotvec()))

    current = np.clip(data.qpos[qadr], limits[:, 0], limits[:, 1])
    home = np.array([0.0, 1.85, -1.20, 0.15, 0.0, 0.0])
    seeds = [current, np.clip(home, limits[:, 0], limits[:, 1])]
    for offset in (np.array([0.0, 0.3, -0.3, 0.1, 0.0, 0.0]),
                   np.array([0.3, 0.0, 0.0, -0.2, 0.2, 0.2]),
                   np.array([-0.3, 0.0, 0.0, 0.2, -0.2, -0.2]),
                   np.array([0.8, -0.5, 0.5, 0.0, 0.0, 0.0]),
                   np.array([-0.8, 0.5, -0.5, 0.0, 0.0, 0.0])):
        seeds.append(np.clip(current + offset, limits[:, 0], limits[:, 1]))
    rng = np.random.default_rng(7)
    for _ in range(6):
        seeds.append(rng.uniform(limits[:, 0], limits[:, 1]))
    best = None
    for seed in seeds:
        result = least_squares(residual, seed, bounds=(limits[:, 0], limits[:, 1]),
                               max_nfev=200, ftol=1e-10, xtol=1e-10, gtol=1e-10)
        error = residual(result.x)
        score = np.linalg.norm(error[:3]) + 0.25 * np.linalg.norm(error[3:]) * 0.25
        if best is None or score < best[0]:
            best = (score, result.x, error)
        if np.linalg.norm(error[:3]) <= position_tolerance and np.linalg.norm(error[3:]) / 0.25 <= rotation_tolerance:
            return result.x
    score, q, error = best
    if np.linalg.norm(error[:3]) > 0.035 or np.linalg.norm(error[3:]) / 0.25 > 0.20:
        raise ValueError(f"{side} target is not reachable: position error "
                         f"{np.linalg.norm(error[:3])*1000:.1f} mm, rotation error "
                         f"{np.linalg.norm(error[3:])/0.25:.3f} rad")
    return q
