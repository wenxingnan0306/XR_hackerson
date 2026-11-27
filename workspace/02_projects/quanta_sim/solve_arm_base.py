"""Solve the fixed transform between the SDK end-pose frame and the URDF arm base.

The competition only needs the two arms, so the rest of the robot does not matter.
For a 6-axis arm the tool pose relative to its own base is fully determined by the
joint angles.  If the SDK reports the pose in that per-arm base frame, then the two
poses must agree up to one constant rigid transform per arm:

    T_sdk = T_base_to_sdk @ T_urdf_tool

Given several measured joint configurations, this solves that constant transform
by least squares and then reports the residual.  A small residual proves the model
is right and hands us the exact numbers needed to bridge the two frames -- no
official whole-robot URDF required.

Writes nothing to the robot. Consumes one or more robot_probe reports.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from quanta_sim.robot import build_robot  # noqa: E402


def quat_matrix(xyzw):
    x, y, z, w = [float(v) for v in xyzw]
    return Rotation.from_quat([x, y, z, w]).as_matrix()


def load_samples(paths):
    """Collect (side, joints, position, rotation) from probe reports."""
    samples = []
    for path in paths:
        report = json.loads(Path(path).read_text(encoding="utf-8"))
        for side, entry in (report.get("arms") or {}).items():
            joints = (entry.get("joint_states") or {}).get("position")
            pose = entry.get("end_pose") or {}
            position = pose.get("position") or []
            quat = pose.get("orientation_xyzw") or []
            position = [v for v in position if isinstance(v, (int, float))]
            if not joints or len(joints) != 6 or len(position) != 3 or len(quat) != 4:
                continue
            samples.append({
                "source": str(path), "side": side,
                "joints": np.array([float(x) for x in joints]),
                "position": np.array([float(x) for x in position]),
                "rotation": quat_matrix(quat),
            })
    return samples


def urdf_tool_pose(model, data, side, joints, variant):
    """Tool pose in the URDF world frame for the given joint angles."""
    qadr = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
            for n in (f"{side}_arm_joint{i}" for i in range(1, 7))]
    data.qpos[:] = model.qpos0
    data.qpos[qadr] = joints
    mujoco.mj_forward(model, data)
    if variant == "flange":
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY,
                                 f"{side}_arm_gripper_base_link")
        return data.xpos[body].copy(), Rotation.from_matrix(data.xmat[body].reshape(3, 3))
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_tcp")
    return (data.site_xpos[site].copy(),
            Rotation.from_matrix(data.site_xmat[site].reshape(3, 3)))


def solve_per_arm(samples, model, data, variant):
    """One constant transform per arm: p_sdk = R p_urdf + t, R_sdk = R R_urdf."""
    results = {}
    for side in ("left", "right"):
        group = [s for s in samples if s["side"] == side]
        if len(group) < 3:
            results[side] = {"error": f"need >=3 samples, have {len(group)}"}
            continue

        # Rotation: solve R minimizing sum |R * R_urdf - R_sdk|. With a single
        # sample this is exact; with several, average via SVD.
        rotations = []
        for sample in group:
            _, r_urdf = urdf_tool_pose(model, data, side, sample["joints"], variant)
            rotations.append(sample["rotation"] @ r_urdf.T)
        stacked = np.mean(rotations, axis=0)
        u, _, vt = np.linalg.svd(stacked)
        rotation = u @ vt
        if np.linalg.det(rotation) < 0:
            u[:, -1] *= -1
            rotation = u @ vt

        # Translation: t = mean(p_sdk - R p_urdf).
        offsets = []
        for sample in group:
            p_urdf, _ = urdf_tool_pose(model, data, side, sample["joints"], variant)
            offsets.append(sample["position"] - rotation @ p_urdf)
        translation = np.mean(offsets, axis=0)

        # Residuals.
        position_errors = []
        rotation_errors = []
        for sample in group:
            p_urdf, r_urdf = urdf_tool_pose(model, data, side, sample["joints"], variant)
            predicted_p = rotation @ p_urdf + translation
            predicted_r = rotation @ r_urdf.as_matrix()
            position_errors.append(np.linalg.norm(predicted_p - sample["position"]))
            rotation_errors.append(np.degrees(np.linalg.norm(
                Rotation.from_matrix(predicted_r.T @ sample["rotation"]).as_rotvec())))

        euler = Rotation.from_matrix(rotation).as_euler("xyz")
        results[side] = {
            "samples": len(group),
            "translation_m": translation.tolist(),
            "translation_norm_m": float(np.linalg.norm(translation)),
            "rotation_rpy_deg": np.degrees(euler).tolist(),
            "max_position_error_mm": float(max(position_errors) * 1000),
            "max_rotation_error_deg": float(max(rotation_errors)),
        }
    return results


def main() -> None:
    paths = sys.argv[1:]
    if not paths:
        raise SystemExit(__doc__)
    samples = load_samples(paths)
    if not samples:
        raise SystemExit("no usable samples (need joints + end pose)")

    print(f"samples: {len(samples)} from {len(paths)} report(s)")
    for sample in samples:
        print(f"  {sample['side']:5s} joints={np.round(sample['joints'], 3).tolist()} "
              f"p={np.round(sample['position'], 4).tolist()}")

    model = build_robot()
    data = mujoco.MjData(model)

    for variant in ("flange", "tcp"):
        print(f"\n=== hypothesis: the SDK reports the {variant} point ===")
        results = solve_per_arm(samples, model, data, variant)
        for side, result in results.items():
            if "error" in result:
                print(f"  {side:5s} {result['error']}")
                continue
            print(f"  {side:5s} n={result['samples']}  "
                  f"|t|={result['translation_norm_m'] * 1000:7.1f} mm  "
                  f"t={np.round(result['translation_m'], 4).tolist()}  "
                  f"R_rpy={np.round(result['rotation_rpy_deg'], 2).tolist()} deg")
            print(f"        residual: position {result['max_position_error_mm']:.1f} mm, "
                  f"rotation {result['max_rotation_error_deg']:.2f} deg")

    print("\nInterpretation")
    print("  A per-arm constant transform with a small residual means the SDK reports")
    print("  the tool pose in that arm's own base frame, and the printed translation")
    print("  is the offset from the URDF world origin to that base. That single")
    print("  constant is all a two-arm bridge needs - no whole-robot URDF required.")
    print("  With only one pose per arm the solve is exact by construction, so the")
    print("  residual proves nothing yet; move one arm and re-probe to validate.")


if __name__ == "__main__":
    main()
