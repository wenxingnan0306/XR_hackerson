"""Find the arm-base origin from a single measured pose (two-arm scope only).

Since only the two arms matter, the whole-robot URDF is irrelevant.  For a 6-axis
arm the pose of its tool relative to its own base is a pure function of the joint
angles.  So for ONE measured configuration:

    p_sdk = R_b2s @ p_tool_in_base + t_b2s

If we additionally assume the SDK base frame is axis-aligned with the URDF
shoulder (which the 0.79 deg rotation residual already suggests), then
``R_b2s`` is a rotation of at most a few degrees and the base origin is simply

    origin = p_sdk - R_b2s @ p_tool_in_base

This computes the tool pose in the URDF *arm-base* frame (translating away the
shoulder offset, which the public URDF does have) and prints the implied base
origin plus the distance to each arm's shoulder in the URDF.  Agreement between
the two arms, and with the URDF's own shoulder positions, is the check.

Writes nothing to the robot.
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


def main() -> None:
    paths = sys.argv[1:]
    if not paths:
        raise SystemExit(__doc__)

    model = build_robot()
    data = mujoco.MjData(model)

    # The public URDF's arm-base (shoulder) positions, in its own world frame.
    mujoco.mj_forward(model, data)
    shoulder = {}
    for side in ("left", "right"):
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY,
                                 f"{side}_arm_gripper_base_link")
        # Walk up to the arm's root link (link1's parent chain start).
        arm_root = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY,
                                     f"{side}_arm_link1")
        shoulder[side] = (data.xpos[arm_root].copy(),
                          Rotation.from_matrix(data.xmat[arm_root].reshape(3, 3)))

    print("URDF arm roots (world frame, for reference):")
    for side, (pos, rot) in shoulder.items():
        print(f"  {side:5s} origin={np.round(pos, 4).tolist()} "
              f"rpy_deg={np.round(np.degrees(rot.as_euler('xyz')), 2).tolist()}")

    for path in paths:
        report = json.loads(Path(path).read_text(encoding="utf-8"))
        print(f"\n=== {Path(path).name} ===")
        for side, entry in (report.get("arms") or {}).items():
            joints = (entry.get("joint_states") or {}).get("position")
            pose = entry.get("end_pose") or {}
            position = [v for v in (pose.get("position") or [])
                        if isinstance(v, (int, float))]
            quat = pose.get("orientation_xyzw") or []
            if not joints or len(joints) != 6 or len(position) != 3 or len(quat) != 4:
                print(f"  {side}: incomplete, skipped")
                continue

            qadr = [model.jnt_qposadr[mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_arm_joint{i}")]
                for i in range(1, 7)]
            data.qpos[:] = model.qpos0
            data.qpos[qadr] = [float(v) for v in joints]
            mujoco.mj_forward(model, data)

            # Tool pose in the URDF world frame, then converted into the arm's own
            # base frame using the URDF's shoulder transform.
            base_pos, base_rot = shoulder[side]
            for label, tool_pos, tool_rot in (
                ("flange", data.xpos[mujoco.mj_name2id(
                    model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_arm_gripper_base_link")].copy(),
                 Rotation.from_matrix(data.xmat[mujoco.mj_name2id(
                     model, mujoco.mjtObj.mjOBJ_BODY,
                     f"{side}_arm_gripper_base_link")].reshape(3, 3))),
                ("tcp", data.site_xpos[mujoco.mj_name2id(
                    model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_tcp")].copy(),
                 Rotation.from_matrix(data.site_xmat[mujoco.mj_name2id(
                     model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_tcp")].reshape(3, 3))),
            ):
                in_base = base_rot.inv().apply(tool_pos - base_pos)

                sdk_pos = np.array([float(v) for v in position])
                sdk_rot = Rotation.from_quat([float(v) for v in quat])

                # Rotation that takes the URDF tool orientation (in base frame)
                # to the SDK orientation: identity if the frames are aligned.
                residual = sdk_rot * (base_rot * tool_rot).inv()
                angle = np.degrees(np.linalg.norm(residual.as_rotvec()))
                # Base origin implied if the frames ARE aligned.
                origin = sdk_pos - in_base

                print(f"  {side:5s} {label:6s}")
                print(f"        tool in arm base: {np.round(in_base, 4).tolist()}"
                      f"  |r|={np.linalg.norm(in_base) * 1000:.1f} mm")
                print(f"        SDK orientation vs URDF (aligned frames): {angle:.2f} deg")
                print(f"        implied arm-base origin: {np.round(origin, 4).tolist()}"
                      f"  |origin|={np.linalg.norm(origin) * 1000:.1f} mm")

    print("\nHow to read this")
    print("  If 'SDK orientation vs URDF' is small, the SDK's arm base frame is")
    print("  axis-aligned with the URDF's, and 'implied arm-base origin' is where")
    print("  the SDK's per-arm origin sits in URDF coordinates. That is the ONLY")
    print("  constant a two-arm bridge needs.")
    print("  Validity needs two poses with different joint angles: a wrong constant")
    print("  gives different implied origins, the right one gives the same origin.")


if __name__ == "__main__":
    main()
