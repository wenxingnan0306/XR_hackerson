"""Compare a real robot's reported end pose against the URDF's forward kinematics.

Run inside this project's container, using a report produced on the board by
``robot_probe.py``:

    python -B 02_projects/quanta_sim/compare_fk.py probe/robot_probe_report.json

Why this matters: WALL-X documents its ``position`` as the **bare flange** pose,
while this simulator commands a TCP site 80.074 mm ahead of the flange (H jaw).
If the real SDK instead reports a tool point, every pose we send or receive would
be off by that tool offset.  Rather than assume, this sets the robot's measured
joint angles into the same URDF in MuJoCo and compares:

* ``flange``  - the ``*_arm_gripper_base_link`` origin (the bare flange);
* ``tcp``     - the ``*_tcp`` site our simulator commands.

Whichever matches the SDK pose tells us which convention the hardware uses.  A
residual rotation is reported as axis-angle, which exposes axis or sign flips
even when the position matches.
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


def load(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def rotation_from_xyzw(values) -> Rotation:
    x, y, z, w = (float(v) for v in values)
    return Rotation.from_quat([x, y, z, w])


def body_pose(model, data, name: str):
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    if body < 0:
        return None
    return (data.xpos[body].copy(),
            Rotation.from_matrix(data.xmat[body].reshape(3, 3)))


def site_pose(model, data, name: str):
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, name)
    if site < 0:
        return None
    return (data.site_xpos[site].copy(),
            Rotation.from_matrix(data.site_xmat[site].reshape(3, 3)))


def main() -> None:
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    report = load(Path(sys.argv[1]))
    model = build_robot()
    data = mujoco.MjData(model)

    print(f"model bodies: {model.nbody}")
    for side in ("left", "right"):
        entry = (report.get("arms") or {}).get(side) or {}
        joints = (entry.get("joint_states") or {}).get("position")
        pose = entry.get("end_pose") or {}
        position = pose.get("position")
        quat = pose.get("orientation_xyzw")
        if not joints or not position or not quat or None in position or None in quat:
            print(f"\n{side}: incomplete data, skipped "
                  f"(joints={bool(joints)}, pose={bool(position)})")
            continue
        if len(joints) != 6:
            print(f"\n{side}: expected 6 joint angles, got {len(joints)}; skipped")
            continue

        names = [f"{side}_arm_joint{i}" for i in range(1, 7)]
        qadr = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
                for n in names]
        data.qpos[:] = model.qpos0
        data.qpos[qadr] = joints
        mujoco.mj_forward(model, data)

        sdk_position = np.array([float(v) for v in position])
        sdk_rotation = rotation_from_xyzw(quat)

        flange = body_pose(model, data, f"{side}_arm_gripper_base_link")
        tcp = site_pose(model, data, f"{side}_tcp")

        print(f"\n=== {side} ===")
        print(f"  SDK position          {np.round(sdk_position, 4).tolist()}")
        for label, candidate in (("flange (bare)", flange), ("tcp site", tcp)):
            if candidate is None:
                continue
            offset = sdk_position - candidate[0]
            residual = sdk_rotation * candidate[1].inv()
            angle = np.degrees(np.linalg.norm(residual.as_rotvec()))
            print(f"  {label:16s} {np.round(candidate[0], 4).tolist()}")
            print(f"    delta {np.round(offset, 4).tolist()}  |delta| {np.linalg.norm(offset) * 1000:6.1f} mm"
                  f"   rotation residual {angle:6.2f} deg")

        if flange is not None and tcp is not None:
            separation = np.linalg.norm(tcp[0] - flange[0])
            print(f"  flange->tcp in this URDF: {separation * 1000:.1f} mm")
            print("  Interpretation: the candidate with the small |delta| is the pose the "
                  "SDK reports.\n  If it is 'tcp site', subtract the tool offset before "
                  "sending to WALL-X.\n  If it is 'flange (bare)', the documented "
                  "convention already matches.")

    print("\nFrame note: positions are compared in this model's own world frame. "
          "If both candidates show a large constant offset, the SDK is reporting in a "
          "different base frame (e.g. chassis rather than arm base); record that offset "
          "and apply it when bridging, do not re-zero the CAD.")


if __name__ == "__main__":
    main()
