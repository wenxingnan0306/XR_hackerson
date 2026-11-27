"""Test frame hypotheses on the real robot's reported joint angles and end pose.

The robot is near its zero pose, so the SDK end pose is only ~1 cm from the arm
base.  That makes the raw position useless for choosing a frame.  The quaternion
is informative though: rotating the *nominal* tool direction by the reported
orientation, under different axis hypotheses, tells us which frame the SDK uses.

This writes nothing to the robot.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

REPORT = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/probe/robot_probe_report.json")


def quat_to_matrix(xyzw):
    x, y, z, w = [float(v) for v in xyzw]
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


report = json.loads(REPORT.read_text(encoding="utf-8"))
arms = report.get("arms") or {}

print(f"model: {(report.get('model_type') or {}).get('value')}")
print()

for side, entry in arms.items():
    pose = (entry.get("end_pose") or {})
    quat = pose.get("orientation_xyzw") or []
    position = pose.get("position") or []
    joints = (entry.get("joint_states") or {}).get("position") or []
    if len(quat) != 4 or None in quat:
        print(f"{side}: no usable quaternion, skipped")
        continue

    rotation = quat_to_matrix(quat)
    numeric = [v for v in position if isinstance(v, (int, float))]
    print(f"=== {side} ===")
    print(f"  joints (rad): {[round(v, 4) for v in joints]}")
    print(f"  reported position: {[round(float(v), 5) for v in numeric]}")
    print(f"  reported quat xyzw: {[round(float(v), 5) for v in quat]}")
    euler = np.degrees(np.array([
        math.atan2(rotation[2, 1], rotation[2, 2]),
        math.asin(max(-1.0, min(1.0, -rotation[2, 0]))),
        math.atan2(rotation[1, 0], rotation[0, 0]),
    ]))
    print(f"  rotation as RPY (deg, Rz*Ry*Rx): {np.round(euler, 2).tolist()}")

    # Where does each nominal tool axis point in the reported world frame?
    for label, local in (("base +X (forward)", np.array([1.0, 0.0, 0.0])),
                         ("base +Y (left)", np.array([0.0, 1.0, 0.0])),
                         ("base +Z (up)", np.array([0.0, 0.0, 1.0]))):
        world = rotation @ local
        print(f"  {label:20s} -> world {np.round(world, 3).tolist()}")

    # An arm at zero joints should have its tool pointing roughly along the
    # base 'forward' axis. Which local axis maps closest to world +X?
    candidates = {"+X": np.array([1.0, 0, 0]), "+Y": np.array([0, 1.0, 0]),
                  "+Z": np.array([0, 0, 1.0]), "-X": np.array([-1.0, 0, 0]),
                  "-Y": np.array([0, -1.0, 0]), "-Z": np.array([0, 0, -1.0])}
    best = max(candidates.items(), key=lambda kv: float((rotation @ kv[1])[0]))
    print(f"  local axis closest to world +X: {best[0]} "
          f"(dot={float((rotation @ best[1])[0]):.3f})")
    print()

print("What this settles and what it does not:")
print("  - The model is reported as 'quanta_x1' (not 'quanta_x1_pro'); the SDK")
print("    docs list EX001 as the X1 Pro, so confirm the physical machine matches.")
print("  - At the zero pose the end pose sits about 1 cm from the base, so the")
print("    flange/tool question CANNOT be answered from this pose alone.")
print("  - Move ONE arm by a known amount, re-run robot_probe, then run")
print("    compare_fk.py: with a non-zero pose the two hypotheses separate cleanly.")
