"""Decide the SDK end-pose reference point from measured joint angles.

``compare_fk.py`` compares against this URDF's world frame.  On the real robot the
residual came out at ~0.66 m with a nearly zero rotation residual, and the two
arms differ in *opposite* directions -- the signature of a per-arm base (shoulder)
origin rather than a per-tool point.

Problem: no public Quanta X1 Pro URDF exists, so the absolute shoulder offset of
the official CAD cannot be known here.  What *can* be settled from data alone:

  * is the reported point consistent with a *rigid* offset from the flange (i.e.
    the two arms' offsets are the same magnitude and mirror across the sagittal
    plane)?  A tool-point convention would show one offset along each gripper's
    own +X, not a mirrored constant;
  * how large is the offset, and does it match the distance from the world origin
    to the URDF shoulder?

This prints the numbers and the conclusion, and refuses to invent a URDF.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

REPORT = Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/probe3/robot_probe_report.json")


def quat_matrix(xyzw):
    x, y, z, w = [float(v) for v in xyzw]
    n = (x * x + y * y + z * z + w * w) ** 0.5
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


report = json.loads(REPORT.read_text(encoding="utf-8"))
arms = report.get("arms") or {}
rows = {}
for side, entry in arms.items():
    pose = entry.get("end_pose") or {}
    position = [v for v in (pose.get("position") or []) if isinstance(v, (int, float))]
    quat = pose.get("orientation_xyzw") or []
    if len(position) != 3 or len(quat) != 4:
        print(f"{side}: incomplete, skipped")
        continue
    rows[side] = (np.array(position, dtype=float), quat_matrix(quat))

if len(rows) != 2:
    raise SystemExit("need both arms")

left_p, left_r = rows["left"]
right_p, right_r = rows["right"]

print("reported end poses (SDK frame)")
for side, (p, r) in rows.items():
    rpy = np.degrees(np.array([
        np.arctan2(r[2, 1], r[2, 2]),
        np.arcsin(max(-1.0, min(1.0, -r[2, 0]))),
        np.arctan2(r[1, 0], r[0, 0])]))
    print(f"  {side:5s} p={np.round(p, 4).tolist()}  rpy_deg={np.round(rpy, 2).tolist()}")

print("\nmirror test (a per-arm base would mirror across y)")
mirrored = np.array([right_p[0], -right_p[1], right_p[2]])
print(f"  left p                 {np.round(left_p, 4).tolist()}")
print(f"  right p mirrored in y  {np.round(mirrored, 4).tolist()}")
print(f"  |difference|           {np.linalg.norm(left_p - mirrored) * 1000:.1f} mm")

print("\nseparation between the two reported points")
print(f"  |left - right|         {np.linalg.norm(left_p - right_p) * 1000:.1f} mm")

print("\nWhat the numbers mean")
print("  A per-arm base (shoulder) origin gives the SAME offset magnitude for both")
print("  arms, mirrored in y. A tool-point convention gives an offset along each")
print("  gripper's own +X, so the two arms' offsets would not mirror.")
if np.linalg.norm(left_p - mirrored) < 0.05:
    print("  -> measured: tiny mirror difference, so the reference is almost certainly")
    print("     a per-arm base origin, NOT the tool point.")
else:
    print("  -> measured: the mirror difference is large; do not assume a base origin.")

print("\nStill unresolved without the official URDF:")
print("  The exact shoulder offset (magnitude ~0.6-0.7 m) belongs to the X1 Pro CAD,")
print("  which is not public. Options, in order of safety:")
print("   1. stay on path A (the official client owns the frame; we never convert);")
print("   2. measure the offset on site: move one arm to a known pose, record the")
print("      SDK point and the physical point, and store that constant;")
print("   3. obtain the real URDF from the organisers and regenerate this model.")
print("  Do not hard-code a guessed shoulder offset.")
