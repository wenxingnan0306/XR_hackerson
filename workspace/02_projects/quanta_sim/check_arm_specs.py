"""Check the pinned URDF against the published ArtiXon Arm-6A specifications.

The arm is an ArtiXon Arm-6A: 6 axes, 649 mm reach excluding the gripper, 3 kg
payload, 5 kg mass, +-1 mm repeatability.  Reach is a geometric quantity, so it
can be measured here and compared, which is far stronger evidence than "the model
looks right".

For each arm this reports:
  * the maximum distance from the arm root to the flange over a joint sweep;
  * the same to the TCP site;
  * the URDF's declared joint limits, next to the SDK-documented ones.

If the flange reach matches ~649 mm, the pinned arm chain is the ArtiXon Arm-6A
and the two-arm bridge geometry is trustworthy.  A mismatch means the URDF is a
different arm and the calibration must not be reused on hardware.
"""
from __future__ import annotations

import mujoco
import numpy as np

from quanta_sim.robot import build_robot

# Published ArtiXon Arm-6A numbers (x2robot.com product page).
PUBLISHED_REACH_MM = 649.0
# SDK documentation (docs/API_Quanta_X1.md) for Quanta_X1 / Desktop.
SDK_LIMITS = {
    "lower": [-2.792, 0.0, -3.14, -1.57, -1.4, -1.745],
    "upper": [2.792, 3.44, 0.0, 1.57, 1.4, 1.745],
}

model = build_robot()
data = mujoco.MjData(model)

print(f"published ArtiXon Arm-6A reach: {PUBLISHED_REACH_MM:.0f} mm (excluding gripper)\n")

rng = np.random.default_rng(11)
for side in ("left", "right"):
    joint_names = [f"{side}_arm_joint{i}" for i in range(1, 7)]
    qadr = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
            for n in joint_names]
    limits = model.jnt_range[[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)
                              for n in joint_names]]

    root = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_arm_link1")
    flange = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY,
                               f"{side}_arm_gripper_base_link")
    tcp = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_tcp")

    best_flange = 0.0
    best_tcp = 0.0
    best_q = None
    for _ in range(20000):
        q = rng.uniform(limits[:, 0], limits[:, 1])
        data.qpos[:] = model.qpos0
        data.qpos[qadr] = q
        mujoco.mj_forward(model, data)
        d_flange = float(np.linalg.norm(data.xpos[flange] - data.xpos[root]))
        d_tcp = float(np.linalg.norm(data.site_xpos[tcp] - data.xpos[root]))
        if d_flange > best_flange:
            best_flange = d_flange
            best_q = q.copy()
        best_tcp = max(best_tcp, d_tcp)

    print(f"=== {side} ===")
    print(f"  max reach to flange : {best_flange * 1000:7.1f} mm")
    print(f"  max reach to TCP    : {best_tcp * 1000:7.1f} mm")
    print(f"  published           : {PUBLISHED_REACH_MM:7.1f} mm")
    delta = best_flange * 1000 - PUBLISHED_REACH_MM
    verdict = "MATCH" if abs(delta) < 25 else "MISMATCH"
    print(f"  difference          : {delta:+7.1f} mm  -> {verdict}")
    print(f"  joints at max reach : {np.round(best_q, 2).tolist()}")

    print("  joint limits (URDF) vs SDK docs:")
    for index, name in enumerate(joint_names):
        lo, hi = limits[index]
        sdk_lo = SDK_LIMITS["lower"][index]
        sdk_hi = SDK_LIMITS["upper"][index]
        flag = "" if (abs(lo - sdk_lo) < 0.02 and abs(hi - sdk_hi) < 0.02) else "  <-- differs"
        print(f"    {name:22s} URDF [{lo:+.3f}, {hi:+.3f}]  "
              f"SDK [{sdk_lo:+.3f}, {sdk_hi:+.3f}]{flag}")
    print()

print("Note: 'reach to flange' is comparable to the published figure because the")
print("published reach excludes the gripper. TCP sits further out by the tool offset.")
