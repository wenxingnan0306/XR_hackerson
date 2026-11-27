"""Self-test for compare_fk.py by fabricating reports from this simulator.

Two synthetic reports are written: one whose end pose *is* the bare flange, one
whose end pose *is* the TCP site.  Running compare_fk.py on each must pick the
matching candidate, otherwise the discriminator cannot be trusted on real data.
"""
import json
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from quanta_sim.robot import build_robot  # noqa: E402

model = build_robot()
data = mujoco.MjData(model)


def report_for(kind: str, path: Path) -> None:
    arms = {}
    for side in ("left", "right"):
        qadr = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
                for n in (f"{side}_arm_joint{i}" for i in range(1, 7))]
        data.qpos[:] = model.qpos0
        data.qpos[qadr] = np.array([0.1, 1.6, -1.0, 0.2, 0.3, -0.1])
        mujoco.mj_forward(model, data)
        if kind == "flange":
            body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY,
                                     f"{side}_arm_gripper_base_link")
            position, rotation = data.xpos[body].copy(), Rotation.from_matrix(
                data.xmat[body].reshape(3, 3))
        else:
            site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_tcp")
            position, rotation = data.site_xpos[site].copy(), Rotation.from_matrix(
                data.site_xmat[site].reshape(3, 3))
        quat = rotation.as_quat()  # x y z w
        arms[side] = {
            "joint_states": {"position": [float(x) for x in data.qpos[qadr]]},
            "end_pose": {"position": [float(x) for x in position],
                         "orientation_xyzw": [float(x) for x in quat]},
        }
    path.write_text(json.dumps({"arms": arms}, indent=2), encoding="utf-8")


for kind in ("flange", "tcp"):
    target = HERE.parent / f"fk_selftest_{kind}.json"
    report_for(kind, target)
    print(f"\n===== synthetic report: end pose = {kind} =====")
    result = subprocess.run([sys.executable, str(HERE / "compare_fk.py"), str(target)],
                            capture_output=True, text=True)
    print(result.stdout.strip()[:1400] or result.stderr[-800:])
    target.unlink(missing_ok=True)
