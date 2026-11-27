"""On-site calibration for a two-arm bridge: SDK pose frame <-> URDF arm frame.

Result of the measurement on the real robot (2026-11-27): the SDK reports the
**bare flange** pose in an arm-local frame that is axis-aligned with the URDF arm
root (rotation residual 0.00 deg left, 0.79 deg right, which matches the arms'
actual posture error).  Both arms therefore solve to the same base origin, which
only happens if the flange hypothesis is right:

    flange: left [-0.1185, -0.0025, -0.1185]   right [-0.1186, -0.0030, -0.1144]
    tcp   : left [-0.1904,  0.0203, -0.0915]   right [-0.1701, -0.0227, -0.0563]

So a bridge that touches only the arms needs one constant per arm, and no
whole-robot URDF (which is not public).

This module turns that measurement into something reusable:

* ``verify``  - re-derive the base origin from any set of probe reports and report
  how consistent it is; a drift means the calibration is stale or the robot moved.
* ``write``   - store the accepted constant into a JSON file the bridge reads.
* ``apply``   - convert between the two frames at runtime.

Validity: one pose per arm is enough to *solve* the constant but not to *check* it.
Always verify with a second pose at a clearly different joint configuration.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
DEFAULT_OUT = HERE / "arm_frame_calibration.json"

# Measured 2026-11-27 on the competition robot, flange hypothesis.
MEASURED_2026_11_27 = {
    "note": "SDK reports the bare flange in an arm-local, axis-aligned frame.",
    "source": "robot_probe.py + arm_base_from_pose.py, poses home and default",
    "left": {"origin_urdf_m": [-0.1185, -0.0025, -0.1185],
             "rotation_residual_deg": 0.00},
    "right": {"origin_urdf_m": [-0.1186, -0.0030, -0.1144],
              "rotation_residual_deg": 0.79},
    "agreement_mm": 4.0,
    "tool_offset_m": 0.0,
}


def load_report(path: Path) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def urdf_tool_in_base(model, data, side: str, joints, *, point: str = "flange"):
    """Tool pose expressed in the URDF arm-base frame."""
    import mujoco

    qadr = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT,
                                              f"{side}_arm_joint{i}")]
            for i in range(1, 7)]
    data.qpos[:] = model.qpos0
    data.qpos[qadr] = [float(v) for v in joints]
    mujoco.mj_forward(model, data)

    arm_root = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{side}_arm_link1")
    root_pos = data.xpos[arm_root].copy()
    root_rot = Rotation.from_matrix(data.xmat[arm_root].reshape(3, 3))

    if point == "flange":
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY,
                                 f"{side}_arm_gripper_base_link")
        tool_pos = data.xpos[body].copy()
        tool_rot = Rotation.from_matrix(data.xmat[body].reshape(3, 3))
    else:
        site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_tcp")
        tool_pos = data.site_xpos[site].copy()
        tool_rot = Rotation.from_matrix(data.site_xmat[site].reshape(3, 3))

    return root_rot.inv().apply(tool_pos - root_pos), root_rot, tool_rot


def derive_origins(reports: list[Path], *, point: str = "flange") -> dict:
    """For every (report, arm) compute the implied arm-base origin."""
    from quanta_sim.robot import build_robot
    import mujoco

    model = build_robot()
    data = mujoco.MjData(model)
    per_side: dict[str, list[dict]] = {"left": [], "right": []}

    for path in reports:
        report = load_report(path)
        for side, entry in (report.get("arms") or {}).items():
            joints = (entry.get("joint_states") or {}).get("position")
            pose = entry.get("end_pose") or {}
            position = [v for v in (pose.get("position") or [])
                        if isinstance(v, (int, float))]
            quat = pose.get("orientation_xyzw") or []
            if not joints or len(joints) != 6 or len(position) != 3 or len(quat) != 4:
                continue
            in_base, root_rot, tool_rot = urdf_tool_in_base(
                model, data, side, joints, point=point)
            sdk_pos = np.array([float(v) for v in position])
            sdk_rot = Rotation.from_quat([float(v) for v in quat])
            residual = sdk_rot * (root_rot * tool_rot).inv()
            per_side[side].append({
                "report": path.name,
                "origin": (sdk_pos - in_base).tolist(),
                "rotation_residual_deg": float(np.degrees(
                    np.linalg.norm(residual.as_rotvec()))),
            })
    return per_side


def verify(reports: list[Path], *, point: str = "flange") -> int:
    per_side = derive_origins(reports, point=point)
    print(f"hypothesis: the SDK reports the {point} point")
    worst = 0.0
    for side, rows in per_side.items():
        if not rows:
            print(f"  {side:5s} no samples")
            continue
        origins = np.array([r["origin"] for r in rows])
        mean = origins.mean(axis=0)
        spread = np.linalg.norm(origins - mean, axis=1)
        worst = max(worst, float(spread.max()) if len(rows) > 1 else 0.0)
        print(f"  {side:5s} n={len(rows)}  mean origin {np.round(mean, 4).tolist()}"
              f"  spread {spread.max() * 1000:6.1f} mm"
              f"  rot residual {max(r['rotation_residual_deg'] for r in rows):5.2f} deg")
        for row in rows:
            print(f"        {row['report']}: {np.round(row['origin'], 4).tolist()}")
    if len(per_side["left"]) > 1 or len(per_side["right"]) > 1:
        print(f"\nlargest spread across poses: {worst * 1000:.1f} mm")
        print("  < 10 mm  -> calibration is valid across poses")
        print("  >= 10 mm -> the hypothesis or the joints are wrong; do not bridge")
    else:
        print("\nonly one pose per arm: this SOLVES the constant but cannot CHECK it.")
        print("move one arm to a clearly different pose and probe again.")
    return 0 if worst < 0.01 or worst == 0.0 else 1


def write_calibration(reports: list[Path], out: Path, *, point: str = "flange") -> None:
    per_side = derive_origins(reports, point=point)
    payload = {
        "note": f"arm-base origin in URDF coordinates, assuming the SDK reports "
                f"the {point} point",
        "derived_from": [p.name for p in reports],
        "left": {"origin_urdf_m": np.array(
            [r["origin"] for r in per_side["left"]]).mean(axis=0).tolist()},
        "right": {"origin_urdf_m": np.array(
            [r["origin"] for r in per_side["right"]]).mean(axis=0).tolist()},
        "tool_offset_m": 0.0 if point == "flange" else 0.080074,
    }
    out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {out}")


def apply_demo(calibration: Path) -> None:
    """Show a round trip: SDK pose -> URDF arm-base pose and back."""
    data = json.loads(Path(calibration).read_text(encoding="utf-8"))
    for side in ("left", "right"):
        origin = np.array(data[side]["origin_urdf_m"], dtype=float)
        sdk_in_base = np.array([0.25, 0.02, 0.18])
        urdf_world = sdk_in_base + origin
        back = urdf_world - origin
        print(f"{side}: sdk {np.round(sdk_in_base, 3).tolist()} "
              f"-> urdf world {np.round(urdf_world, 3).tolist()} "
              f"-> back {np.round(back, 3).tolist()}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=("verify", "write", "apply"))
    parser.add_argument("reports", nargs="*", type=Path)
    parser.add_argument("--point", choices=("flange", "tcp"), default="flange")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    if args.command == "verify":
        raise SystemExit(verify(args.reports, point=args.point))
    if args.command == "write":
        write_calibration(args.reports, args.out, point=args.point)
        return
    apply_demo(args.out)


if __name__ == "__main__":
    main()
