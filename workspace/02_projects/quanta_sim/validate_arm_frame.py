"""Small, reversible arm motion to validate the pose-frame calibration.

Purpose: ``arm_frame.py`` can SOLVE the SDK/URDF base offset from one pose, but
only a second pose at a different joint configuration can CHECK it. This moves one
joint of one arm by a small amount, reads the pose, and returns the arm to the
exact joint angles it started from.

Safety choices, deliberate:
  * one joint (default ``right`` arm, joint 2), default 0.15 rad ~ 8.6 deg;
  * the other five joints are commanded to their measured values, so nothing else
    drifts;
  * the start pose is read first and restored at the end, in a ``finally`` block,
    so an exception still returns the arm;
  * the tool pose is read before, at the target, and after the restore, and the
    script prints all three so the caller can confirm the arm really came back;
  * nothing else in the workspace is touched and the gripper is not commanded.

The motion is a slow joint-space interpolation (``--seconds``), not a step, so it
cannot lurch.

    python -B 02_projects/quanta_sim/validate_arm_frame.py --server 10.230.24.18:50051

Run inside the container, which has the official SDK.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np


def read_pose(arm):
    pose = arm.get_end_pose()
    p = pose.pose.position
    q = pose.pose.orientation
    return ([float(p.x), float(p.y), float(p.z)],
            [float(q.x), float(q.y), float(q.z), float(q.w)])


def read_joints(arm):
    return [float(v) for v in arm.get_joint_states().position]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server", default="10.230.24.18:50051")
    parser.add_argument("--side", choices=("left", "right"), default="right")
    parser.add_argument("--joint", type=int, default=2, help="1-based joint index")
    parser.add_argument("--delta", type=float, default=0.15, help="radians, small")
    parser.add_argument("--seconds", type=float, default=4.0, help="interpolation time")
    parser.add_argument("--out", type=Path, default=Path("probe_validate"))
    parser.add_argument("--no-takeover", action="store_true")
    args = parser.parse_args()

    from x2robot import connect
    from x2robot.sdk import (
        JointPositions, ManipulatorControlMode, ManipulatorControlModeParam,
        RobotModeParam, RobotWorkMode,
    )

    url = args.server if args.server.startswith("x2://") else f"x2://{args.server}"
    robot = connect(url)
    print(f"connected: {url}")

    if not args.no_takeover:
        robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK))
        robot.robot_control.set_manipulator_control_mode(
            ManipulatorControlModeParam(
                mode=ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS))
        print("work mode: SDK, manipulator: JOINT_POSITIONS")

    arm = getattr(robot, f"{args.side}_arm")
    start_joints = read_joints(arm)
    start_pose = read_pose(arm)
    print(f"\n{args.side} arm start")
    print(f"  joints (rad): {[round(v, 5) for v in start_joints]}")
    print(f"  end pose    : {[round(v, 5) for v in start_pose[0]]}")

    if len(start_joints) != 6:
        raise SystemExit(f"expected 6 joints, got {len(start_joints)}")

    index = args.joint - 1
    if not 0 <= index < 6:
        raise SystemExit("--joint must be 1..6")

    target = list(start_joints)
    target[index] = start_joints[index] + args.delta
    print(f"\nmoving j{args.joint} by {args.delta:+.3f} rad "
          f"({np.degrees(args.delta):+.1f} deg) over {args.seconds:.1f}s")
    print(f"  from {start_joints[index]:.4f} to {target[index]:.4f}")

    moved_pose = None
    try:
        steps = max(2, int(args.seconds / 0.05))
        for n in range(1, steps + 1):
            blend = n / steps
            command = [s + (t - s) * blend for s, t in zip(start_joints, target)]
            arm.set_joint_positions(JointPositions(positions=command))
            time.sleep(args.seconds / steps)
        time.sleep(0.6)
        moved_pose = read_pose(arm)
        moved_joints = read_joints(arm)
        print(f"\n{args.side} arm at target")
        print(f"  joints (rad): {[round(v, 5) for v in moved_joints]}")
        print(f"  end pose    : {[round(v, 5) for v in moved_pose[0]]}")
        displacement = float(np.linalg.norm(
            np.array(moved_pose[0]) - np.array(start_pose[0])))
        print(f"  moved {displacement * 1000:.1f} mm")
        if displacement < 0.002:
            print("  WARNING: almost no motion; the arm may be in gravity mode or")
            print("           the target joint is constrained. Do not use this pose")
            print("           as a second calibration sample.")
    finally:
        print(f"\nrestoring {args.side} arm to start joints")
        try:
            arm.set_joint_positions(JointPositions(positions=start_joints))
            time.sleep(1.2)
            restored_joints = read_joints(arm)
            restored_pose = read_pose(arm)
            joint_error = float(np.max(np.abs(
                np.array(restored_joints) - np.array(start_joints))))
            pose_error = float(np.linalg.norm(
                np.array(restored_pose[0]) - np.array(start_pose[0])))
            print(f"  joints error {joint_error:.5f} rad, "
                  f"pose error {pose_error * 1000:.2f} mm")
        except Exception as error:  # noqa: BLE001
            print(f"  RESTORE FAILED: {type(error).__name__}: {error}")
            print("  the arm is left where it is; recover it before continuing")

    if moved_pose is None:
        return

    args.out.mkdir(parents=True, exist_ok=True)
    report = {
        "server": args.server,
        "side": args.side,
        "joint": args.joint,
        "delta_rad": args.delta,
        "start": {"joints": start_joints, "position": start_pose[0],
                  "orientation_xyzw": start_pose[1]},
        "moved": {"joints": moved_joints, "position": moved_pose[0],
                  "orientation_xyzw": moved_pose[1]},
    }
    # Shape it like a robot_probe report so arm_frame.py can consume it directly.
    probe = {"arms": {}}
    for label, entry in (("start", report["start"]), ("moved", report["moved"])):
        probe["arms"][args.side] = {
            "joint_states": {"position": entry["joints"]},
            "end_pose": {"position": entry["position"],
                         "orientation_xyzw": entry["orientation_xyzw"]},
        }
        path = args.out / f"probe_{args.side}_{label}.json"
        path.write_text(json.dumps(probe, indent=2, ensure_ascii=False) + "\n",
                        encoding="utf-8")
        print(f"  wrote {path}")

    print("\nnext: verify the calibration against both poses")
    print(f"  python -B 02_projects/quanta_sim/arm_frame.py verify "
          f"{args.out}/probe_{args.side}_start.json {args.out}/probe_{args.side}_moved.json")


if __name__ == "__main__":
    main()
