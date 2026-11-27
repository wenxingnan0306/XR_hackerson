"""Connect to a real Quanta X1 Pro and report what it says. Read-only where possible.

Run inside the container, which already has the official ``x2robot`` SDK:

    docker exec -it quanta bash
    ROBOT_HOST=10.230.24.18 /workspace/.work/quanta-real-env/bin/python \
        -B /workspace/02_projects/quanta_sim/robot_probe.py \\
        --server 10.230.24.18:50051 --no-takeover --out /tmp/probe

Use --no-takeover to read model information, arm state and cameras without
switching the robot into SDK work mode.

``--sweep-gripper`` is the only motion, and it is opt-in.

Use the report with ``compare_fk.py`` to check the SDK's end-pose reference.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path


def safe(obj, *names, default=None):
    """Read the first attribute that exists; never raise on SDK field renames."""
    for name in names:
        try:
            value = getattr(obj, name)
        except Exception:  # noqa: BLE001
            continue
        if value is not None:
            return value
    return default


def as_list(value):
    if value is None:
        return None
    try:
        return [float(x) for x in value]
    except Exception:  # noqa: BLE001
        return repr(value)


def pose_dict(pose_stamped):
    """Flatten a PoseStamped into numbers, without losing the raw text.

    The SDK's message classes expose nested objects whose scalar fields may be
    floats or strings depending on the protobuf backend, so each component is
    converted explicitly instead of trusting ``getattr``.
    """
    pose = getattr(pose_stamped, "pose", pose_stamped)

    def number(container, *names):
        for name in names:
            try:
                value = getattr(container, name)
            except Exception:  # noqa: BLE001
                continue
            if value is None:
                continue
            for cast in (float,):
                try:
                    return cast(value)
                except (TypeError, ValueError):
                    continue
        return None

    position = getattr(pose, "position", None)
    orientation = getattr(pose, "orientation", None)
    return {
        "frame_id": getattr(getattr(pose_stamped, "header", None), "frame_id", None),
        "position": [number(position, "x"), number(position, "y"), number(position, "z")],
        "orientation_xyzw": [number(orientation, "x"), number(orientation, "y"),
                             number(orientation, "z"), number(orientation, "w")],
        "raw": repr(pose_stamped)[:400],
    }


def gripper_dict(gripper_controller):
    try:
        position = gripper_controller.get_position()
    except Exception as error:  # noqa: BLE001
        return {"error": f"{type(error).__name__}: {error}"}
    return {"position": as_list(safe(position, "position")),
            "raw": repr(position)[:200]}


def save_image(get_image, path: Path) -> dict:
    try:
        image = get_image(timeout=3)
    except Exception as error:  # noqa: BLE001
        return {"error": f"{type(error).__name__}: {error}"}
    data = safe(image, "data")
    if data is None:
        return {"error": "no data field"}
    payload = bytes(data)
    path.write_bytes(payload)
    return {"path": str(path), "bytes": len(payload),
            "format": safe(image, "format"), "raw": repr(image)[:160]}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server", default="localhost:50051")
    parser.add_argument("--out", type=Path, default=Path("probe"))
    parser.add_argument("--sweep-gripper", action="store_true")
    parser.add_argument("--no-capture", action="store_true")
    parser.add_argument("--no-takeover", action="store_true",
                        help="Read only: skip set_work_mode (may fail if not in SDK mode)")
    args = parser.parse_args()
    if args.no_takeover and args.sweep_gripper:
        parser.error("--no-takeover cannot be combined with --sweep-gripper")

    report: dict = {"server": args.server, "started_at": time.time()}

    try:
        import x2robot
        from x2robot import connect
        from x2robot.sdk import (
            GripperPosition, ManipulatorControlMode, ManipulatorControlModeParam,
            RobotModeParam, RobotWorkMode,
        )
        report["sdk"] = {"import": "ok",
                         "version": getattr(x2robot, "__version__", "<none>"),
                         "path": getattr(x2robot, "__file__", "<none>")}
    except Exception as error:  # noqa: BLE001
        report["sdk"] = {"import": "failed", "error": f"{type(error).__name__}: {error}"}
        print(json.dumps(report, ensure_ascii=False, indent=2))
        raise SystemExit(2)

    args.out.mkdir(parents=True, exist_ok=True)

    url = args.server if args.server.startswith("x2://") else f"x2://{args.server}"
    try:
        started = time.perf_counter()
        robot = connect(url)
        report["connect"] = {"url": url, "status": "ok",
                             "elapsed_s": round(time.perf_counter() - started, 2)}
    except Exception as error:  # noqa: BLE001
        report["connect"] = {"url": url, "status": "failed",
                             "error": f"{type(error).__name__}: {error}"}
        print(json.dumps(report, ensure_ascii=False, indent=2))
        raise SystemExit(3)

    for label, getter in (
        ("model_type", lambda: robot.system.get_model_type()),
        ("static_info", lambda: robot.system.get_static_info()),
        ("dynamic_info", lambda: robot.system.get_dynamic_info()),
    ):
        try:
            value = getter()
            report[label] = {
                "value": repr(value)[:900],
                "attrs": {k: repr(getattr(value, k))[:200]
                          for k in dir(value)
                          if not k.startswith("_")
                          and not callable(getattr(value, k, None))},
            }
        except Exception as error:  # noqa: BLE001
            report[label] = {"error": f"{type(error).__name__}: {error}"}

    if not args.no_takeover:
        try:
            robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK))
            report["work_mode"] = "SDK"
        except Exception as error:  # noqa: BLE001
            report["work_mode"] = f"failed: {type(error).__name__}: {error}"
        try:
            robot.robot_control.set_manipulator_control_mode(
                ManipulatorControlModeParam(
                    mode=ManipulatorControlMode.MANIPULATOR_END_POSE))
            report["manipulator_mode"] = "END_POSE"
        except Exception as error:  # noqa: BLE001
            report["manipulator_mode"] = f"failed: {type(error).__name__}: {error}"

    report["arms"] = {}
    for side in ("left", "right"):
        arm = getattr(robot, f"{side}_arm", None)
        entry: dict = {}
        if arm is None:
            report["arms"][side] = {"error": "no arm controller"}
            continue
        try:
            joints = arm.get_joint_states()
            entry["joint_states"] = {"name": list(getattr(joints, "name", []) or []),
                                     "position": as_list(getattr(joints, "position", None)),
                                     "velocity": as_list(getattr(joints, "velocity", None)),
                                     "effort": as_list(getattr(joints, "effort", None))}
        except Exception as error:  # noqa: BLE001
            entry["joint_states"] = {"error": f"{type(error).__name__}: {error}"}
        try:
            entry["end_pose"] = pose_dict(arm.get_end_pose())
        except Exception as error:  # noqa: BLE001
            entry["end_pose"] = {"error": f"{type(error).__name__}: {error}"}
        gripper = getattr(robot, f"{side}_gripper", None)
        entry["gripper"] = gripper_dict(gripper) if gripper is not None else \
            {"error": "no controller"}
        report["arms"][side] = entry

    if args.sweep_gripper:
        report["gripper_sweep"] = {}
        for side in ("left", "right"):
            gripper = getattr(robot, f"{side}_gripper", None)
            if gripper is None:
                continue
            samples = []
            for target in (0.0, 0.5, 1.0, 2.0, 3.0, 4.0, 4.5, 5.0):
                try:
                    gripper.set_position(GripperPosition(position=target))
                except Exception as error:  # noqa: BLE001
                    samples.append({"target": target,
                                    "error": f"{type(error).__name__}: {error}"})
                    break
                time.sleep(0.6)
                samples.append({"target": target,
                                "reported": as_list(safe(gripper.get_position(), "position"))})
            report["gripper_sweep"][side] = samples
            try:
                gripper.set_position(GripperPosition(position=0.0))
            except Exception:  # noqa: BLE001
                pass

    if not args.no_capture:
        report["cameras"] = {}
        for name, component, method in (
            ("front", "head_camera", "get_rgb_image"),
            ("left_wrist", "left_arm_camera", "get_raw_image"),
            ("right_wrist", "right_arm_camera", "get_raw_image"),
        ):
            getter = getattr(getattr(robot, component, None), method, None)
            if getter is None:
                report["cameras"][name] = {"error": "no camera service"}
                continue
            report["cameras"][name] = save_image(getter, args.out / f"{name}.jpg")

    path = args.out / "robot_probe_report.json"
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8")

    print(f"\nreport: {path.resolve()}")
    summary = {k: report.get(k) for k in ("sdk", "connect", "work_mode",
                                          "manipulator_mode") if k in report}
    print(json.dumps(summary, ensure_ascii=False, indent=2)[:1500])
    for side, entry in (report.get("arms") or {}).items():
        pose = (entry.get("end_pose") or {}).get("position")
        joints = (entry.get("joint_states") or {}).get("position")
        grip = (entry.get("gripper") or {}).get("position")
        print(f"\n{side}: joints={joints}")
        print(f"{side}: end pose position={pose}")
        print(f"{side}: gripper={grip}")


if __name__ == "__main__":
    main()
