"""Run a scripted uni-robot-agent episode on one D1/D2/D3 rehearsal scene.

This is the no-LLM smoke path: the same Session, tools and executor used by the
real agent, with a deterministic policy standing in for the planner.  It proves
the framework-to-simulator contract before an LLM is put in the loop.

Example:
  .work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/demo.py --task D1 --case 1
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
PY = ROOT / ".work/quanta-sim-env/bin/python"


def register_integration() -> None:
    sys.path.insert(0, str(HERE / "ura_integration"))
    import quanta_bridge  # noqa: WPS433
    from uni_robot_agent.integrations import _INTEGRATION_REGISTRY

    _INTEGRATION_REGISTRY["quanta_sim"] = quanta_bridge


def wait_for(url: str, timeout: float = 60.0) -> None:
    deadline = time.time() + timeout
    last = None
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(url + "/info", timeout=2) as response:
                if response.status == 200:
                    return
        except Exception as error:  # noqa: BLE001
            last = error
            time.sleep(0.5)
    raise RuntimeError(f"Environment service did not start: {last}")


class Tools:
    def __init__(self, session):
        self.session = session
        self.history = []

    def call(self, name: str, arguments: dict):
        result = self.session.tools.call(name, arguments)
        self.history.append({"tool": name, "arguments": arguments,
                             "success": result.success, "error": result.error})
        if not result.success:
            print(f"  ! {name} failed: {result.error}")
        return result

    def move(self, arm, xyz, yaw=0.0, pitch=1.2, gripper=None, max_steps=24):
        target = {"arm": arm, "pose": [*xyz, 0.0, pitch, yaw]}
        if gripper is not None:
            target["gripper"] = gripper
        result = self.call("move", {"targets": [target], "profile": "approach",
                                    "max_steps": max_steps,
                                    "position_tolerance_m": 0.04,
                                    "orientation_tolerance_rad": 0.12})
        feedback = result.extra.get("feedback", {}) if result.extra else {}
        print(f"  {arm} move {tuple(round(v, 3) for v in xyz)} yaw={yaw:.2f} "
              f"reached={feedback.get('targets_reached')}")
        return result

    def grasp(self, arm, steps=6):
        result = self.call("grasp", {"targets": [{"arm": arm}], "steps": steps})
        print(f"  {arm} grasp ok={result.success}")
        return result

    def release(self, arm, steps=6):
        result = self.call("release", {"targets": [{"arm": arm}], "steps": steps})
        print(f"  {arm} release ok={result.success}")
        return result

    def capture(self):
        return self.call("capture_scene", {})


def policy_d1(t: Tools, case: int) -> None:
    def pick_place(arm, src, dst):
        t.move(arm, [src[0], src[1], 0.90], gripper=1.0)
        t.move(arm, [src[0], src[1], 0.80], gripper=1.0)
        t.grasp(arm, 6)
        t.move(arm, [src[0], src[1], 0.94], gripper=0.0)
        t.move(arm, [dst[0], dst[1], 0.90], gripper=0.0)
        t.release(arm, 6)

    if case == 1:
        pick_place("right", [0.46, -0.30], [0.28, 0.14])
        pick_place("left", [0.44, -0.06], [0.28, 0.14])
        return
    if case == 2:
        for arm, src, dst in (
            ("left", [0.44, 0.06], [0.30, 0.10]),
            ("left", [0.50, 0.06], [0.30, 0.18]),
            ("left", [0.44, 0.18], [0.26, 0.15]),
            ("left", [0.50, 0.18], [0.32, 0.15]),
        ):
            pick_place(arm, src, dst)
        return
    # Case 3: the full kitting list; each basket receives eight items.
    a_items = (
        ("right", [0.58, -0.30], [0.26, 0.10]),
        ("right", [0.58, -0.18], [0.30, 0.10]),
        ("right", [0.62, -0.06], [0.34, 0.10]),
        ("right", [0.68, -0.06], [0.34, 0.18]),
        ("left", [0.62, 0.06], [0.26, 0.18]),
        ("left", [0.68, 0.06], [0.30, 0.22]),
        ("left", [0.62, 0.18], [0.24, 0.22]),
        ("left", [0.68, 0.18], [0.32, 0.22]),
    )
    b_items = (
        ("right", [0.52, -0.30], [0.26, -0.10]),
        ("right", [0.52, -0.18], [0.30, -0.10]),
        ("right", [0.50, -0.06], [0.34, -0.10]),
        ("right", [0.56, -0.06], [0.34, -0.18]),
        ("left", [0.50, 0.06], [0.26, -0.18]),
        ("left", [0.56, 0.06], [0.30, -0.22]),
        ("left", [0.50, 0.18], [0.24, -0.22]),
        ("left", [0.56, 0.18], [0.32, -0.22]),
    )
    for arm, src, dst in a_items + b_items:
        pick_place(arm, src, dst)


def policy_d2(t: Tools, case: int) -> None:
    # Case 1 is a one-turn bulb; cases 2/3 require a fully tightened thread.
    # The arm cannot reach 2*pi in one wrist turn, so the policy releases,
    # unwinds and regrasps.  The simulator accumulates the bulb rotation across
    # grasps, matching the segmented-rotation task.
    t.move("right", [0.55, 0.0, 0.90], gripper=1.0)
    t.move("right", [0.55, 0.0, 0.84], gripper=1.0)
    release_cycles = 3 if case == 1 else 6
    for _ in range(release_cycles):
        t.grasp("right", 6)
        t.move("right", [0.55, 0.0, 0.84], yaw=2.2, gripper=0.0, max_steps=18)
        t.release("right", 5)
        t.move("right", [0.55, 0.0, 0.84], yaw=0.0, gripper=1.0, max_steps=18)
    t.grasp("right", 6)
    t.move("right", [0.55, 0.0, 0.84], yaw=2.2, gripper=0.0, max_steps=18)
    t.move("right", [0.55, 0.0, 0.95], gripper=0.0)
    t.move("right", [0.40, -0.30, 0.85], gripper=0.0)
    t.move("right", [0.40, -0.30, 0.80], gripper=1.0)
    t.move("right", [0.40, -0.30, 0.88], gripper=1.0)
    t.call("hold", {"steps": 20})


def policy_d3(t: Tools, case: int) -> None:
    if case in (1, 3):
        t.move("right", [0.55, 0.0, 0.90], gripper=1.0)
        t.move("right", [0.55, 0.0, 0.82], gripper=1.0)
        t.grasp("right", 6)
        t.move("right", [0.55, 0.0, 0.90], gripper=0.0)
        t.move("right", [0.55, 0.0, 0.96], gripper=0.0)
        t.move("right", [0.55, 0.0, 1.02], gripper=0.0)
        t.move("right", [0.30, -0.35, 0.92], gripper=0.0)
        t.move("right", [0.30, -0.35, 0.86], gripper=0.0)
        t.release("right", 6)
    if case in (2, 3):
        t.move("right", [0.72, -0.32, 0.90], gripper=1.0)
        t.move("right", [0.72, -0.32, 0.80], gripper=1.0)
        t.grasp("right", 6)
        t.move("right", [0.72, -0.32, 0.94], gripper=0.0)
        t.move("right", [0.55, 0.0, 1.02], pitch=0.9, gripper=0.0)
        t.release("right", 6)
        t.call("hold", {"steps": 20})


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=("D1", "D2", "D3"), required=True)
    parser.add_argument("--case", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--url", help="Use an already-running environment service")
    parser.add_argument("--port", type=int, default=18790)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    run_id = f"{args.task.lower()}c{args.case}_{int(time.time())}"
    output = (args.output or ROOT / ".work/quanta-runs" / run_id).resolve()
    output.mkdir(parents=True, exist_ok=True)
    server = None
    url = args.url
    if url is None:
        port = args.port
        service_dir = output / "environment"
        env = dict(os.environ, PYTHONPATH=str(HERE))
        server = subprocess.Popen([
            str(PY), "-B", "-m", "quanta_sim.server", "--task", args.task, "--case", str(args.case),
            "--run-id", run_id, "--output-dir", str(service_dir), "--port", str(port),
        ], cwd=str(ROOT), env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        url = f"http://127.0.0.1:{port}"
        wait_for(url)

    register_integration()
    from uni_robot_agent import Session, SessionConfig

    config = SessionConfig(integration="quanta_sim", env_url=url, no_sam3=True,
                           tool_return_mode="immediate",
                           output_dir=str(output / "session"))
    try:
        with Session(config) as session:
            tools = Tools(session)
            tools.capture()
            if args.task == "D1":
                policy_d1(tools, args.case)
            elif args.task == "D2":
                policy_d2(tools, args.case)
            else:
                policy_d3(tools, args.case)
            tools.capture()
            result = session.finish()
            print(json.dumps({
                "task": args.task, "case": args.case,
                "task_success": None if result is None else result.task_success,
                "session_dir": str(output / "session"),
                "tool_calls": len(tools.history),
            }, ensure_ascii=False, indent=2))
    finally:
        if server is not None:
            server.terminate()
            try:
                server.wait(timeout=10)
            except subprocess.TimeoutExpired:
                server.kill()


if __name__ == "__main__":
    main()
