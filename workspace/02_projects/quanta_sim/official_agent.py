"""Run one URA task through the official Quanta EX001 sync client."""
from __future__ import annotations

import argparse
import base64
import json
import os
import sys
import time
from contextlib import ExitStack
from pathlib import Path
from threading import Event, Thread
from types import SimpleNamespace

from harness_bridge import API_URL, ClampLimits, WallxLog, make_server
from official_control import OfficialControl, control_server
from official_observer import observation_environment
from official_state import measured_state
from planner_stream import CAMERAS, make_planner_app
from uni_robot_agent import Session, SessionConfig
from uni_robot_agent.config import AgentConfig
from uni_robot_agent.services.environment.client import EnvironmentClient
from uni_robot_agent.services.hosting import HttpServer
from uni_robot_agent.ui.web.runtime import LiveMonitor


def background(server):
    worker = Thread(target=server.serve_forever, daemon=True)
    worker.start()
    return worker


def _jpeg_bytes(value):
    if isinstance(value, (bytes, bytearray)):
        return bytes(value)
    if isinstance(value, str):
        return base64.b64decode(value.split(",", 1)[-1])
    return None


def motor_summary(observation):
    """Motor-side channels the client already sends with every observation."""
    extra = observation.get("extra_state") or {}
    motors = {}
    for index, side in enumerate(("left", "right"), start=1):
        entry = {}
        for name, key in (("current", "joints_cur"), ("deviation", "joints_dev"),
                          ("external_torque", "joints_torque_ext"),
                          ("gripper_velocity", "gripper_vel"),
                          ("end_effort_force", "end_effort_force"),
                          ("end_effort_torque", "end_effort_torque")):
            value = extra.get(f"follow{index}_{key}")
            if value is not None:
                entry[name] = value
        if entry:
            motors[side] = entry
    return motors


def publish_live(control, directory, stop):
    """Mirror the newest client observation for the local task console."""
    live = directory / "live"
    live.mkdir(parents=True, exist_ok=True)
    history = live / "history.jsonl"
    last = None
    while not stop.wait(0.4):
        observation, version, steps = control.latest()
        if observation is None or version == last:
            continue
        last = version
        summary = measured_state(observation)
        summary.update(state_version=version, native_steps=steps, image_bytes={},
                       frame_at=time.time(),
                       motors=motor_summary(observation),
                       extra_state_keys=sorted(observation.get("extra_state") or {}),
                       cameras_have_depth=any("depth" in str(key).lower()
                                              for key in (observation.get("images") or {})))
        for camera in CAMERAS:
            raw = _jpeg_bytes((observation.get("images") or {}).get(camera))
            if not raw:
                continue
            target = live / f"{camera}.jpg"
            temporary = live / f".{camera}.jpg"
            temporary.write_bytes(raw)
            os.replace(temporary, target)
            summary["image_bytes"][camera] = len(raw)
        arms = summary.get("arms") or {}
        sample = {"t": summary["frame_at"], "v": version,
                  "left": (arms.get("left") or {}).get("control_pose", {}).get("position"),
                  "right": (arms.get("right") or {}).get("control_pose", {}).get("position"),
                  "gripper": [(arms.get(side) or {}).get("gripper") for side in ("left", "right")],
                  "joints": {side: (arms.get(side) or {}).get("joints") for side in ("left", "right")},
                  "steps": steps}
        with history.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(sample, ensure_ascii=False,
                                    default=lambda value: value.tolist()) + "\n")
        (live / "state.json").write_text(
            json.dumps(summary, ensure_ascii=False, default=lambda value: value.tolist()),
            encoding="utf-8")


def run(args, credentials):
    if args.environment:
        env = EnvironmentClient(args.environment, timeout_s=5)
        try:
            info = env.connect()
            if info.integration != "quanta_real" or info.metadata.get("read_only") is not True:
                raise RuntimeError("Expected the quanta_real observation-only environment")
        finally:
            env.close()

    task = credentials["instruction"].strip()
    wallx_key = credentials["wallx"].strip()
    planner_key = (credentials.get("planner") or credentials.get("deepseek") or "").strip()
    if not task or not wallx_key or not planner_key:
        raise ValueError("Task, WALL-X key and planner key are required")
    provider = credentials.get("provider") or args.provider
    model = (credentials.get("model") or args.model or "").strip()
    if not model:
        raise ValueError("A planner model name is required")

    control = OfficialControl(gripper_cycle=args.gripper_cycle, preview_only=args.preview_only, idle_timeout=75)
    args.control_directory.mkdir(parents=True, exist_ok=True)
    stop_live = Event()
    Thread(target=publish_live, args=(control, args.control_directory, stop_live),
           name="live-frames", daemon=True).start()
    with control_server(control, 0, capture_log=WallxLog(args.control_directory / "captures")) as command_http:
        background(command_http)
        os.environ["QUANTA_OFFICIAL_CONTROL_URL"] = f"http://127.0.0.1:{command_http.server_port}"
        relay, _ = make_server(host="0.0.0.0", port=args.port, mode="passthrough",
                               api_url=API_URL, api_key=wallx_key, limits=ClampLimits(),
                               record_dir=None, max_chunks=None, inspect_path=args.client_path,
                               control=control, wallx_dir=args.control_directory / "wallx")
        with relay:
            background(relay)
            print("OFFICIAL_RELAY_READY", flush=True)
            monitor = None
            stack = ExitStack()
            try:
                deadline = time.monotonic() + args.client_timeout
                while not control.status()["observation_ready"]:
                    if time.monotonic() >= deadline:
                        raise TimeoutError("The official EX001 Client did not deliver an observation")
                    time.sleep(0.2)
                env_url = args.environment or stack.enter_context(observation_environment(
                    control, task, args.control_directory.name, args.control_directory / "environment"))
                planner = HttpServer(make_planner_app(control, key=planner_key, directory=args.control_directory,
                    mode=args.mode, vision=not args.gripper_cycle,
                    upstream=args.planner_base_url.rstrip("/") + "/responses"))
                planner.start_background()
                stack.callback(planner.stop)
                profile = "official"
                if args.gripper_cycle:
                    profile = "official_gripper_cycle"
                elif args.preview_only:
                    profile = "official_preview"
                config = SessionConfig(integration="quanta_real", env_url=env_url,
                    instruction=task, tool_profile=profile, no_sam3=True, skill_writing=args.skill_writing,
                    episode_timeout_s=480, tool_return_mode="immediate", output_dir=args.output,
                    agent=AgentConfig(model=model, api_key=planner_key,
                        provider_url=planner.url + "/v1", provider_profile="passthrough.responses",
                        context_policy=args.context_policy,
                        reasoning_effort=args.reasoning_effort, max_turns=args.max_turns,
                        model_parallel_tool_calls=False,
                        provider_timeout_s=45, provider_retries=0))
                with Session(config) as session:
                    monitor = LiveMonitor(SimpleNamespace(integration="quanta_real", model=model,
                        task=task, episode_timeout_s=480, monitor_host="0.0.0.0",
                        monitor_port=args.monitor_port), session.session_dir)
                    monitor.start()
                    monitor.attach(env_url)
                    (args.control_directory / "native_run.txt").write_text(str(session.session_dir), encoding="utf-8")
                    session.run_agent()
                    if args.gripper_cycle and not control.status()["gripper_cycle_complete"]:
                        raise RuntimeError("The measured gripper cycle did not complete")
                    if session.result is None or getattr(session.result, "error", None):
                        raise RuntimeError("Uni Robot Agent ended with an error")
                    print("OFFICIAL_AGENT_COMPLETED", flush=True)
            finally:
                stop_live.set()
                control.stop()
                # Let the remote client supervisor see the terminal status and perform STOP/CLOSE.
                time.sleep(3)
                relay.shutdown()
                command_http.shutdown()
                if monitor is not None:
                    monitor.close()
                stack.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--environment")
    parser.add_argument("--client-path", required=True)
    parser.add_argument("--port", type=int, default=8001)
    parser.add_argument("--monitor-port", type=int, default=8776)
    parser.add_argument("--client-timeout", type=float, default=90)
    execution = parser.add_mutually_exclusive_group()
    execution.add_argument("--gripper-cycle", action="store_true")
    execution.add_argument("--preview-only", action="store_true")
    parser.add_argument("--mode", choices=("test", "final"), default="final")
    parser.add_argument("--skill-writing", action="store_true")
    parser.add_argument("--reasoning-effort", default="low",
                        choices=("none", "minimal", "low", "medium", "high", "xhigh", "max"))
    parser.add_argument("--max-turns", type=int, default=32)
    parser.add_argument("--model", default="deepseek-flash")
    parser.add_argument("--provider", default="deepseek")
    parser.add_argument("--planner-base-url", default="https://api.deepseek.com/v1")
    parser.add_argument("--context-policy", choices=("identity", "sliding_window", "observation_window"), default="observation_window")
    parser.add_argument("--output", type=Path, default=Path("/tmp/quanta-official-agent"))
    parser.add_argument("--control-directory", type=Path)
    args = parser.parse_args()
    if args.control_directory is None:
        args.control_directory = args.output / args.client_path.lstrip("/")
    run(args, json.load(sys.stdin))


if __name__ == "__main__":
    main()
