"""Run a scripted quanta_sim episode inside uni-robot-agent's own Web monitor.

This is the "URA native dashboard" path: LiveMonitor mirrors the environment
snapshots and the session trajectory into the upstream dashboard at
http://127.0.0.1:8765.  The policy is deterministic (the real Session/ToolClient
is still used); for an LLM planner use run_quanta.py with --monitor.
"""
from __future__ import annotations

import argparse
import atexit
import os
import socket
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
PY = ROOT / ".work/quanta-sim-env/bin/python"

sys.path.insert(0, str(HERE / "ura_integration"))
import quanta_bridge  # noqa: E402
from uni_robot_agent.integrations import _INTEGRATION_REGISTRY  # noqa: E402

_INTEGRATION_REGISTRY["quanta_sim"] = quanta_bridge
import demo  # noqa: E402


def free_port(start: int) -> int:
    for port in range(start, start + 40):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            if sock.connect_ex(("127.0.0.1", port)) != 0:
                return port
    raise RuntimeError("no free port")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=("D1", "D2", "D3"), default="D1")
    parser.add_argument("--case", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--monitor-port", type=int, default=8770)
    parser.add_argument("--monitor-host", default="127.0.0.1")
    parser.add_argument("--env-port", type=int, default=18820)
    parser.add_argument("--hold", type=float, default=20.0,
                        help="Keep the live dashboard open this many seconds after finish")
    parser.add_argument("--keep-open", action="store_true",
                        help="Keep the dashboard open until Ctrl+C (overrides --hold)")
    args = parser.parse_args()

    run_root = ROOT / ".work/quanta-monitor" / f"{args.task.lower()}c{args.case}_{int(time.time())}"
    run_root.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, PYTHONPATH=str(HERE))
    env_port = free_port(args.env_port)
    server = subprocess.Popen([
        str(PY), "-B", "-m", "quanta_sim.server", "--task", args.task,
        "--case", str(args.case), "--run-id", f"monitor_{args.task}_{args.case}",
        "--output-dir", str(run_root / "environment"), "--port", str(env_port),
    ], cwd=str(ROOT), env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    atexit.register(lambda: server.terminate() if server.poll() is None else None)
    demo.wait_for(f"http://127.0.0.1:{env_port}")

    from uni_robot_agent import Session, SessionConfig
    from uni_robot_agent.ui.web.runtime import LiveMonitor

    session = Session(SessionConfig(
        integration="quanta_sim", env_url=f"http://127.0.0.1:{env_port}",
        no_sam3=True, tool_return_mode="immediate",
        output_dir=str(run_root / "session"),
    ))
    session.start()
    monitor_args = SimpleNamespace(
        integration="quanta_sim", model="quanta-scripted",
        task=f"{args.task} Case {args.case}", episode_timeout_s=0,
        monitor_host=args.monitor_host, monitor_port=args.monitor_port,
    )
    monitor = LiveMonitor(monitor_args, session.session_dir)
    monitor.start()
    monitor.attach(f"http://127.0.0.1:{env_port}")
    try:
        tools = demo.Tools(session)
        tools.capture()
        if args.task == "D1":
            demo.policy_d1(tools, args.case)
        elif args.task == "D2":
            demo.policy_d2(tools, args.case)
        else:
            demo.policy_d3(tools, args.case)
        tools.capture()
        result = session.finish()
        print("MONITOR_RESULT", None if result is None else result.task_success)
        print("MONITOR_URL", monitor.server.url)
        print("RUN_DIR", session.session_dir)
        try:
            import urllib.request
            with urllib.request.urlopen(monitor.server.url + "/api/runs", timeout=5) as response:
                (session.session_dir / "monitor_runs.json").write_bytes(response.read())
        except Exception:
            pass
        if args.keep_open:
            print("DASHBOARD OPEN; Ctrl+C to exit", flush=True)
            while True:
                time.sleep(1)
        elif args.hold > 0:
            print(f"HOLD {args.hold}s (Ctrl+C to exit early)", flush=True)
            time.sleep(args.hold)
    finally:
        monitor.close()
        session.close()
        server.terminate()
        try:
            server.wait(timeout=8)
        except subprocess.TimeoutExpired:
            server.kill()


if __name__ == "__main__":
    main()
