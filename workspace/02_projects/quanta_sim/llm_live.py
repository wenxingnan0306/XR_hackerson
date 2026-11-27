"""Start one LLM (DeepSeek) planning episode with the URA live dashboard.

This is the "LLM mode" companion to ``gui.py``: it owns its own environment
service so it never fights the control panel for one episode, and it opens the
upstream ``uni-robot-agent`` live console (default http://127.0.0.1:8770) that
shows the planner's reasoning, tool calls, three camera views and the score.

Run inside the container:

    python -B 02_projects/quanta_sim/llm_live.py --task D1 --case 1 --max-turns 12

Keys come from ``QUANTA_KEYS_FILE`` (default /workspace/keys/quanta_keys.env,
written by ``keys_ui.py``); the file is never printed.
"""
from __future__ import annotations

import argparse
import os
import shlex
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
PY = ROOT / ".work/quanta-sim-env/bin/python"
CLI = ROOT / ".work/quanta-sim-env/bin/uni-robot-agent"
RUNS = ROOT / ".work/quanta-runs"
DEFAULT_KEYS = Path(os.environ.get("QUANTA_KEYS_FILE", ROOT / "keys/quanta_keys.env"))


def read_keys(path: Path) -> dict[str, str]:
    values: dict[str, str] = {}
    if not path.is_file():
        return values
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line.startswith("export "):
            continue
        try:
            key, value = line[len("export "):].split("=", 1)
            values[key] = shlex.split(value)[0] if value else ""
        except (ValueError, IndexError):
            continue
    return values


def free_port(start: int) -> int:
    for port in range(start, start + 60):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            if sock.connect_ex(("127.0.0.1", port)) != 0:
                return port
    raise RuntimeError("no free local port")


def wait_for(url: str, timeout: float = 90.0) -> None:
    deadline = time.time() + timeout
    last: Exception | None = None
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(url + "/info", timeout=2) as response:
                if response.status == 200:
                    return
        except Exception as error:  # noqa: BLE001
            last = error
            time.sleep(0.5)
    raise RuntimeError(f"environment service did not start: {last}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=("D1", "D2", "D3"), default="D1")
    parser.add_argument("--case", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--max-turns", type=int, default=12)
    parser.add_argument("--monitor-port", type=int, default=8770)
    parser.add_argument("--monitor-host", default="0.0.0.0")
    parser.add_argument("--env-port", type=int, default=0, help="0 = pick a free port")
    parser.add_argument("--reasoning-effort", default="low")
    parser.add_argument("--instruction", default=None,
                        help="Override the environment task text shown to the planner")
    parser.add_argument("--try-seconds", type=float, default=900.0,
                        help="How long to keep the dashboard open after the run")
    parser.add_argument("--keys", type=Path, default=DEFAULT_KEYS)
    args = parser.parse_args()

    keys = read_keys(args.keys)
    if not keys.get("LLM_API_KEY"):
        raise SystemExit(f"no LLM_API_KEY in {args.keys}; run keys_ui.py or set_keys.py first")
    model = keys.get("LLM_MODEL") or "deepseek-flash"
    base_url = keys.get("LLM_BASE_URL") or "https://api.deepseek.com/v1"

    run_id = f"llm_{args.task.lower()}c{args.case}_{int(time.time())}"
    out = RUNS / run_id
    out.mkdir(parents=True, exist_ok=True)
    env_port = args.env_port or free_port(18830)

    env = dict(os.environ)
    env.update({
        "PYTHONPATH": str(HERE),
        "MUJOCO_GL": env.get("MUJOCO_GL", "osmesa"),
        "PYTHONDONTWRITEBYTECODE": "1",
        "UNI_ROBOT_AGENT_API_KEY": keys["LLM_API_KEY"],
        "UNI_ROBOT_AGENT_SKILLS_DIR": str(HERE / "skills"),
    })
    # The vla_act tool reads the WALL-X credential from this variable; without it
    # the planner can still call the tool but every call fails at construction.
    if keys.get("VLA_API_KEY"):
        env["WALLX_API_KEY"] = keys["VLA_API_KEY"]
    if keys.get("VLA_ENDPOINT"):
        env["WALLX_ENDPOINT"] = keys["VLA_ENDPOINT"]
    print(f"[llm] vla_act credential: {'set' if env.get('WALLX_API_KEY') else 'MISSING'}",
          flush=True)

    # The run console is served by the CLI subprocess, so the localized copy is
    # selected through QUANTA_CONSOLE_STATIC, which the venv's sitecustomize
    # hook applies in every process.  The pinned upstream tree stays untouched.
    try:
        sys.path.insert(0, str(HERE / "ura_integration"))
        import zh_console
        import uni_robot_agent.ui.web.server as console_server

        static_dir = zh_console.build_localized_copy(
            Path(console_server.STATIC), out / "console",
            HERE / "ui_overlay" / "zh.js",
            HERE / "ui_overlay" / "zh-readability.css")
        env["QUANTA_CONSOLE_STATIC"] = str(static_dir)
        print(f"[llm] console localized to Chinese -> {static_dir}", flush=True)
    except Exception as error:  # noqa: BLE001
        print(f"[llm] console localization skipped: {type(error).__name__}: {error}", flush=True)

    print(f"[llm] environment service on :{env_port}", flush=True)
    server_log = open(out / "env.log", "wb")
    server = subprocess.Popen([
        str(PY), "-B", "-m", "quanta_sim.server", "--task", args.task,
        "--case", str(args.case), "--run-id", run_id,
        "--output-dir", str(out / "env"), "--port", str(env_port),
    ], cwd=str(ROOT), env=env, stdout=server_log, stderr=subprocess.STDOUT)
    try:
        wait_for(f"http://127.0.0.1:{env_port}")
        print(f"[llm] planner={model} provider={base_url}", flush=True)
        print(f"[llm] dashboard http://127.0.0.1:{args.monitor_port}", flush=True)
        command = [
            str(CLI), "run", "--integration", "quanta_sim",
            "--env-url", f"http://127.0.0.1:{env_port}",
            "--agent", "codex", "--model", model,
            "--provider-url", base_url,
            "--provider-profile", "passthrough.responses",
            "--reasoning-effort", args.reasoning_effort,
            "--max-turns", str(args.max_turns),
            "--tool-return-mode", "immediate",
            "--no-sam3", "--task", args.task,
            "--episode-timeout-s", "0",
            "--monitor", "--monitor-host", args.monitor_host,
            "--monitor-port", str(args.monitor_port),
            "--output-dir", str(out / "run"),
        ]
        if args.instruction:
            command += ["--instruction", args.instruction]
        planner_log = open(out / "planner.log", "wb")
        result = subprocess.run(command, cwd=str(ROOT), env=env,
                                stdout=planner_log, stderr=subprocess.STDOUT)
        print(f"[llm] planner exited with {result.returncode}", flush=True)
        print(f"[llm] artifacts {out}", flush=True)
        outcome = sorted((out / "run").rglob("result.json"))
        if outcome:
            print(f"[llm] result {outcome[0]}", flush=True)
        if args.try_seconds > 0:
            print(f"[llm] dashboard stays open {args.try_seconds:.0f}s; Ctrl+C to exit", flush=True)
            time.sleep(args.try_seconds)
    finally:
        server.terminate()
        try:
            server.wait(timeout=10)
        except subprocess.TimeoutExpired:
            server.kill()


if __name__ == "__main__":
    main()
