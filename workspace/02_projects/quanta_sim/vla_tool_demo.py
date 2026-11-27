"""Exercise the vla_act tool through a real URA Session (no LLM).

Proves the path the planner uses: Session -> tool -> WALL-X inference ->
environment execution. Run inside the container with WALLX_API_KEY set:

    python -B 02_projects/quanta_sim/vla_tool_demo.py --task D1 --case 1
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
PY = ROOT / ".work/quanta-sim-env/bin/python"

sys.path.insert(0, str(HERE / "ura_integration"))
import quanta_bridge  # noqa: E402
from uni_robot_agent.integrations import _INTEGRATION_REGISTRY  # noqa: E402

_INTEGRATION_REGISTRY["quanta_sim"] = quanta_bridge


def wait_for(url: str, timeout: float = 90.0) -> None:
    import urllib.request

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
    raise RuntimeError(f"environment service did not start: {last}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=("D1", "D2", "D3"), default="D1")
    parser.add_argument("--case", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--frames", type=int, default=4)
    parser.add_argument("--continuous", action="store_true",
                        help="Chain chunks with RTC instead of stopping after one")
    parser.add_argument("--chunks", type=int, default=2)
    parser.add_argument("--port", type=int, default=18866)
    args = parser.parse_args()

    if not os.environ.get("WALLX_API_KEY"):
        raise SystemExit("WALLX_API_KEY is not set")

    run_id = f"vla_tool_{args.task.lower()}c{args.case}_{int(time.time())}"
    out = ROOT / ".work/quanta-runs" / run_id
    out.mkdir(parents=True, exist_ok=True)

    env = dict(os.environ, PYTHONPATH=str(HERE))
    server = subprocess.Popen([
        str(PY), "-B", "-m", "quanta_sim.server", "--task", args.task,
        "--case", str(args.case), "--run-id", run_id,
        "--output-dir", str(out / "environment"), "--port", str(args.port),
    ], cwd=str(ROOT), env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    try:
        wait_for(f"http://127.0.0.1:{args.port}")
        from uni_robot_agent import Session, SessionConfig

        config = SessionConfig(integration="quanta_sim", env_url=f"http://127.0.0.1:{args.port}",
                               no_sam3=True, tool_return_mode="immediate",
                               output_dir=str(out / "session"))
        with Session(config) as session:
            listed = session.tools.list()
            names = sorted(listed) if isinstance(listed, dict) else [getattr(t, "name", t) for t in listed]
            print("TOOLS", json.dumps(names))
            result = session.tools.call("vla_act", {
                "instruction": "move the right arm slightly above the tape roll",
                "frames": args.frames,
                "continuous": args.continuous,
                "chunks": args.chunks})
            print("VLA_ACT success=", result.success, "error=", result.error)
            print("EXTRA", json.dumps(result.extra, ensure_ascii=False, default=str)[:900])
            outcome = session.finish()
            print("FINISH", None if outcome is None else outcome.task_success)
    finally:
        server.terminate()
        try:
            server.wait(timeout=10)
        except subprocess.TimeoutExpired:
            server.kill()


if __name__ == "__main__":
    main()
