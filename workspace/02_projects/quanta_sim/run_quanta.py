"""Launch the upstream uni-robot-agent CLI with the local quanta_sim integration.

Start the environment service first (or use demo.py, which owns both sides):

  .work/quanta-sim-env/bin/python -B -m quanta_sim.server \
      --task D1 --case 1 --run-id d1 --output-dir .work/quanta-runs/d1_env --port 18790

Then run the real agent CLI:

  .work/quanta-sim-env/bin/python -B 02_projects/quanta_sim/run_quanta.py run \
      --integration quanta_sim --env-url http://127.0.0.1:18790 \
      --agent codex --model YOUR_MODEL --no-sam3 --monitor \
      --output-dir .work/quanta-runs/d1_agent

The wrapper only registers the integration entry point; all planning, tools,
execution, artifacts and dashboard code is the pinned upstream checkout.
"""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def register() -> None:
    sys.path.insert(0, str(HERE / "ura_integration"))
    import quanta_bridge
    from uni_robot_agent.integrations import _INTEGRATION_REGISTRY

    _INTEGRATION_REGISTRY["quanta_sim"] = quanta_bridge


def main() -> None:
    register()
    argv = list(sys.argv[1:])
    if argv and argv[0] in {"run", "tui"} and "--episode-timeout-s" not in argv:
        # Avoid the CLI's timeout supervisor: it would re-exec in a child process
        # that does not have this wrapper's in-memory integration registration.
        argv.extend(["--episode-timeout-s", "0"])
    from uni_robot_agent.cli import main as cli_main

    cli_main(argv)


if __name__ == "__main__":
    main()
