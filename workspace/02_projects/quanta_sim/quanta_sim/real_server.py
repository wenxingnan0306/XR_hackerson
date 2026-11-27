"""Serve a real Quanta X1 Pro episode over the URA environment protocol.

    python -B -m quanta_sim.real_server \
        --config 02_projects/quanta_sim/real_robot.json \
        --run-id real_d1 --output-dir .work/quanta-runs/real_env --port 18840

The default episode reads state and cameras through the official ``x2robot``
SDK. The live view at ``/live`` shows the three physical cameras.
The optional ``--connect`` flag explicitly takes over in SDK work mode.
"""
from __future__ import annotations

import argparse
from pathlib import Path

from .real_backend import backend_from_config
from .server import serve_live

CAMERA_PAGE = """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>量子一号 Pro · 实机相机</title>
<style>
  body { margin: 1rem; font: 16px system-ui, sans-serif; color: #e5e8ef; background: #12151d; }
  main { display: grid; gap: 1rem; grid-template-columns: repeat(2, minmax(0, 1fr)); }
  figure { margin: 0; } figure:first-child { grid-column: 1 / -1; }
  img { display: block; max-height: 65vh; width: 100%; object-fit: contain; background: #090b0f; }
  figcaption { margin-bottom: .35rem; }
</style></head><body><h1>量子一号 Pro · 实机相机</h1><main>
  <figure><figcaption>主视角</figcaption><img src="/live.mjpg?camera=front&amp;fps=4" alt="主视角"></figure>
  <figure><figcaption>左腕</figcaption><img src="/live.mjpg?camera=left_wrist&amp;fps=4" alt="左腕"></figure>
  <figure><figcaption>右腕</figcaption><img src="/live.mjpg?camera=right_wrist&amp;fps=4" alt="右腕"></figure>
</main></body></html>"""


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", type=Path,
                   default=Path(__file__).resolve().parents[1] / "real_robot.json")
    p.add_argument("--run-id", required=True)
    p.add_argument("--output-dir", type=Path, required=True)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=18840)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--server", help="Robot SDK address, HOST:PORT")
    p.add_argument("--instruction", default="Inspect the real robot")
    p.add_argument("--connect", action="store_true",
                   help="Explicitly take over in SDK mode. Default: observe only.")
    return p


def prepare(args):
    backend = backend_from_config(args.config, episode_id=args.run_id,
                                  server=args.server, read_only=not args.connect,
                                  instruction=args.instruction)
    backend.connect()
    return backend


def main() -> None:
    args = parser().parse_args()
    serve_live(lambda: prepare(args), args, "quanta_real", real_camera_page=CAMERA_PAGE,
               read_only=not args.connect)


if __name__ == "__main__":
    main()
