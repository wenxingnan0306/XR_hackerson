"""Serve the URA run console in Chinese, without patching upstream.

Usage inside the container:

    python -B 02_projects/quanta_sim/zh_console_server.py \
        --run-dir .work/quanta-runs/<session_dir> --host 0.0.0.0 --port 8770

The console assets are copied to a scratch directory, localized there, and the
upstream server module is pointed at the copy.  The pinned ``uni-robot-agent``
checkout is never edited, so re-installing the package restores the original.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OVERLAY = HERE / "ui_overlay" / "zh.js"
WORK = ROOT / ".work" / "console-zh"
sys.path.insert(0, str(HERE / "ura_integration"))

import zh_console  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, nargs="+", action="extend", required=True,
                        help="Recorded run directories to browse (read-only)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8770)
    args = parser.parse_args()

    import uni_robot_agent.ui.web.server as console_server
    from uni_robot_agent.ui.web.runtime import serve_directories

    static_dir = zh_console.build_localized_copy(
        Path(console_server.STATIC), WORK, OVERLAY)
    zh_console.point_server_at(static_dir)
    print(f"Console localized: {static_dir} (upstream untouched)", flush=True)

    serve_directories(args)


if __name__ == "__main__":
    main()
