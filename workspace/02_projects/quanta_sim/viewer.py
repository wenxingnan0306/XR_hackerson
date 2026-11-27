"""Open a MuJoCo window for one D1/D2/D3 rehearsal scene.

This viewer is for inspection and manual camera checks.  Use demo.py or the
uni-robot-agent CLI for tool-driven experiments.
"""
from __future__ import annotations

import argparse
import time

import mujoco
import mujoco.viewer

from quanta_sim.scenes import make


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=("D1", "D2", "D3"), default="D1")
    parser.add_argument("--case", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--seconds", type=float, default=None,
                        help="Close automatically after this many seconds")
    args = parser.parse_args()
    scene = make(args.task, args.case)
    scene.reset()
    viewer = mujoco.viewer.launch_passive(scene.model, scene.data)
    viewer.opt.geomgroup[3] = 0
    viewer.cam.lookat[:] = [0.52, 0.0, 0.80]
    viewer.cam.distance = 1.35
    viewer.cam.azimuth = 135.0
    viewer.cam.elevation = -25.0
    started = time.time()
    try:
        while viewer.is_running():
            mujoco.mj_step(scene.model, scene.data)
            viewer.sync()
            if args.seconds is not None and time.time() - started >= args.seconds:
                break
            time.sleep(scene.model.opt.timestep)
    finally:
        viewer.close()


if __name__ == "__main__":
    main()
