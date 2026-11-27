"""One WALL-X request against a local rehearsal scene, then optional execution.

The API key is read from WALLX_API_KEY and never printed.  The request uses
JPEG frames and the G-jaw tool point; returned G-jaw TCP poses are converted to
the H-jaw TCP used by the local MuJoCo model before execution.  This is an
interface smoke test, not a claim that the cloud model was trained on these
synthetic images.
"""
from __future__ import annotations

import argparse
import io
import json
import time
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from quanta_sim.backend import QuantaBackend
from quanta_sim.scenes import make
from quanta_sim.wallx import (
    FRAME_DT, WallxClient, api_to_tcp, arm_state_for_request, gripper_max,
    validate_chunk,
)
from uni_robot_agent.services.environment.contracts import ArmCommand, Pose, PoseCommand


def jpeg(rgb: np.ndarray) -> bytes:
    stream = io.BytesIO()
    Image.fromarray(rgb).save(stream, format="JPEG", quality=90)
    return stream.getvalue()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=("D1", "D2", "D3"), default="D1")
    parser.add_argument("--case", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--frames", type=int, default=8, help="Execute only this prefix of the 32-frame chunk")
    parser.add_argument("--dry-run", action="store_true", help="Request only; do not execute actions")
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()

    scene = make(args.task, args.case)
    scene.reset()
    backend = QuantaBackend(scene, episode_id="wallx-smoke")
    capture = backend.capture()
    images = {name: jpeg(frame.rgb) for name, frame in capture.cameras.items()}
    state = backend.read_state()
    left = arm_state_for_request(state.arms["left"].control_pose.position,
                                 state.arms["left"].control_pose.quaternion,
                                 state.arms["left"].gripper)
    right = arm_state_for_request(state.arms["right"].control_pose.position,
                                  state.arms["right"].control_pose.quaternion,
                                  state.arms["right"].gripper)

    client = WallxClient()
    try:
        metadata = client.connect()
        summary = {
            "model": metadata.get("model", "<not advertised>"),
            "model_version": metadata.get("model_version", "<not advertised>"),
            "env": metadata.get("env"),
            "action_horizon": metadata.get("action_horizon"),
            "row_dt_s": metadata.get("row_dt_s"),
            "trained_max_inference_delay": metadata.get("trained_max_inference_delay"),
        }
        print("WALLX_METADATA", json.dumps(summary, ensure_ascii=False, default=str))
        started = time.perf_counter()
        reply = client.infer(scene.instruction, images, left, right)
        elapsed = time.perf_counter() - started
        chunk = validate_chunk(reply)
        reply_summary = {
            "elapsed_s": round(elapsed, 3),
            "embodiment": reply.embodiment,
            "horizon": int(chunk["left_ee"]["position"].shape[0]),
            "left_first_position": chunk["left_ee"]["position"][0].round(5).tolist(),
            "left_first_gripper": round(float(chunk["left_ee"]["gripper"][0]), 4),
            "right_first_position": chunk["right_ee"]["position"][0].round(5).tolist(),
            "server_timing": reply.raw.get("server_timing"),
        }
        print("WALLX_REPLY", json.dumps(reply_summary, ensure_ascii=False))
        record = {"metadata": summary, "reply": reply_summary, "task": args.task,
                  "case": args.case, "dry_run": bool(args.dry_run)}
        if args.dry_run:
            return
        executed = 0
        for index in range(min(args.frames, chunk["left_ee"]["position"].shape[0])):
            commands = {}
            for side, key in (("left", "left_ee"), ("right", "right_ee")):
                position = chunk[key]["position"][index]
                rpy = chunk[key]["rotation_rpy"][index]
                # API poses are bare-flange; the simulator commands its TCP site.
                tcp = api_to_tcp(position, rpy)
                rotation = Rotation.from_euler("xyz", rpy)
                commands[side] = ArmCommand(
                    pose=Pose(position=tuple(float(x) for x in tcp),
                              quaternion=tuple(float(x) for x in np.roll(rotation.as_quat(), 1))),
                    gripper=float(np.clip(chunk[key]["gripper"][index] / gripper_max(client.embodiment),
                                          0.0, 1.0)),
                )
            try:
                backend.step_pose(PoseCommand(arms=commands))
                executed += 1
            except Exception as error:  # noqa: BLE001
                print("WALLX_EXECUTION_STOP", index, type(error).__name__, str(error)[:200])
                break
        execution = {"frames": executed, "score": scene.score()}
        record["execution"] = execution
        print("WALLX_EXECUTION", json.dumps(execution, ensure_ascii=False, default=str))
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(record, ensure_ascii=False, indent=2, default=str) + "\n",
                                   encoding="utf-8")
    finally:
        client.close()
        backend.close()


if __name__ == "__main__":
    main()
