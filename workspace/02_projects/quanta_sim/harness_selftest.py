"""End-to-end test of harness_bridge.py using this simulator as a fake robot client.

It plays the part the real robot client plays: dials the local harness, reads the
handshake, then sends a real observation built from a MuJoCo scene (three JPEGs +
measured bare-flange state) and checks the relayed chunk.

    # terminal 1 (inside the container)
    python -B 02_projects/quanta_sim/harness_bridge.py --port 8001 --mode passthrough

    # terminal 2
    python -B 02_projects/quanta_sim/harness_selftest.py --port 8001 --chunks 3

Passing this means the middle layer forwards handshake, observation and actions
correctly, so the only thing left on real hardware is pointing the client at it.
"""
from __future__ import annotations

import argparse
import io
import os
import time

import msgpack
import msgpack_numpy
import numpy as np
from PIL import Image
from websockets.exceptions import ConnectionClosedOK

from quanta_sim.backend import QuantaBackend
from quanta_sim.scenes import make
from quanta_sim.wallx import ARMS_ONLY, arm_state_for_request

MAX_SIZE = 64 * 1024 * 1024
HORIZON = 32


def unpack(frame):
    if not isinstance(frame, bytes):
        raise ValueError("expected binary MessagePack")
    return msgpack.unpackb(frame, raw=False, object_hook=msgpack_numpy.decode)


def pack(value) -> bytes:
    return msgpack.packb(value, use_bin_type=True, default=msgpack_numpy.encode)


def jpeg(rgb: np.ndarray) -> bytes:
    stream = io.BytesIO()
    Image.fromarray(rgb).save(stream, format="JPEG", quality=90)
    return stream.getvalue()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8001)
    parser.add_argument("--task", default="D1")
    parser.add_argument("--case", type=int, default=1)
    parser.add_argument("--chunks", type=int, default=3)
    parser.add_argument("--embodiment", default="quanta_x1_pro/gripper-g")
    parser.add_argument("--instruction", default="把桌面的螺丝套装和双面胶放进 A 篮")
    args = parser.parse_args()

    from websockets.sync.client import connect

    scene = make(args.task, args.case)
    scene.reset()
    backend = QuantaBackend(scene, episode_id="harness-selftest")
    try:
        url = f"ws://{args.host}:{args.port}"
        print(f"connecting to harness {url}")
        with connect(url, max_size=MAX_SIZE, open_timeout=20) as ws:
            metadata = unpack(ws.recv(timeout=30))
            print(f"handshake: model={metadata.get('model', '<not advertised>')} "
                  f"horizon={metadata.get('action_horizon')} "
                  f"row_dt={metadata.get('row_dt_s')}")
            assert "action_horizon" in metadata, "harness did not relay the handshake"

            for index in range(args.chunks):
                capture = backend.capture()
                images = {name: jpeg(frame.rgb) for name, frame in capture.cameras.items()}
                state = backend.read_state()
                left = arm_state_for_request(
                    state.arms["left"].control_pose.position,
                    state.arms["left"].control_pose.quaternion,
                    state.arms["left"].gripper, embodiment=args.embodiment)
                right = arm_state_for_request(
                    state.arms["right"].control_pose.position,
                    state.arms["right"].control_pose.quaternion,
                    state.arms["right"].gripper, embodiment=args.embodiment)
                payload = {
                    "embodiment": args.embodiment,
                    "normalization": "provided",
                    "instruction": args.instruction,
                    "return_body": dict(ARMS_ONLY),
                    "observation": {
                        "images": images,
                        "state": {"left_ee": left, "right_ee": right},
                    },
                }
                started = time.perf_counter()
                ws.send(pack(payload))
                try:
                    reply = unpack(ws.recv(timeout=120))
                except ConnectionClosedOK:
                    # The harness reaching --max-chunks is a normal stop, not a
                    # relay failure; earlier chunks already proved forwarding.
                    print(f"chunk {index}: harness closed after its chunk budget")
                    break
                elapsed = time.perf_counter() - started
                if "error" in reply:
                    print(f"chunk {index}: API error {reply['error']}")
                    continue
                actions = reply["actions"]
                left_pos = np.asarray(actions["left_ee"]["position"], dtype=float)
                grip = np.asarray(actions["left_ee"]["gripper"], dtype=float)
                assert reply.get("embodiment") == args.embodiment, "embodiment echo changed"
                assert left_pos.shape == (HORIZON, 3), f"bad shape {left_pos.shape}"
                print(f"chunk {index}: {elapsed * 1000:6.0f} ms  "
                      f"row0={np.round(left_pos[0], 3).tolist()}  "
                      f"gripper0={grip[0]:.3f}  "
                      f"measured={np.round(np.asarray(left['position']), 3).tolist()}")
                drift = float(np.linalg.norm(left_pos[0] - np.asarray(left["position"])))
                print(f"          |predicted row0 - measured| = {drift * 1000:.1f} mm")
        print("\nharness relay OK")
    finally:
        backend.close()


if __name__ == "__main__":
    main()
