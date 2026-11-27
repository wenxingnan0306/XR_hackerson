"""Rehearse the official EX001 agent loop without hardware.

This plays the robot client's part: it connects to the same relay the EX001
Client would use, sends one fabricated observation at a time (three JPEG views
and measured arm state), and waits for the relayed action chunk.  The agent,
environment, planner proxy and control channel are the real ones, so a passing
run proves everything except the SSH hop and the vendor client.

    DEEPSEEK_API_KEY=... WALLX_API_KEY=... python -B 02_projects/quanta_sim/official_rehearsal.py

It intentionally never reports task success: there is no physical robot and no
official grader here.
"""
from __future__ import annotations

import argparse
import io
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import httpx
import msgpack
import msgpack_numpy
import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
HORIZON = 32


def pack(value) -> bytes:
    return msgpack.packb(value, use_bin_type=True, default=msgpack_numpy.encode)


def unpack(frame):
    return msgpack.unpackb(frame, raw=False, object_hook=msgpack_numpy.decode)


def jpeg(width, height, colour, label):
    image = Image.new("RGB", (width, height), colour)
    draw = ImageDraw.Draw(image)
    draw.rectangle([width // 3, height // 3, width * 2 // 3, height * 2 // 3],
                   outline=(255, 255, 255), width=4)
    draw.text((12, 12), label, fill=(255, 255, 255))
    stream = io.BytesIO()
    image.save(stream, format="JPEG", quality=88)
    return stream.getvalue()


def observation():
    arms = {
        "left_ee": {"position": [0.30, 0.05, 0.42], "rotation_rpy": [0.0, 1.2, 0.0],
                    "gripper": 0.0},
        "right_ee": {"position": [-0.30, 0.05, 0.42], "rotation_rpy": [0.0, 1.2, 0.0],
                     "gripper": 0.0},
    }
    images = {"front": jpeg(1280, 720, (24, 84, 140), "front"),
              "left_wrist": jpeg(640, 480, (60, 60, 60), "left wrist"),
              "right_wrist": jpeg(640, 480, (90, 90, 90), "right wrist")}
    return {
        "embodiment": "quanta_x1_pro/gripper-g",
        "normalization": "provided",
        "instruction": "Await the Uni Robot Agent action",
        "return_body": {"car_pose": False, "head_pose": False, "lift": False},
        "observation": {"images": images, "state": arms,
                        "extra_state": {"follow1_joints": [0.0] * 6,
                                        "follow2_joints": [0.0] * 6}},
    }


def wait_for_relay(url, deadline):
    health = url.replace("ws://", "http://", 1).rstrip("/") + "/healthz"
    while time.monotonic() < deadline:
        try:
            if httpx.get(health, timeout=1, trust_env=False).status_code == 200:
                return True
        except httpx.HTTPError:
            pass
        time.sleep(0.25)
    return False


def serve_client(url, stop, delivered, deadline):
    from websockets.exceptions import ConnectionClosed
    from websockets.sync.client import connect

    with connect(url, open_timeout=30, max_size=64 * 1024 * 1024,
                 proxy=None, ping_interval=None) as ws:
        handshake = unpack(ws.recv(timeout=60))
        print(f"[rehearsal] handshake model={handshake.get('model')} "
              f"horizon={handshake.get('action_horizon')}", flush=True)
        while not stop.is_set() and time.monotonic() < deadline:
            ws.send(pack(observation()))
            delivered["sent"] += 1
            try:
                reply = unpack(ws.recv(timeout=180))
            except ConnectionClosed:
                print("[rehearsal] relay closed the session", flush=True)
                return
            if "error" in reply:
                print(f"[rehearsal] relay error: {reply['error']}", flush=True)
                continue
            actions = reply.get("actions") or {}
            left = np.asarray(actions.get("left_ee", {}).get("position", []), dtype=float)
            grip = np.asarray(actions.get("left_ee", {}).get("gripper", []), dtype=float)
            moved = left.shape == (HORIZON, 3) and float(
                np.linalg.norm(left[-1] - np.asarray([0.30, 0.05, 0.42]))) > 1e-6
            print(f"[rehearsal] action chunk rows={left.shape[0] if left.ndim else 0} "
                  f"gripper0={grip[0] if grip.size else 'n/a'} motion={moved}", flush=True)
            delivered["actions"] += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8012)
    parser.add_argument("--output", type=Path, default=Path("/tmp/quanta-rehearsal/runs"))
    parser.add_argument("--control-directory", type=Path,
                        default=Path("/tmp/quanta-rehearsal/control"))
    parser.add_argument("--instruction", default=(
        "Describe the front view in one short sentence, report both gripper openings, "
        "then finish. Do not move either arm."))
    parser.add_argument("--mode", choices=("test", "final"), default="final")
    parser.add_argument("--agent-timeout", type=float, default=420)
    parser.add_argument("--deepseek-key", default=os.environ.get("DEEPSEEK_API_KEY", ""))
    parser.add_argument("--wallx-key", default=os.environ.get("WALLX_API_KEY", ""))
    args = parser.parse_args()
    if not args.deepseek_key or not args.wallx_key:
        raise SystemExit("DEEPSEEK_API_KEY and WALLX_API_KEY are required")

    args.output.mkdir(parents=True, exist_ok=True)
    args.control_directory.mkdir(parents=True, exist_ok=True)
    command = [sys.executable, "-B", str(HERE / "official_agent.py"),
               "--client-path", "/agent-rehearsal", "--port", str(args.port),
               "--monitor-port", "0", "--output", str(args.output),
               "--control-directory", str(args.control_directory), "--mode", args.mode]
    agent = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True, encoding="utf-8")
    agent.stdin.write(json.dumps({"instruction": args.instruction,
                                  "wallx": args.wallx_key,
                                  "deepseek": args.deepseek_key}, ensure_ascii=False))
    agent.stdin.close()

    def pump():
        for line in agent.stdout:
            print("[agent] " + line.rstrip(), flush=True)

    reader = threading.Thread(target=pump, daemon=True)
    reader.start()
    stop = threading.Event()
    delivered = {"sent": 0, "actions": 0}
    deadline = time.monotonic() + args.agent_timeout
    base = f"ws://127.0.0.1:{args.port}"
    if not wait_for_relay(base, deadline):
        print("[rehearsal] relay never became healthy", flush=True)
        agent.kill()
        return 2
    print("[rehearsal] relay ready; connecting fabricated client", flush=True)
    try:
        serve_client(base + "/agent-rehearsal", stop, delivered, deadline)
    except Exception as error:
        print(f"[rehearsal] client stopped: {type(error).__name__}: {error}", flush=True)
    finally:
        stop.set()
    try:
        code = agent.wait(timeout=max(5, deadline - time.monotonic()))
    except subprocess.TimeoutExpired:
        print("[rehearsal] agent timed out", flush=True)
        agent.terminate()
        code = agent.wait(timeout=20)
    print(f"[rehearsal] observations={delivered['sent']} chunks={delivered['actions']} "
          f"agent_exit={code}", flush=True)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
