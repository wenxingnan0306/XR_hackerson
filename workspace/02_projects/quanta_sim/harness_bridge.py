"""Harness middle layer: robot client <-> this process <-> WALL-X API.

The official Wall-X tutorial (section 5, "使用示例") documents that the robot
client's ``--model-address`` can point at *our* WebSocket server instead of the
cloud endpoint.  The client then sends each real observation here and executes
whatever actions it receives back.  That makes this process the place where an
agent, extra checks and action post-processing belong — no SDK control loop and
no fighting the client for the robot.

Protocol (binary MessagePack, both sides):

* on connect, we dial the WALL-X API, read its **metadata** frame, and forward it
  to the client unchanged (the client expects a handshake first);
* loop: client sends an observation request -> we optionally rewrite the
  ``instruction`` and/or clamp the action reply -> API predicts -> we validate and
  return ``{"embodiment": ..., "actions": ...}``;
* errors: an API ``error`` reply is forwarded as-is; a transport failure closes
  the client with 1011 so it stops inference instead of acting on stale data.

Modes
-----
``passthrough``
    Byte-for-byte forwarding. Use it first: if the robot behaves exactly as it
    does when talking to the API directly, the middle layer is transparent.

``clamp``
    Forwards, then bounds the predicted chunk: workspace box, per-frame jump and
    gripper range. The guide explicitly allows adjusting WALL-X actions in the
    harness ("可以在 harness 中对模型输出的动作做调整").

``subgoal``
    Rewrites ``instruction`` per chunk from a small planner, so the model sees a
    sub-task instead of the whole instruction. Also documented as supported
    ("需要分阶段执行任务时，可在这一步将 instruction 改成当前子目标").

Run on the laptop/PC that the robot can reach (not on the robot):

    export WALLX_API_KEY=...
    python -B 02_projects/quanta_sim/harness_bridge.py --host 0.0.0.0 --port 8001 \
        --mode passthrough --record ./runs/real

then on the robot, point the client at this machine:

    --model-address ws://<laptop-ip>:8001
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import io
import json
import os
import time
from dataclasses import dataclass, field
from http import HTTPStatus
from pathlib import Path
from threading import Lock, Thread

import msgpack
import msgpack_numpy
import numpy as np

from wallx_action_contract import GRIPPER_MAX, HORIZON, validate_actions

API_URL = os.environ.get("WALLX_ENDPOINT", "wss://maas-api.x2robot.com/v1/vla/wallx")
MAX_SIZE = 64 * 1024 * 1024
TIMEOUT = 60.0

def unpack(frame):
    if not isinstance(frame, bytes):
        raise ValueError("expected a binary MessagePack frame")
    return msgpack.unpackb(frame, raw=False, object_hook=msgpack_numpy.decode)


def pack(value) -> bytes:
    return msgpack.packb(value, use_bin_type=True, default=msgpack_numpy.encode)


@dataclass
class ClampLimits:
    """Conservative motion bounds applied to a predicted chunk."""

    max_position_jump_m: float = 0.05      # per frame, per arm
    max_gripper: float | None = None       # None -> use the embodiment's range
    min_z_m: float | None = None           # keep the flange above the table
    box: dict | None = None                # {"x": [lo, hi], "y": [...], "z": [...]}

    def apply(self, actions: dict, embodiment: str, log: dict) -> dict:
        limit = GRIPPER_MAX.get(embodiment, 1.526) if self.max_gripper is None \
            else self.max_gripper
        touched = {"position": 0, "gripper": 0, "orientation": 0}
        for arm in ("left_ee", "right_ee"):
            block = actions.get(arm) or {}
            position = np.asarray(block.get("position"), dtype=float)
            rpy = np.asarray(block.get("rotation_rpy"), dtype=float)
            gripper = np.asarray(block.get("gripper"), dtype=float)
            if position.shape != (HORIZON, 3) or rpy.shape != (HORIZON, 3) \
                    or gripper.shape != (HORIZON,):
                raise ValueError(f"invalid {arm} shapes in reply")

            # Per-frame jump limit, anchored on row 0 (the measured state's
            # successor); never allow a step the controller could turn into a
            # lurch.
            for row in range(1, HORIZON):
                delta = position[row] - position[row - 1]
                step = float(np.linalg.norm(delta))
                if step > self.max_position_jump_m > 0:
                    position[row] = position[row - 1] + delta * (
                        self.max_position_jump_m / step)
                    touched["position"] += 1
            if self.box:
                for axis, index in (("x", 0), ("y", 1), ("z", 2)):
                    if axis not in self.box:
                        continue
                    lo, hi = self.box[axis]
                    before = position[:, index].copy()
                    position[:, index] = np.clip(position[:, index], lo, hi)
                    touched["position"] += int(np.count_nonzero(
                        ~np.isclose(before, position[:, index])))
            if self.min_z_m is not None:
                before = position[:, 2].copy()
                position[:, 2] = np.maximum(position[:, 2], self.min_z_m)
                touched["position"] += int(np.count_nonzero(
                    ~np.isclose(before, position[:, 2])))
            clipped = gripper.copy()
            gripper = np.clip(gripper, 0.0, limit)
            touched["gripper"] += int(np.count_nonzero(~np.isclose(clipped, gripper)))

            actions[arm] = {"position": position.tolist(),
                            "rotation_rpy": rpy.tolist(),
                            "gripper": gripper.tolist()}
        log.update(touched)
        return actions


class WallxLog:
    """Record exactly what the harness forwards to WALL-X and what comes back."""

    @staticmethod
    def _json_default(value):
        if hasattr(value, "tolist"):
            return value.tolist()
        if isinstance(value, (bytes, bytearray)):
            return f"<{len(value)} bytes>"
        return str(value)

    def __init__(self, root: Path | None):
        self.root = root
        self.index = 0
        self.lock = Lock()
        if root is not None and root.is_dir():
            log = root / "calls.jsonl"
            if log.exists():
                with log.open(encoding="utf-8") as handle:
                    self.index = sum(1 for line in handle if line.strip())
            self.index = max(self.index, max((int(path.name) for path in root.iterdir()
                                              if path.is_dir() and path.name.isdecimal()), default=0))

    @staticmethod
    def _raw(value):
        if isinstance(value, (bytes, bytearray)):
            return bytes(value)
        if isinstance(value, str):
            return base64.b64decode(value.split(",", 1)[-1])
        return None

    @staticmethod
    def _size(data):
        try:
            from PIL import Image
            with Image.open(io.BytesIO(data)) as image:
                return list(image.size)
        except Exception:  # noqa: BLE001 - a manifest must survive odd pixels
            return None

    @staticmethod
    def _reply_summary(reply):
        if not isinstance(reply, dict):
            return {"error": "invalid reply"}
        if "error" in reply:
            return {"error": reply["error"]}
        summary = {"rows": {}, "gripper_first": {}, "gripper_last": {}}
        actions = reply.get("actions")
        if not isinstance(actions, dict):
            return summary
        for arm, block in actions.items():
            if not isinstance(block, dict):
                continue
            position = block.get("position")
            summary["rows"][arm] = len(position) if np.ndim(position) > 0 else 0
            gripper = block.get("gripper")
            if np.ndim(gripper) == 1 and len(gripper):
                summary["gripper_first"][arm] = float(gripper[0])
                summary["gripper_last"][arm] = float(gripper[-1])
        return summary

    def record_capture(self, observation, *, session_id, observation_version):
        context = {"session_id": session_id, "observation_version": observation_version}
        payload = {"embodiment": "quanta_x1_pro/gripper-g", "normalization": "provided",
                   "observation": observation}
        return self.record(payload, None, kind="capture", elapsed_s=None, preview_context=context)

    def record(self, payload, reply, *, kind, elapsed_s, preview_context=None):
        if self.root is None:
            return
        observation = payload.get("observation") or {}
        state = observation.get("state") or {}
        extra = observation.get("extra_state") or {}
        raw_images = observation.get("images") or {}
        with self.lock:
            self.index += 1
            index = self.index
        store = kind != "observation"
        directory = self.root / f"{index:05d}"
        if store:
            directory.mkdir(parents=True, exist_ok=True)
        else:
            self.root.mkdir(parents=True, exist_ok=True)
        images, depth = {}, False
        for image_index, (name, value) in enumerate(raw_images.items(), 1):
            raw = self._raw(value)
            if raw is None:
                images[name] = {"bytes": None}
                continue
            entry = {"bytes": len(raw), "sha256": hashlib.sha256(raw).hexdigest()[:16],
                     "size": self._size(raw), "format": "jpeg" if raw[:2] == b"\xff\xd8" else "binary"}
            if "depth" in name.lower():
                depth = True
            if store:
                filename = f"camera-{image_index:02d}.jpg" if kind == "capture" else f"{name}.jpg"
                path = directory / filename
                path.write_bytes(raw)
                entry["file"] = f"{index:05d}/{filename}"
            images[name] = entry
        keys = set(state) | set(extra)
        if any("depth" in str(key).lower() for key in keys):
            depth = True
        record = {
            "index": index,
            "time": time.time(),
            "kind": kind,
            "instruction": payload.get("instruction"),
            "embodiment": payload.get("embodiment"),
            "normalization": payload.get("normalization"),
            "return_body": payload.get("return_body"),
            "images": images,
            ("depth_present" if kind == "capture" else "depth_sent"): depth,
            "state": state,
            "state_keys": sorted(state),
            "extra_state": extra,
            "extra_state_keys": sorted(extra),
            "latency_ms": round(elapsed_s * 1000, 1) if elapsed_s is not None else None,
            "reply": self._reply_summary(reply) if kind != "capture" else None,
        }
        if preview_context is not None:
            record["session_id"] = preview_context["session_id"]
            record["observation_version"] = preview_context["observation_version"]
            if "model_metadata" in preview_context:
                record["model_metadata"] = preview_context["model_metadata"]
        if store and isinstance(reply, dict) and isinstance(reply.get("actions"), dict):
            candidates = {
                arm: {key: block[key] for key in ("position", "rotation_rpy", "gripper") if key in block}
                for arm, block in reply["actions"].items()
                if arm in ("left_ee", "right_ee") and isinstance(block, dict)
            }
            for field in ("head_pose", "lift", "velocity_decomposed_odom"):
                if field in reply["actions"]:
                    candidates[field] = reply["actions"][field]
            record["candidate_actions"] = candidates
        line = json.dumps(record, ensure_ascii=False, default=self._json_default)
        with self.lock:
            with (self.root / "calls.jsonl").open("a", encoding="utf-8") as handle:
                handle.write(line + "\n")
        return index


@dataclass
class Recorder:
    """Write each real observation and reply so a session can be reviewed."""

    root: Path
    enabled: bool = True
    index: int = 0
    log_path: Path = field(init=False)

    def __post_init__(self):
        if self.enabled:
            self.root.mkdir(parents=True, exist_ok=True)
            self.log_path = self.root / "chunks.jsonl"

    def save(self, request: dict, reply: dict | None, extra: dict) -> None:
        if not self.enabled:
            return
        chunk_dir = self.root / f"obs_{self.index:05d}"
        chunk_dir.mkdir(parents=True, exist_ok=True)
        images = ((request.get("observation") or {}).get("images") or {})
        saved = {}
        for name, payload in images.items():
            if isinstance(payload, (bytes, bytearray)):
                path = chunk_dir / f"{name}.jpg"
                path.write_bytes(bytes(payload))
                saved[name] = str(path.relative_to(self.root))
        record = {
            "index": self.index,
            "wall_time": time.time(),
            "instruction": request.get("instruction"),
            "embodiment": request.get("embodiment"),
            "state": (request.get("observation") or {}).get("state"),
            "images": saved,
            "use_rtc": request.get("use_rtc"),
            "inference_delay": request.get("inference_delay"),
            **extra,
        }
        if reply is not None:
            record["error"] = reply.get("error")
            record["reply_rows"] = {}
            record["gripper_first"] = {}
            if "error" not in reply:
                for arm in ("left_ee", "right_ee"):
                    block = reply["actions"][arm]
                    record["reply_rows"][arm] = len(block["position"])
                    record["gripper_first"][arm] = float(block["gripper"][0])
        with self.log_path.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")
        self.index += 1


def make_server(*, host: str, port: int, mode: str, api_url: str, api_key: str,
                limits: ClampLimits, record_dir: Path | None, max_chunks: int | None,
                subgoal_fn=None, inspect_only: bool = False, inspect_path: str | None = None,
                control=None, wallx_dir: Path | None = None):
    from websockets.exceptions import ConnectionClosed
    from websockets.sync.client import connect
    from websockets.sync.server import serve

    recorder = Recorder(record_dir, enabled=record_dir is not None) if record_dir \
        else Recorder(Path("/tmp/unused"), enabled=False)
    wallx = WallxLog(wallx_dir)
    state = {"chunks": 0, "started": time.time()}
    inspection = Lock()

    def check_path(connection, request):
        if control is not None and request.path == "/healthz":
            return connection.respond(HTTPStatus.OK, json.dumps(control.status()) + "\n")
        if inspect_path and request.path != inspect_path:
            return connection.respond(HTTPStatus.NOT_FOUND, "inspection endpoint not found\n")
        return None

    def handle_client(client_ws):
        if control is not None and not control.attach():
            client_ws.close(code=1008, reason="EX001 session unavailable")
            return
        headers = {"Authorization": f"Bearer {api_key}"} if api_key else None
        try:
            with connect(api_url, additional_headers=headers, proxy=None,
                         open_timeout=30, close_timeout=2, max_size=MAX_SIZE,
                         ping_interval=None, compression=None) as api_ws:
                metadata_frame = api_ws.recv(timeout=TIMEOUT)
                metadata = unpack(metadata_frame)
                if not isinstance(metadata, dict) or "error" in metadata:
                    raise ValueError("invalid API handshake")
                # The client expects a handshake first, exactly as if it had
                # connected to the API itself.
                client_ws.send(metadata_frame)
                print(f"[harness] client connected; API metadata: "
                      f"model={metadata.get('model', '<not advertised>')} "
                      f"horizon={metadata.get('action_horizon')}", flush=True)

                while True:
                    raw = client_ws.recv()
                    request = unpack(raw)
                    if not isinstance(request, dict):
                        raise ValueError("observation request must be an object")
                    if max_chunks is not None and state["chunks"] >= max_chunks:
                        print(f"[harness] reached --max-chunks={max_chunks}; stopping",
                              flush=True)
                        client_ws.close(code=1000, reason="harness chunk budget reached")
                        return

                    payload = dict(request)
                    extra = {"mode": mode}
                    if subgoal_fn is not None:
                        try:
                            subgoal = subgoal_fn(request)
                        except Exception as error:  # noqa: BLE001
                            extra["subgoal_error"] = f"{type(error).__name__}: {error}"
                        else:
                            if subgoal:
                                payload["instruction"] = subgoal
                                extra["subgoal"] = subgoal
                    if payload.get("normalization") != "provided":
                        raise ValueError("normalization must be 'provided'")
                    instruction = payload.get("instruction")
                    if not isinstance(instruction, str) or not instruction.strip():
                        raise ValueError("instruction must be a non-empty string")
                    return_body = payload.get("return_body", {})
                    if not isinstance(return_body, dict):
                        raise ValueError("return_body must be an object")

                    action = None
                    if control is not None:
                        if payload.get("embodiment") != "quanta_x1_pro/gripper-g" or any(
                                k in payload for k in ("use_rtc", "prev_action_chunk", "inference_delay")):
                            raise ValueError("Agent control requires the EX001 G sync client")
                        return_body = {"car_pose": False, "head_pose": False, "lift": False}
                        payload["return_body"] = return_body
                        control.accept_observation(payload["observation"])
                        action = control.next_action(payload["observation"]["state"])
                        while action and control.is_preview(action):
                            sent = dict(payload, instruction=action.command["instruction"])
                            started = time.perf_counter()
                            api_ws.send(pack(sent))
                            prediction = unpack(api_ws.recv(timeout=TIMEOUT))
                            log_index = wallx.record(
                                sent, prediction, kind="preview", elapsed_s=time.perf_counter() - started,
                                preview_context={
                                    "session_id": control.session_id,
                                    "observation_version": control.latest()[1],
                                    "model_metadata": {
                                        key: metadata[key]
                                        for key in ("model", "model_version", "action_horizon", "row_dt_s")
                                        if key in metadata and isinstance(metadata[key], (str, int, float))
                                    },
                                },
                            )
                            if not isinstance(prediction, dict) or prediction.get("embodiment") != payload["embodiment"]:
                                raise ValueError("Invalid WALL-X preview response")
                            validate_actions(prediction.get("actions"), payload["embodiment"], return_body)
                            print("[harness] WALL-X preview validated; no actions dispatched", flush=True)
                            control.preview(action, rows_per_arm=HORIZON, log_index=log_index)
                            action = control.next_action()
                        if action is None:
                            client_ws.close(code=1000, reason="agent session ended or idle")
                            return

                    if inspect_only and not inspection.acquire(blocking=False):
                        client_ws.close(code=1000, reason="inspection already requested")
                        return
                    send_at = time.perf_counter()
                    if action and action.command["kind"] != "vla":
                        from official_control import direct_prediction

                        reply = direct_prediction(action.command, payload, horizon=HORIZON,
                                                  gripper_max=GRIPPER_MAX[payload["embodiment"]])
                    else:
                        if action:
                            payload["instruction"] = action.command["instruction"]
                        api_ws.send(pack(payload))
                        reply = unpack(api_ws.recv(timeout=TIMEOUT))
                        wallx.record(payload, reply,
                                     kind="agent_vla" if action else "observation",
                                     elapsed_s=time.perf_counter() - send_at)
                    if not isinstance(reply, dict):
                        raise ValueError("API reply must be an object")

                    if "error" in reply:
                        if inspect_only:
                            print("[harness] inspection failed: official API returned an error", flush=True)
                            client_ws.close(code=1011, reason="inspection upstream error")
                            return
                        if action:
                            client_ws.close(code=1011, reason="agent action upstream error")
                            return
                        # Forward the API's own error so the client reports it.
                        client_ws.send(pack(reply))
                        recorder.save(request, reply, extra)
                        state["chunks"] += 1
                        print(f"[harness] API error forwarded: {reply['error']}", flush=True)
                        continue

                    if reply.get("embodiment") != payload.get("embodiment"):
                        raise ValueError("embodiment mismatch in API reply")
                    actions = reply.get("actions")
                    if not isinstance(actions, dict) or \
                            not {"left_ee", "right_ee"} <= set(actions):
                        raise ValueError("API reply lacks both arm action blocks")

                    if mode == "clamp":
                        applied = {}
                        actions = limits.apply(actions, payload["embodiment"], applied)
                        extra["clamped"] = applied
                        reply = dict(reply, actions=actions)

                    validate_actions(actions, payload["embodiment"], return_body)
                    if inspect_only:
                        state["chunks"] += 1
                        print(f"[harness] inspection passed: embodiment={reply['embodiment']} "
                              f"rows_per_arm={HORIZON} latency_ms={(time.perf_counter()-send_at)*1000:.0f} "
                              "client_action_frames=0", flush=True)
                        client_ws.close(code=1000, reason="inspection completed without actions")
                        return
                    if action and not control.dispatch(action):
                        client_ws.close(code=1000, reason="agent action withdrawn")
                        return
                    client_ws.send(pack(reply))
                    recorder.save(request, reply, extra)
                    state["chunks"] += 1
                    if state["chunks"] % 10 == 0:
                        elapsed = time.time() - state["started"]
                        print(f"[harness] {state['chunks']} chunks in {elapsed:.1f}s "
                              f"({state['chunks'] / max(elapsed, 1e-9):.2f}/s)", flush=True)

        except ConnectionClosed:
            print("[harness] connection closed", flush=True)
        except Exception as error:  # noqa: BLE001
            # Stop the client rather than let it keep executing on a broken link.
            message = str(error)
            if api_key:
                message = message.replace(api_key, "<redacted>")
            print(f"[harness] stopping: {type(error).__name__}: {message}", flush=True)
            try:
                client_ws.close(code=1011, reason="harness failure")
            except Exception:  # noqa: BLE001
                pass
        finally:
            if control is not None:
                control.disconnect()

    return serve(handle_client, host, port, max_size=MAX_SIZE, process_request=check_path,
                 ping_interval=None, compression=None), state


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default=os.environ.get("HARNESS_HOST", "0.0.0.0"))
    parser.add_argument("--port", type=int, default=int(os.environ.get("HARNESS_PORT", "8001")))
    execution = parser.add_mutually_exclusive_group()
    execution.add_argument("--standby", action="store_true",
                           help="Serve /healthz and reject all inference connections")
    execution.add_argument("--inspect-only", action="store_true",
                           help="Validate one cloud reply without returning any actions")
    execution.add_argument("--agent-control-port", type=int,
                           help="Enable the container-local URA command channel on this port")
    parser.add_argument("--inspect-path", help="WebSocket path for the one-shot inspection")
    parser.add_argument("--mode", choices=("passthrough", "clamp", "subgoal"),
                        default="passthrough")
    parser.add_argument("--api-url", default=API_URL)
    parser.add_argument("--record", type=Path, default=None,
                        help="Save every observation and reply under this directory")
    parser.add_argument("--wallx-dir", type=Path, default=None,
                        help="Save each forwarded WALL-X payload and reply under this directory")
    parser.add_argument("--max-chunks", type=int, default=None,
                        help="Stop after N chunks (a supervised first run)")
    parser.add_argument("--subgoal-interval", type=float, default=6.0,
                        help="Seconds between LLM sub-goal refreshes (subgoal mode)")
    parser.add_argument("--max-position-jump-m", type=float, default=0.05)
    parser.add_argument("--gripper-max", type=float, default=None)
    parser.add_argument("--min-z-m", type=float, default=None)
    parser.add_argument("--workspace-json", type=Path, default=None,
                        help='Clamp box, e.g. {"x":[0.2,0.8],"y":[-0.4,0.4],"z":[0.75,1.3]}')
    args = parser.parse_args()
    if args.inspect_only and (args.mode != "passthrough" or args.record):
        parser.error("--inspect-only requires passthrough without recording")
    if args.inspect_path and (not args.inspect_only or not args.inspect_path.startswith("/")):
        parser.error("--inspect-path requires --inspect-only and a path starting with /")
    if args.agent_control_port is not None and (args.mode != "passthrough" or args.max_chunks is not None):
        parser.error("--agent-control-port requires passthrough without a relay chunk budget")

    if args.standby:
        from websockets.sync.server import serve

        def check_connection(connection, request):
            if request.path == "/healthz":
                return connection.respond(HTTPStatus.OK, "standby: inference disabled\n")
            return connection.respond(HTTPStatus.SERVICE_UNAVAILABLE, "inference disabled\n")

        with serve(lambda _: None, args.host, args.port, process_request=check_connection) as server:
            print(f"[harness] standby on {args.host}:{args.port}; inference disabled", flush=True)
            server.serve_forever()
        return

    api_key = os.environ.get("WALLX_API_KEY", "").strip()
    if not api_key:
        raise SystemExit("WALLX_API_KEY is not set (read -r -s WALLX_API_KEY)")

    box = None
    if args.workspace_json:
        box = json.loads(args.workspace_json.read_text(encoding="utf-8"))
    limits = ClampLimits(max_position_jump_m=args.max_position_jump_m,
                         max_gripper=args.gripper_max, min_z_m=args.min_z_m, box=box)

    subgoal_fn = None
    if args.mode == "subgoal":
        from subgoal_planner import SubgoalPlanner
        subgoal_fn = SubgoalPlanner(interval_s=args.subgoal_interval,
                                    log_path=(args.record / "subgoals.jsonl")
                                    if args.record else None).next_subgoal

    control = control_http = None
    if args.agent_control_port is not None:
        from official_control import OfficialControl, control_server

        control = OfficialControl()
        control_http = control_server(control, args.agent_control_port)
        Thread(target=control_http.serve_forever, daemon=True).start()

    server, state = make_server(host=args.host, port=args.port, mode=args.mode,
                                api_url=args.api_url, api_key=api_key, limits=limits,
                                record_dir=args.record, max_chunks=args.max_chunks,
                                subgoal_fn=subgoal_fn, inspect_only=args.inspect_only,
                                inspect_path=args.inspect_path, control=control,
                                wallx_dir=args.wallx_dir)
    print(f"[harness] listening on ws://{args.host}:{args.port} mode={args.mode}", flush=True)
    print(f"[harness] point the robot client at ws://<this-host>:{args.port}", flush=True)
    print("[harness] WALL-X API key: " + ("set" if api_key else "MISSING"), flush=True)
    try:
        with server:
            server.serve_forever()
    except KeyboardInterrupt:
        print(f"\n[harness] stopped after {state['chunks']} chunks; "
              "stop client inference on the robot too.", flush=True)
    finally:
        if control_http is not None:
            control.stop()
            control_http.shutdown()
            control_http.server_close()


if __name__ == "__main__":
    main()
