"""Serialize URA actions onto one official EX001 sync client connection."""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Condition, Event
from uuid import uuid4

import numpy as np


@dataclass
class Action:
    command: dict
    done: Event = field(default_factory=Event)
    dispatched: bool = False
    result: dict | None = None


class OfficialControl:
    def __init__(self, *, idle_timeout=60.0, action_timeout=90.0, gripper_cycle=False, preview_only=False):
        if gripper_cycle and preview_only:
            raise ValueError("Gripper cycle and preview-only modes cannot be combined")
        self.idle_timeout = idle_timeout
        self.action_timeout = action_timeout
        self.session_id = uuid4().hex
        self.condition = Condition()
        self.connected = False
        self.observation_ready = False
        self.closed = False
        self.gripper_cycle = gripper_cycle
        self.preview_only = preview_only
        self.gripper_phase = 0
        self.prediction_previewed = False
        self.observation = None
        self.observation_version = 0
        self.completed_actions = 0
        self.action: Action | None = None

    def attach(self) -> bool:
        with self.condition:
            if self.connected or self.closed:
                return False
            self.connected = True
            return True

    def disconnect(self):
        with self.condition:
            self.connected = False
            self.observation_ready = False
            if self.action:
                self.closed |= self.action.dispatched
                self.complete({"status": "unknown" if self.action.dispatched else "not_started",
                               "error": "EX001 Client disconnected"})
            self.condition.notify_all()

    def complete(self, result):
        action = self.action
        if action:
            self.action = None
            action.result = result
            action.done.set()

    def accept_observation(self, observation):
        with self.condition:
            self.observation = observation
            self.observation_version += 1

    def latest(self):
        with self.condition:
            return self.observation, self.observation_version, self.completed_actions

    def next_action(self, measured=None) -> Action | None:
        with self.condition:
            if self.action and self.action.dispatched:
                self.completed_actions += 1
                result = {"status": "client_completed"}
                if self.gripper_cycle:
                    openings = {side: float(measured[f"{side}_ee"]["gripper"]) for side in ("left", "right")}
                    result.update(grippers=openings, target=self.action.command["target"])
                    print(f"[official control] {self.action.command['target']} acknowledged; feedback={openings}", flush=True)
                    self.gripper_phase += 1
                self.complete(result)
            self.observation_ready = True
            self.condition.wait_for(lambda: self.closed or self.action is not None,
                                    timeout=self.idle_timeout)
            return None if self.closed else self.action

    def dispatch(self, action: Action) -> bool:
        with self.condition:
            if self.action is not action or self.closed or self.preview_only or self.is_preview(action):
                return False
            action.dispatched = True
            return True

    def is_preview(self, action: Action) -> bool:
        return action.command["kind"] == "preview_vla" or (
            self.gripper_cycle and action.command["kind"] == "vla"
        )

    def preview(self, action: Action, *, rows_per_arm: int, log_index: int | None) -> None:
        with self.condition:
            if self.action is action and self.is_preview(action) and not self.closed:
                if self.gripper_cycle:
                    self.prediction_previewed = True
                self.complete({"status": "prediction_validated", "rows_per_arm": rows_per_arm,
                               "client_action_frames": 0, "observation_version": self.observation_version,
                               "session_id": self.session_id, "wallx_log_index": log_index,
                               "geometry_reviewed": False})

    def submit(self, command: dict) -> dict:
        validate_command(command)
        with self.condition:
            if self.closed or not self.observation_ready or self.action is not None:
                return {"status": "not_started", "error": "EX001 Client is unavailable or busy"}
            kind = command["kind"]
            if self.preview_only and kind != "preview_vla":
                return {"status": "not_started", "error": "The EX001 preview-only session does not allow motion"}
            if kind == "preview_vla" and command["observation_version"] != self.observation_version:
                return {"status": "not_started", "error": "EX001 observation changed before WALL-X preview"}
            if self.gripper_cycle:
                targets = ("open", "zero")
                if kind == "vla" and not self.prediction_previewed and self.gripper_phase == 0:
                    pass
                elif kind == "set_grippers" and self.gripper_phase < len(targets) and \
                        command["target"] == targets[self.gripper_phase]:
                    pass
                else:
                    return {"status": "not_started", "error": "The approved cycle is open both, then zero both"}
            elif kind == "set_grippers":
                return {"status": "not_started", "error": "Full gripper travel requires a gripper-cycle session"}
            action = Action(command)
            self.action = action
            self.condition.notify_all()
        if not action.done.wait(self.action_timeout):
            with self.condition:
                if self.action is action:
                    self.closed = True
                    self.complete({"status": "unknown" if action.dispatched else "not_started",
                                   "error": "EX001 action timed out"})
                    self.condition.notify_all()
        return action.result

    def stop(self):
        with self.condition:
            self.closed = True
            if self.action and not self.action.dispatched:
                self.complete({"status": "not_started", "error": "EX001 session ended"})
            self.condition.notify_all()

    def status(self):
        with self.condition:
            return {"connected": self.connected, "observation_ready": self.observation_ready,
                    "closed": self.closed, "busy": self.action is not None,
                    "gripper_cycle_complete": self.gripper_cycle and self.gripper_phase == 2}


def validate_command(command: dict) -> None:
    kind = command.get("kind")
    if kind == "set_grippers" and command.get("target") in {"open", "zero"}:
        return
    if kind in {"vla", "preview_vla"}:
        instruction = command.get("instruction")
        if not isinstance(instruction, str) or not instruction.strip() or len(instruction) > 1000:
            raise ValueError("Give one non-empty WALL-X instruction (maximum 1000 characters)")
        if kind == "preview_vla":
            version = command.get("observation_version")
            if type(version) is not int or version < 1:
                raise ValueError("WALL-X preview needs the current EX001 observation version")
        return
    if kind not in {"move_relative", "grasp", "release"} or command.get("arm") not in {"left", "right"}:
        raise ValueError("A direct action must name a valid action and arm")
    if kind == "move_relative":
        delta = np.asarray(command.get("delta_m"), dtype=float)
        if delta.shape != (3,) or not np.isfinite(delta).all() or not np.any(delta):
            raise ValueError("Give a finite, nonzero XYZ displacement in metres")


def direct_prediction(command: dict, request: dict, *, horizon: int, gripper_max: float):
    """Build a small move in the same coordinates the official Client reported."""
    if command.get("kind") not in {"move_relative", "grasp", "release", "set_grippers"}:
        raise ValueError("Expected a direct EX001 motion or gripper command")
    measured = request["observation"]["state"]
    targets = {}
    for side in ("left", "right"):
        arm = f"{side}_ee"
        pose = measured[arm]
        position = np.asarray(pose["position"], dtype=float)
        rotation = np.asarray(pose["rotation_rpy"], dtype=float)
        gripper = float(pose["gripper"])
        if position.shape != (3,) or rotation.shape != (3,):
            raise ValueError(f"Invalid measured position or orientation for {arm}")
        if not np.isfinite(gripper):
            raise ValueError(f"Measured gripper for {arm} is not finite")
        # EX001 feedback can be slightly negative at zero. Only the generated
        # command is bounded by the documented WALL-X gripper range.
        gripper = float(np.clip(gripper, 0.0, gripper_max))
        target_position, target_gripper = position, gripper
        if command["kind"] == "set_grippers":
            target_gripper = gripper_max if command["target"] == "open" else 0.0
        elif side == command["arm"]:
            if command["kind"] == "move_relative":
                target_position = position + np.asarray(command["delta_m"], dtype=float)
            elif command["kind"] == "grasp":
                target_gripper = max(0.0, gripper - 0.15)
            else:
                target_gripper = min(gripper_max, gripper + 0.15)
        transition = horizon * 3 // 4 if command["kind"] == "set_grippers" else horizon
        grip_rows = np.linspace(gripper, target_gripper, transition).tolist()
        grip_rows += [target_gripper] * (horizon - transition)
        targets[arm] = {"position": np.linspace(position, target_position, horizon).tolist(),
                        "rotation_rpy": [rotation.tolist()] * horizon,
                        "gripper": grip_rows}
    return {"embodiment": request["embodiment"], "actions": targets}


def control_server(control: OfficialControl, port: int, *, capture_log=None):
    """Serve URA's command channel inside the relay container only."""
    class Handler(BaseHTTPRequestHandler):
        def reply(self, status, payload):
            body = json.dumps(payload, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/status":
                self.reply(200, control.status())
            else:
                self.reply(404, {"error": "unknown route"})

        def do_POST(self):
            if self.path == "/stop":
                control.stop()
                self.reply(200, control.status())
                return
            if self.path != "/action" and (self.path != "/capture" or capture_log is None):
                self.reply(404, {"error": "unknown route"})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 4096:
                    raise ValueError("Invalid command length")
                command = json.loads(self.rfile.read(size))
                if not isinstance(command, dict):
                    raise ValueError("Command must be an object")
                if self.path == "/capture":
                    self.save_capture(command.get("observation_version"))
                    return
                result = control.submit(command)
            except (TypeError, ValueError) as error:
                self.reply(400, {"status": "not_started", "error": str(error)})
                return
            self.reply(200, result)

        def save_capture(self, version):
            if type(version) is not int or version < 1:
                raise ValueError("capture needs the current EX001 observation version")
            observation, latest_version, _ = control.latest()
            if observation is None or version != latest_version:
                self.reply(409, {"status": "not_saved", "error": "EX001 observation is missing or has changed"})
                return
            try:
                index = capture_log.record_capture(observation, session_id=control.session_id,
                                                   observation_version=version)
            except (OSError, ValueError):
                self.reply(500, {"status": "not_saved", "error": "EX001 capture could not be stored locally"})
                return
            if index is None:
                self.reply(500, {"status": "not_saved", "error": "EX001 capture log is unavailable"})
                return
            self.reply(200, {"status": "capture_saved", "session_id": control.session_id,
                             "observation_version": version, "capture_log_index": index, "client_action_frames": 0})

        def log_message(self, *_):
            pass

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)
