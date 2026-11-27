"""Real Quanta X1 Pro backend for the uni-robot-agent environment protocol.

This is the hardware counterpart of ``quanta_sim.backend.QuantaBackend``: it
implements the same ``read_state`` / ``step_pose`` / ``step_joints`` / ``capture``
/ ``finish`` boundary, but talks to the official ``x2robot`` SDK instead of
MuJoCo.  Because the agent, the tool profiles and ``vla_act`` all speak that
boundary, switching to hardware is a change of environment service only.

Pose convention (measured, not assumed)
--------------------------------------
``arm_frame_calibration.json`` records the measurement from the real robot: the
SDK reports the **bare flange** pose, its arm-local axes are axis-aligned with the
URDF arm root, and the arm-base origin in URDF coordinates is
``[-0.1185, -0.0024, -0.1185]``.  That was verified by moving one joint and
re-deriving the origin from two poses (spread 0.0 mm; the tool-point hypothesis
gave 5.9 mm).

WALL-X expects bare-flange poses in the robot body frame. SDK readings use
separate left and right arm frames. This backend exposes those native frames
and leaves the body-frame conversion to a calibrated integration.

``gripper_full_open`` is the SDK scale (X1 documented as 0..4.5).  URA sees
normalized 0..1; ``quanta_sim.wallx`` maps that to the API scale (G 1.526), which is
the scale the cloud model expects.

Everything is read from a JSON config so an operator can change it without
editing code:

.. code-block:: json

    {
      "server": "10.230.24.18:50051",
      "report_tool_point": false,
      "gripper_type": "g",
      "gripper_full_open": 4.5,
      "gripper_closed": 0.0,
      "max_steps": 2400,
      "control_hz": 20.0
    }

The environment server opens this backend in read-only mode by default.
SDK command execution requires an explicit takeover.
"""
from __future__ import annotations

import base64
import collections
import io
import json
import math
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from urllib.parse import urlsplit

import numpy as np
from scipy.spatial.transform import Rotation

from uni_robot_agent.services.environment.contracts import (
    ArmCommand,
    ArmControlCapabilities,
    ArmDescription,
    CameraDescription,
    EnvironmentDescription,
    EnvironmentState,
    JointTarget,
    PoseCommand,
    RequestRejected,
    StepReceipt,
)
from uni_robot_agent.services.environment.snapshots import CameraFrame, CapturedObservation

from . import arm_frame

CAMERAS = ("front", "left_wrist", "right_wrist")
CAMERA_GETTERS = {
    "front": ("head_camera", "get_rgb_image"),
    "left_wrist": ("left_arm_camera", "get_raw_image"),
    "right_wrist": ("right_arm_camera", "get_raw_image"),
}
CAMERA_TOPICS = {
    "front": "/camera_head_front/color/image_raw/compressed",
    "left_wrist": "/camera1/usb_cam1/image_raw/image_compressed",
    "right_wrist": "/camera3/usb_cam3/image_raw/image_compressed",
}
DEFAULT_CONFIG = {
    "server": "localhost:50051",
    # The SDK reports the bare flange in each arm's native frame.
    "report_tool_point": False,
    "gripper_type": "g",
    "gripper_full_open": 4.5,
    "gripper_closed": 0.0,
    "max_steps": 2400,
    "control_hz": 20.0,
    "settle_s": 1.0,
}


def load_config(path: Path | None) -> dict:
    config = dict(DEFAULT_CONFIG)
    if path is not None:
        values = json.loads(Path(path).read_text(encoding="utf-8"))
        values.pop("_comment", None)
        point = values.pop("pose_convention", "flange")
        offset = values.pop("tool_offset_m", 0.0)
        if point != "flange" or offset != 0.0:
            raise ValueError("Legacy tool-point config is unsupported; use a calibrated flange configuration")
        config.update(values)
    return config


@dataclass
class RealConfig:
    server: str = "localhost:50051"
    report_tool_point: bool = False
    gripper_type: str = "g"
    gripper_full_open: float = 4.5
    gripper_closed: float = 0.0
    max_steps: int = 2400
    control_hz: float = 20.0
    settle_s: float = 1.0
    telemetry_hz: float = 20.0

    def __post_init__(self):
        if self.gripper_type not in {"g", "h"}:
            raise ValueError("gripper_type must be 'g' or 'h'")
        if not 1.0 <= float(self.telemetry_hz) <= 100.0:
            raise ValueError("telemetry_hz must be between 1 and 100")


class QuantaRealBackend:
    """URA environment boundary backed by the real robot SDK."""

    def __init__(self, config: RealConfig, *, episode_id: str = "quanta-real",
                 read_only: bool = False, instruction: str = "Inspect the real robot"):
        self.config = config
        self.episode_id = episode_id
        self.read_only = read_only
        self.instruction = instruction
        self.steps = 0
        self.ended = False
        self.robot = None          # populated by connect()
        self.sdk = None
        self.last_pose: dict[str, tuple[np.ndarray, Rotation]] = {}
        self.last_gripper: dict[str, float] = {"left": 0.0, "right": 0.0}
        self.connected_at = None
        self.ros_cameras = set()
        self._joint_sampler = None

        control = ArmControlCapabilities(commands=["pose", "joints"],
                                         pose_solver="native", rotation="full",
                                         gripper="continuous")
        # URA sees the native flange unless the configured tool point is requested.
        self.frame = arm_frame.load()
        point = ("the bare flange" if not config.report_tool_point else
                 f"the tool point, {np.linalg.norm(self.frame.flange_to_tool) * 1000:.0f} mm "
                 "ahead of the flange")
        self.description = EnvironmentDescription(
            arms=[
                ArmDescription(
                    name=side, control_frame=f"{side}_arm_neutral",
                    rotation_radius_m=0.12,
                    grasp_site_description=(
                        f"Commanded and reported point: {point}. "
                        "Gripper opening is normalized 0 closed, 1 open."),
                    joint_names=[f"{side}_arm_joint{i}" for i in range(1, 7)],
                    control=None if read_only else control,
                )
                for side in ("left", "right")
            ],
            cameras=[CameraDescription(name=name,
                                       role=("scene" if name == "front" else "wrist"),
                                       has_depth=False, has_calibration=False)
                     for name in CAMERAS],
            control_frequency_hz=config.control_hz,
            max_episode_steps=config.max_steps,
            metadata={"task": "quanta_real", "physical_hardware": True,
                      "read_only": read_only,
                      "gripper_type": config.gripper_type,
                      "arm_model": "ArtiXon Arm-6A",
                      "arm_frame": self.frame.describe(),
                      "note": "Real X1 Pro (ArtiXon Arm-6A arms) through the official "
                              "x2robot SDK; no simulator fidelity claims apply."},
        )

    def episode_identity(self):
        return self.instruction, {"read_only": self.read_only}

    # -- lifecycle ---------------------------------------------------------
    def connect(self) -> None:
        import x2robot  # imported lazily so the simulator paths never need it
        from x2robot import connect as sdk_connect
        from x2robot.sdk import (
            ManipulatorControlMode, ManipulatorControlModeParam,
            RobotModeParam, RobotWorkMode,
        )

        self.sdk = x2robot
        url = self.config.server if self.config.server.startswith("x2://") else \
            f"x2://{self.config.server}"
        self.robot = sdk_connect(url)
        if self.read_only:
            self.connected_at = time.time()
            return
        # Commands are only accepted in SDK mode; this takes the robot over.
        self.robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK))
        self.robot.robot_control.set_manipulator_control_mode(
            ManipulatorControlModeParam(mode=ManipulatorControlMode.MANIPULATOR_END_POSE))
        self.connected_at = time.time()

    @property
    def joint_sampler(self):
        if self._joint_sampler is None and self.robot is not None:
            from .server import JointSampler
            self._joint_sampler = JointSampler(self, hz=self.config.telemetry_hz)
        return self._joint_sampler

    def close(self) -> None:
        if self._joint_sampler is not None:
            self._joint_sampler.close()
            self._joint_sampler = None
        self.robot = None
        self.sdk = None

    # -- gripper mapping ---------------------------------------------------
    def _gripper_to_sdk(self, normalized: float) -> float:
        normalized = float(np.clip(normalized, 0.0, 1.0))
        return self.config.gripper_closed + normalized * (
            self.config.gripper_full_open - self.config.gripper_closed)

    def _gripper_from_sdk(self, raw: float) -> float:
        span = self.config.gripper_full_open - self.config.gripper_closed
        if abs(span) < 1e-9:
            return 0.0
        return float(np.clip((float(raw) - self.config.gripper_closed) / span, 0.0, 1.0))

    # -- pose mapping ------------------------------------------------------
    def _report_pose(self, position: np.ndarray, rotation: Rotation):
        """SDK pose -> the point URA sees.

        Default: report the bare flange unchanged in the SDK arm frame.
        """
        if not self.config.report_tool_point:
            return position, rotation
        return position + rotation.apply(self.frame.flange_to_tool), rotation

    def _command_pose(self, position: np.ndarray, rotation: Rotation):
        """Point URA commands -> the pose the SDK needs."""
        if not self.config.report_tool_point:
            return position, rotation
        return position - rotation.apply(self.frame.flange_to_tool), rotation

    # -- observation -------------------------------------------------------
    def _read_arm(self, side: str):
        arm = getattr(self.robot, f"{side}_arm")
        joints = arm.get_joint_states()
        pose = arm.get_end_pose()
        p = pose.pose.position
        q = pose.pose.orientation
        position = np.array([p.x, p.y, p.z], dtype=float)
        rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
        gripper = getattr(self.robot, f"{side}_gripper").get_position()
        return (position, rotation, list(joints.position),
                self._gripper_from_sdk(gripper.position), pose.header.frame_id)

    def read_state(self) -> EnvironmentState:
        arms = {}
        for side in ("left", "right"):
            position, rotation, joints, gripper, frame_id = self._read_arm(side)
            report_position, report_rotation = self._report_pose(position, rotation)
            self.last_pose[side] = (report_position, report_rotation)
            self.last_gripper[side] = gripper
            arms[side] = {
                "control_pose": {
                    "position": tuple(float(x) for x in report_position),
                    "quaternion": tuple(float(x) for x in
                                        np.roll(report_rotation.as_quat(), 1)),
                },
                "joints": [float(x) for x in joints],
                "gripper": float(gripper),
                "gripper_command": float(gripper),
                "metadata": {"tcp_source": "x2robot.get_end_pose",
                             "frame_id": frame_id,
                             "arm_model": "ArtiXon Arm-6A"},
            }
        return EnvironmentState(arms=arms, state_version=self.steps,
                                native_steps=self.steps, ended=self.ended)

    # -- control -----------------------------------------------------------
    def validate_commands(self, commands, mode):
        if self.read_only:
            raise RequestRejected("Read-only episode: no robot motion was sent")
        if mode not in {"pose", "joints"}:
            raise RequestRejected("Only pose and joint commands are available")
        if not commands:
            raise RequestRejected("At least one command is required")
        for command in commands:
            arms = getattr(command, "arms", None)
            if not arms or not set(arms) <= {"left", "right"}:
                raise RequestRejected("Commands must target left and/or right")
            for target in arms.values():
                if not 0 <= float(target.gripper) <= 1:
                    raise RequestRejected("Gripper must be normalized 0..1")

    def _settle(self) -> None:
        time.sleep(max(0.0, float(self.config.settle_s)))

    def _apply_gripper(self, side: str, normalized: float) -> None:
        from x2robot.sdk import GripperPosition

        getattr(self.robot, f"{side}_gripper").set_position(
            GripperPosition(position=self._gripper_to_sdk(normalized)))

    def step_pose(self, command: PoseCommand) -> StepReceipt:
        self.validate_commands([command], "pose")
        from x2robot.geometry_msgs import Point, Pose, Quaternion

        if self.ended:
            raise RequestRejected("Episode has ended")
        for side, target in command.arms.items():
            if isinstance(target, JointTarget):
                raise RequestRejected("Joint targets are not valid in a pose command")
            assert isinstance(target, ArmCommand)
            position = np.asarray(target.pose.position, dtype=float)
            rotation = Rotation.from_quat(
                np.roll(np.asarray(target.pose.quaternion, dtype=float), -1))
            sdk_position, sdk_rotation = self._command_pose(position, rotation)
            xyzw = sdk_rotation.as_quat()
            getattr(self.robot, f"{side}_arm").set_end_pose(Pose(
                position=Point(x=float(sdk_position[0]), y=float(sdk_position[1]),
                               z=float(sdk_position[2])),
                orientation=Quaternion(x=float(xyzw[0]), y=float(xyzw[1]),
                                       z=float(xyzw[2]), w=float(xyzw[3]))))
            self._apply_gripper(side, target.gripper)
        self._settle()
        self.steps += 1
        if self.steps >= self.config.max_steps:
            self.ended = True
        return StepReceipt(accepted=True, state=self.read_state(),
                           diagnostics={"backend": "quanta_real"},
                           execution_outcome="none", stop_confirmed=True)

    def step_joints(self, command) -> StepReceipt:
        self.validate_commands([command], "joints")
        from x2robot.sdk import JointPositions

        if self.ended:
            raise RequestRejected("Episode has ended")
        for side, target in command.arms.items():
            if not isinstance(target, JointTarget):
                raise RequestRejected("Pose targets are not valid in a joint command")
            getattr(self.robot, f"{side}_arm").set_joint_positions(
                JointPositions(positions=[float(x) for x in target.joints]))
            self._apply_gripper(side, target.gripper)
        self._settle()
        self.steps += 1
        if self.steps >= self.config.max_steps:
            self.ended = True
        return StepReceipt(accepted=True, state=self.read_state(),
                           diagnostics={"backend": "quanta_real"},
                           execution_outcome="none", stop_confirmed=True)

    def step_native(self, command) -> StepReceipt:
        raise RequestRejected("Raw native actions are unavailable")

    def preview_joints(self, commands):
        raise RequestRejected("Joint previews are unavailable")

    # -- cameras -----------------------------------------------------------
    CAMERA_STREAMS = {
        "front": ("head_camera", "get_rgb_video_stream"),
        "left_wrist": ("left_arm_camera", "get_video_stream"),
        "right_wrist": ("right_arm_camera", "get_video_stream"),
    }

    def camera_stream(self, camera: str):
        """Return the SDK's pushed JPEG stream for one camera, or None.

        One subscription per camera replaces hundreds of unary reads per second,
        which is the cheapest way to show 24 fps without competing with the
        official client's own camera pipeline.
        """
        if self.robot is None or camera not in self.CAMERA_STREAMS:
            return None
        component, getter = self.CAMERA_STREAMS[camera]
        device = getattr(self.robot, component, None)
        if device is None or not hasattr(device, getter):
            return None
        try:
            stream = getattr(device, getter)(timeout=2)
        except Exception as error:  # noqa: BLE001 - caller falls back to polling
            print(f"[camera] {camera} stream unavailable: {type(error).__name__}: {error}",
                  flush=True)
            return None

        def frames():
            for message in stream:
                data = getattr(message, "data", None)
                if data:
                    yield bytes(data)

        return frames()

    def render_live(self, camera: str = "front") -> bytes:
        from grpc import RpcError

        if camera not in self.ros_cameras:
            component, getter = CAMERA_GETTERS[camera]
            try:
                message = getattr(getattr(self.robot, component), getter)(timeout=3)
                return bytes(message.data)
            except RpcError:
                self.ros_cameras.add(camera)
        return self._read_ros_camera(camera)

    def telemetry(self) -> dict:
        """One snapshot used by the console's cards (not the high-rate chart)."""
        result = {"time": time.time(), "source": "x2robot SDK", "arms": {},
                  "system": None, "motor_temperature": False}
        latest = self.joint_sampler.latest() if self._joint_sampler else None
        if latest:
            for short, side in (("L", "left"), ("R", "right")):
                entry = latest.get(short) or {}
                result["arms"][side] = {
                    "position": entry.get("p", []),
                    "velocity": entry.get("v", []),
                    "effort": entry.get("e", []),
                    "gripper_raw": entry.get("g"),
                }
        else:
            for side in ("left", "right"):
                arm = getattr(self.robot, f"{side}_arm", None)
                if arm is None:
                    continue
                entry = {}
                try:
                    states = arm.get_joint_states(timeout=2)
                    entry["names"] = list(getattr(states, "name", []) or [])
                    entry["position"] = [float(x) for x in getattr(states, "position", []) or []]
                    entry["velocity"] = [float(x) for x in getattr(states, "velocity", []) or []]
                    entry["effort"] = [float(x) for x in getattr(states, "effort", []) or []]
                except Exception as error:  # noqa: BLE001 - telemetry must stay optional
                    entry["error"] = f"{type(error).__name__}: {error}"
                gripper = getattr(self.robot, f"{side}_gripper", None)
                if gripper is not None:
                    try:
                        position = gripper.get_position(timeout=2)
                        entry["gripper_raw"] = float(getattr(position, "position", 0.0))
                    except Exception as error:  # noqa: BLE001
                        entry["gripper_error"] = f"{type(error).__name__}: {error}"
                result["arms"][side] = entry
        for side in ("left", "right"):
            names = getattr(getattr(self.robot, f"{side}_arm", None), "joint_names", None)
            if names:
                result["arms"].setdefault(side, {})["names"] = list(names)
        try:
            info = self.robot.system.get_dynamic_info(timeout=2)
            runtime = getattr(info, "runtime_info", None)
            power = getattr(info, "power_status", None)
            result["system"] = {
                "battery_percent": None if power is None else float(getattr(power, "value", 0.0)),
                "cpu_percent": None if runtime is None else float(getattr(runtime, "cpu_load_percent", 0.0)),
                "memory_mb": None if runtime is None else float(getattr(runtime, "memory_usage_mb", 0.0)),
                "core_temp_c": None if runtime is None else float(getattr(runtime, "core_temp_celsius", 0.0)),
            }
        except Exception as error:  # noqa: BLE001
            result["system_error"] = f"{type(error).__name__}: {error}"
        result["joint_hz"] = (self._joint_sampler.measured_hz or self._joint_sampler.hz
                              if self._joint_sampler else 0.0)
        return result

    def render_depth(self, camera: str = "front") -> bytes:
        """Colorize the head depth image; empty when this robot has none.

        The SDK returns a ``16UC1; compressedDepth png`` message: a 12-byte
        header, then a 16-bit PNG whose values follow the ROS compressed-depth
        convention of millimetres.  Only the head camera exposes depth; the
        wrist cameras report RGB plus an elbow view, so a depth request for them
        returns nothing instead of inventing data.
        """
        if camera != "front":
            return b""
        from grpc import RpcError
        from PIL import Image

        try:
            message = self.robot.head_camera.get_depth_image(timeout=3)
        except RpcError as error:
            print(f"[depth] head camera depth unavailable: {error}", flush=True)
            return b""
        data = bytes(message.data)
        start = data.find(b"\x89PNG")
        if start > 0:
            data = data[start:]
        try:
            with Image.open(io.BytesIO(data)) as image:
                depth = np.asarray(image).astype(np.float32)
        except Exception as error:  # noqa: BLE001 - an unknown encoding must not break the page
            print(f"[depth] cannot decode head depth: {type(error).__name__}: {error}", flush=True)
            return b""
        if depth.ndim != 2:
            return b""
        valid = depth[np.isfinite(depth) & (depth > 0)]
        if valid.size == 0:
            return b""
        near, far = np.percentile(valid, [2, 98])
        if not far > near:
            far = near + 1.0
        normalized = np.clip((depth - near) / (far - near), 0.0, 1.0)
        # Near is warm, far is cool; invalid pixels stay black.
        rgb = np.zeros(depth.shape + (3,), dtype=np.uint8)
        rgb[..., 0] = (255 * np.clip(1.5 - np.abs(normalized * 3 - 0.5), 0, 1)).astype(np.uint8)
        rgb[..., 1] = (255 * np.clip(1.5 - np.abs(normalized * 3 - 1.5), 0, 1)).astype(np.uint8)
        rgb[..., 2] = (255 * np.clip(1.5 - np.abs(normalized * 3 - 2.5), 0, 1)).astype(np.uint8)
        rgb[~np.isfinite(depth) | (depth <= 0)] = 0
        stream = io.BytesIO()
        Image.fromarray(rgb).save(stream, format="JPEG", quality=82)
        return stream.getvalue()

    def _read_ros_camera(self, camera: str) -> bytes:
        from websockets.sync.client import connect

        address = self.config.server if "://" in self.config.server else f"x2://{self.config.server}"
        hostname = urlsplit(address).hostname
        topic = CAMERA_TOPICS[camera]
        with connect(f"ws://{hostname}:9090", proxy=None, open_timeout=3,
                     close_timeout=1, max_size=8 * 1024 * 1024) as socket:
            socket.send(json.dumps({"op": "subscribe", "topic": topic,
                                    "type": "sensor_msgs/msg/CompressedImage", "queue_length": 1}))
            deadline = time.monotonic() + 4
            while (remaining := deadline - time.monotonic()) > 0:
                message = json.loads(socket.recv(timeout=remaining))
                if message.get("op") == "publish" and message.get("topic") == topic:
                    data = message["msg"]["data"]
                    return base64.b64decode(data) if isinstance(data, str) else bytes(data)
        raise TimeoutError(f"No frame on the official camera topic {topic}")

    def capture(self, cameras=None, *, high_resolution=False) -> CapturedObservation:
        from PIL import Image

        names = list(CAMERAS) if cameras is None else list(cameras)
        if not names or len(names) != len(set(names)) or set(names) - set(CAMERAS):
            raise RequestRejected("Select unique configured cameras")
        frames = {}
        for name in names:
            with Image.open(io.BytesIO(self.render_live(name))) as image:
                rgb = np.asarray(image.convert("RGB"))
            frames[name] = CameraFrame(rgb=rgb)
        state = self.read_state()
        return CapturedObservation(self.episode_id, self.steps, time.time(),
                                   state.model_dump(mode="json"), frames,
                                   terminated=self.ended)

    def finish(self, reason: str, status: str | None = None) -> dict:
        self.ended = True
        return {"task_success": False, "score": {"success": False, "reason": reason},
                "native_steps": self.steps, "reason": reason,
                "note": "Real hardware: task success is judged externally; this "
                        "backend cannot score the episode."}


def backend_from_config(path: Path | None, *, episode_id: str, server: str | None = None,
                        read_only: bool = False, instruction: str = "Inspect the real robot") -> QuantaRealBackend:
    config = load_config(path)
    if server is not None:
        config["server"] = server
    return QuantaRealBackend(RealConfig(**config), episode_id=episode_id,
                             read_only=read_only, instruction=instruction)
