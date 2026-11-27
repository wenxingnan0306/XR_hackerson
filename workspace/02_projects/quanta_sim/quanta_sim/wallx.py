"""WALL-X (Wall-X) public API client and simulator action adapter.

Conventions below follow the official Quanta X1 Pro documentation
(``model-development/wallx-api/*``), not the earlier guessing in this repo:

  * the API tool point is the **bare flange** ("裸法兰"), not a G-jaw TCP;
  * ``position`` is metres and ``rotation_rpy`` is ``[roll, pitch, yaw]`` radians
    with ``R = Rz(yaw) · Ry(pitch) · Rx(roll)``;
  * the frame is +X forward, +Y left, +Z up — the same axes this simulator uses,
    so world coordinates map directly (see ``docs`` in ``DEPLOY_NOTES.md``);
  * the G gripper is ``0 = closed .. 1.526 = open``, the H gripper ``0 .. 4.6``;
  * one chunk is 32 rows at ``row_dt_s = 0.0337``;
  * the first frame after connecting is the handshake metadata, and the first
    inference warms CUDA graphs, so the receive timeout must be generous;
  * RTC (``use_rtc`` / ``inference_delay`` / ``prev_action_chunk``) is how the
    service keeps consecutive chunks glued together.

This module only speaks the protocol: the caller supplies JPEG bytes and the
simulator state.  No key is stored here.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field

import msgpack
import msgpack_numpy
import numpy as np
from scipy.spatial.transform import Rotation

msgpack_numpy.patch()

ENDPOINT = "wss://maas-api.x2robot.com/v1/vla/wallx"
HORIZON = 32
FRAME_DT = 0.0337

# Gripper full-open value per embodiment family, in the API's own unit, plus the
# mechanism it drives.  The API documents these as the end of the closing range:
# G is a rotational jaw reported in radians, H a translational jaw also reported
# in radians (0 = closed).
GRIPPER_SPEC = {
    "gripper-g": {"max": 1.526, "mechanism": "rotational (G)",
                  "travel_m": 0.0, "note": "G jaw; not the geometry in this URDF"},
    "gripper-h": {"max": 4.6, "mechanism": "translational (H)",
                  "travel_m": 0.0975, "note": "matches the pinned URDF"},
}
DEFAULT_EMBODIMENT = "quanta_x1_pro/gripper-g"
# Policy embodiment, i.e. which hardware the cloud model is being asked about.
EMBODIMENT = os.environ.get("WALLX_EMBODIMENT", DEFAULT_EMBODIMENT)
# Simulator hardware. The pinned URDF ships the H jaw, so this stays "h" until a
# G-jaw model is merged. The API pose is the bare flange, so arm motion still
# lines up; only the jaw opening and the grasp geometry differ.
SIM_GRIPPER = os.environ.get("QUANTA_SIM_GRIPPER", "h").strip().lower()

# The pinned URDF registers its TCP site 80.074 mm along the gripper base +X while
# the API reports/accepts the *bare flange* pose, so every pose crossing this
# boundary is shifted by that tool offset.
TCP_OFFSET = np.array([0.080074, 0.0, 0.0])

# ``return_body`` switches for quanta_x1_pro.  The docs advise arms-only because
# head/lift/chassis actions are not sufficiently tested.
ARMS_ONLY = {"car_pose": False, "head_pose": False, "lift": False}


def gripper_key(embodiment: str) -> str:
    lowered = embodiment.lower()
    for suffix in GRIPPER_SPEC:
        if lowered.endswith(suffix):
            return suffix
    return "gripper-g"


def gripper_max(embodiment: str) -> float:
    return GRIPPER_SPEC[gripper_key(embodiment)]["max"]


def describe_embodiment(embodiment: str = None) -> dict:
    """Report the policy/simulator gripper pairing, including the mismatch.

    This is deliberately explicit: a G-gripper policy driving an H-gripper model
    is a rehearsal configuration, not an equivalence claim.
    """
    embodiment = embodiment or EMBODIMENT
    policy = gripper_key(embodiment)
    sim = f"gripper-{SIM_GRIPPER}" if not SIM_GRIPPER.startswith("gripper") else SIM_GRIPPER
    sim = gripper_key(sim)
    return {
        "policy_embodiment": embodiment,
        "policy_gripper": GRIPPER_SPEC[policy]["mechanism"],
        "policy_open_max": GRIPPER_SPEC[policy]["max"],
        "simulator_gripper": GRIPPER_SPEC[sim]["mechanism"],
        "simulator_urdf_matches_policy": policy == sim,
        "warning": "" if policy == sim else (
            "The cloud policy is asked about a G gripper while this simulator "
            "models the H jaw. Arm poses still line up because the API pose is "
            "the bare flange, but jaw opening is rescaled by the API range and "
            "the grasp is an attach approximation, not G-jaw contact."),
    }


def api_to_tcp(position, rpy, offset: np.ndarray = TCP_OFFSET):
    """Bare-flange API pose -> this simulator's TCP site pose."""
    rotation = Rotation.from_euler("xyz", np.asarray(rpy, dtype=float))
    return np.asarray(position, dtype=float) + rotation.apply(offset)


def tcp_to_api(position, quaternion_wxyz, offset: np.ndarray = TCP_OFFSET):
    """This simulator's TCP site pose -> bare-flange API pose ``(position, rpy)``."""
    rotation = Rotation.from_quat(np.roll(np.asarray(quaternion_wxyz, dtype=float), -1))
    return (np.asarray(position, dtype=float) - rotation.apply(offset),
            rotation.as_euler("xyz"))


# Names used by earlier code in this package; both now mean "API tool point".
h_tcp_to_g_tcp = lambda position, rpy: api_to_tcp(position, rpy)      # noqa: E731
g_tcp_to_h_tcp = lambda position, rpy: api_to_tcp(position, rpy)      # noqa: E731


@dataclass
class WallxReply:
    embodiment: str
    actions: dict
    raw: dict
    rtc: dict = field(default_factory=dict)


class WallxError(RuntimeError):
    """A service-reported error, carrying the documented error code."""

    def __init__(self, code: str, message: str):
        self.code = code
        self.message = message
        super().__init__(f"{code}: {message}")

    @property
    def hint(self) -> str:
        return ERROR_HINTS.get(self.code, "")


ERROR_HINTS = {
    "unknown_embodiment": "Use exactly quanta_x1_pro, quanta_x1_pro/gripper-g or "
                          "quanta_x1_pro/gripper-h; the suffix is case-sensitive.",
    "missing_field": "instruction must be non-empty, all three cameras are required, "
                     "and both arms need position, rotation_rpy and gripper.",
    "image_decode_failed": "Each image must be a real JPEG (or a Base64 string of one).",
    "mixed_schema": "Do not mix embodiment with norm_key, or observation with views.",
    "normalization_conflict": "With normalization=provided, do not send normalizer, and "
                              "send arm orientation as rotation_rpy rather than rotation_6d.",
    "rtc_delay_exceeds_training": "inference_delay must be 1, 2, 3 or 4.",
}


class WallxClient:
    """One WebSocket connection to the Wall-X service."""

    def __init__(self, *, endpoint: str = ENDPOINT, embodiment: str = EMBODIMENT,
                 api_key: str | None = None, open_timeout: float = 30.0,
                 recv_timeout: float = 120.0, session_id: str | None = None,
                 use_history: bool | None = None, use_agent: bool = False,
                 return_body: dict | None = None):
        self.endpoint = endpoint
        self.embodiment = embodiment
        self.api_key = api_key or os.environ.get("WALLX_API_KEY")
        if not self.api_key:
            raise ValueError("WALLX_API_KEY is not set")
        self.open_timeout = open_timeout
        self.recv_timeout = recv_timeout
        self.session_id = session_id
        self.use_history = use_history
        self.use_agent = use_agent
        # None means "let the service decide"; the documented default for a
        # quanta_x1_pro deployment is arms-only.
        self.return_body = ARMS_ONLY if return_body is None else return_body
        self.ws = None
        self.metadata: dict | None = None

    # -- connection ---------------------------------------------------------
    def connect(self) -> dict:
        from websockets.sync.client import connect

        self.ws = connect(
            self.endpoint,
            additional_headers={"Authorization": "Bearer " + self.api_key},
            max_size=None,
            open_timeout=self.open_timeout,
        )
        # The first frame after connecting is the handshake, not a reply.
        self.metadata = msgpack.unpackb(self.ws.recv(timeout=self.open_timeout))
        if not isinstance(self.metadata, dict) or "action_horizon" not in self.metadata:
            keys = sorted(self.metadata) if isinstance(self.metadata, dict) else type(self.metadata).__name__
            raise RuntimeError(f"Unexpected WALL-X metadata keys: {keys!r}")
        return self.metadata

    def close(self) -> None:
        if self.ws is not None:
            try:
                self.ws.close()
            finally:
                self.ws = None

    # -- inference ----------------------------------------------------------
    def build_payload(self, instruction: str, images: dict[str, bytes],
                      left: dict, right: dict, *, use_rtc: bool = False,
                      inference_delay: int = 4, prev_action_chunk: dict | None = None,
                      num_flow_steps: int | None = None) -> dict:
        payload = {
            "embodiment": self.embodiment,
            "normalization": "provided",
            "instruction": instruction,
            "observation": {
                "images": {name: images[name]
                           for name in ("front", "left_wrist", "right_wrist")},
                "state": {"left_ee": left, "right_ee": right},
            },
        }
        if self.return_body is not None:
            payload["return_body"] = dict(self.return_body)
        if self.session_id:
            payload["session_id"] = self.session_id
        if self.use_history is not None:
            payload["use_history"] = bool(self.use_history)
        if self.use_agent:
            payload["use_agent"] = True
        if use_rtc:
            if inference_delay not in (1, 2, 3, 4):
                raise ValueError("inference_delay must be 1, 2, 3 or 4")
            if not prev_action_chunk:
                raise ValueError("use_rtc needs prev_action_chunk from the previous reply")
            payload["use_rtc"] = True
            payload["rtc_mode"] = "training_time"
            payload["inference_delay"] = int(inference_delay)
            payload["prev_action_chunk"] = prev_action_chunk
        if num_flow_steps is not None:
            payload["num_flow_steps"] = int(num_flow_steps)
        return payload

    def infer(self, instruction: str, images: dict[str, bytes], left: dict, right: dict,
              **rtc) -> WallxReply:
        if self.ws is None:
            self.connect()
        self.ws.send(msgpack.packb(self.build_payload(
            instruction, images, left, right, **rtc)))
        reply = msgpack.unpackb(self.ws.recv(timeout=self.recv_timeout))
        if not isinstance(reply, dict):
            raise RuntimeError("WALL-X returned a non-dict reply")
        if "error" in reply:
            error = reply["error"] or {}
            raise WallxError(str(error.get("code")), str(error.get("message")))
        if reply.get("embodiment") != self.embodiment:
            raise RuntimeError(
                f"WALL-X echoed embodiment {reply.get('embodiment')!r}, "
                f"expected {self.embodiment!r}")
        actions = reply.get("actions")
        if not isinstance(actions, dict):
            raise RuntimeError("WALL-X reply has no actions")
        return WallxReply(reply["embodiment"], actions, reply, reply.get("rtc") or {})


def shift_chunk(actions: dict, executed: int) -> dict:
    """Build ``prev_action_chunk`` for the next RTC request.

    The service drops the first row it receives, so row 0 must stay in the array
    and be followed by the rows that have not been executed yet (index
    ``executed`` onward).  Positions, rotations and grippers are sliced by the
    same index.
    """
    if executed < 1:
        raise ValueError("executed must be at least 1")
    chunk = {}
    for arm, block in actions.items():
        chunk[arm] = {}
        for key, frames in block.items():
            series = list(frames)
            if len(series) < 2:
                raise ValueError(f"{arm}.{key} needs at least two rows")
            chunk[arm][key] = [series[0], *series[executed:]]
    return chunk


def arm_state_for_request(position, quaternion_wxyz, gripper_normalized, *,
                          embodiment: str = None) -> dict:
    """Simulator TCP state -> API observation with the bare-flange pose.

    The gripper is rescaled into the *policy* embodiment's API range, not the
    simulator's own range: the cloud model expects its own hardware's numbers.
    """
    flange_position, rpy = tcp_to_api(position, quaternion_wxyz)
    return {
        "position": [float(x) for x in flange_position],
        "rotation_rpy": [float(x) for x in rpy],
        "gripper": float(np.clip(gripper_normalized, 0.0, 1.0) * gripper_max(embodiment or EMBODIMENT)),
    }


def validate_chunk(reply: WallxReply, horizon: int = HORIZON,
                   embodiment: str = None) -> dict:
    """Check shapes, finiteness and the documented gripper range."""
    limit = gripper_max(embodiment or reply.embodiment)
    checked = {}
    for arm in ("left_ee", "right_ee"):
        item = reply.actions.get(arm)
        if not isinstance(item, dict):
            raise ValueError(f"missing {arm}")
        fields = {}
        for name, shape in (("position", (horizon, 3)), ("rotation_rpy", (horizon, 3)),
                            ("gripper", (horizon,))):
            array = np.asarray(item.get(name), dtype=float)
            if array.shape != shape or not np.isfinite(array).all():
                raise ValueError(f"invalid {arm}.{name}: expected {shape}")
            fields[name] = array
        if np.any(fields["gripper"] < 0) or np.any(fields["gripper"] > limit):
            raise ValueError(f"{arm}.gripper outside [0, {limit}] for {embodiment}")
        checked[arm] = fields
    return checked
