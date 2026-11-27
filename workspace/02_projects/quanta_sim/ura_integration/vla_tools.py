"""WALL-X VLA action-chunk tool for the quanta_sim URA integration.

The planner (LLM) calls ``vla_act`` when a short, well-scoped motion is easier to
delegate than to express as a sequence of ``move`` targets.  One call sends the
three current camera views plus the measured flange state to WALL-X, receives a
32-row chunk, converts the bare-flange API pose to the simulator's TCP site, and
executes a prefix of the chunk through the same environment service that
``move`` uses.

``continuous=True`` keeps the WebSocket open and chains chunks with RTC
(``use_rtc`` / ``inference_delay`` / ``prev_action_chunk``), which is the
documented way to avoid a stall between chunks.

Boundaries (also stated in the tool description):
  * the cloud model was trained on real X2 cameras, so synthetic frames are out
    of distribution: a successful call proves the protocol, not task success;
  * execution is still kinematic/attached-grasp, exactly like ``move``;
  * a rejected or truncated chunk stops without retrying the physical prefix.
"""
from __future__ import annotations

import io
import os
import time
from pathlib import Path

import numpy as np

from uni_robot_agent.services.environment.contracts import RequestRejected
from uni_robot_agent.tools.toolkit import ToolProvider

BRIDGE_DIR = Path(__file__).resolve().parent
SIM_ROOT = BRIDGE_DIR.parent
if str(SIM_ROOT) not in os.sys.path:
    os.sys.path.insert(0, str(SIM_ROOT))


def _jpeg(png: bytes) -> bytes:
    from PIL import Image

    with Image.open(io.BytesIO(png)) as image:
        buffer = io.BytesIO()
        image.convert("RGB").save(buffer, format="JPEG", quality=90)
        return buffer.getvalue()


def _request_state(episode) -> tuple[dict, dict]:
    """Measured bare-flange state for both arms, in the API's units."""
    from quanta_sim.wallx import arm_state_for_request

    state = episode.state
    arms = {}
    for side in ("left", "right"):
        arm = state.arms[side]
        arms[side] = arm_state_for_request(
            arm.control_pose.position, arm.control_pose.quaternion, arm.gripper)
    return arms["left"], arms["right"]


def _is_transient(error: Exception) -> bool:
    """True when a WALL-X handshake failed for a reason worth one more attempt.

    Observed in practice: the cloud gateway occasionally answers the WebSocket
    upgrade with HTTP 502 while the credential and protocol are fine (8/8 later
    probes succeeded).  Credential and schema errors are not retried.
    """
    from quanta_sim.wallx import WallxError

    if isinstance(error, (ValueError, WallxError)):
        return False
    detail = f"{type(error).__name__}: {error}".lower()
    return any(token in detail for token in (
        "502", "503", "504", "bad gateway", "service unavailable",
        "timeout", "timed out", "connection reset", "temporarily",
    ))


def tool_specs(namespace: str):
    from uni_robot_agent.tools.toolkit import ToolSpec, schema

    return [
        ToolSpec(
            "vla_act",
            "Run WALL-X vision-language-action chunks on the current scene. Use it for a single "
            "continuous manipulation (reach, grasp approach, lift, place) instead of several move "
            "calls. It captures the three cameras itself, so call capture_scene first if you need to "
            "verify state. The returned chunk is executed as a short motion prefix; the environment "
            "remains the authority on task success. In a read-only environment, it previews the "
            "instruction locally. Synthetic simulator images are out of the cloud "
            "model's training distribution, so a successful call verifies the interface, not that the "
            "task was solved.",
            schema({
                "instruction": {"type": "string",
                                "description": "Short imperative sub-task for this chunk, e.g. "
                                               "'move above the tape roll'. Defaults to the episode task."},
                "frames": {"type": "integer", "minimum": 1, "maximum": 32,
                           "description": "How many of the 32 returned rows to execute (default 8)."},
                "continuous": {"type": "boolean",
                               "description": "Chain further chunks with RTC instead of stopping after "
                                              "one chunk. Smoother, but each extra chunk costs another "
                                              "round trip (default false)."},
                "chunks": {"type": "integer", "minimum": 1, "maximum": 8,
                           "description": "How many chunks to run when continuous is true (default 2)."},
            }),
            ("instruction",),
        )
    ]


class VlaTools(ToolProvider):
    """One VLA tool bound to a prepared episode."""

    provider_id = "vla"

    def __init__(self, episode):
        self.episode = episode
        self.calls = []

    def get_tools(self):
        return self._bind()

    def get_declared_tools(self):
        return self._bind()

    def _bind(self):
        from uni_robot_agent.tools.toolkit import bind_tools

        namespace = self.episode.description.metadata.get(
            "skill_namespace", self.episode.description.integration)
        return bind_tools(tool_specs(namespace), provider_id=self.provider_id,
                          handlers={"vla_act": self.vla_act}, invoke=self.episode.invoke)

    # -- execution ----------------------------------------------------------
    def _execute_rows(self, chunk: dict, start: int, count: int,
                      embodiment: str) -> tuple[int, str | None]:
        """Step the environment through ``count`` rows from ``chunk``."""
        from quanta_sim.wallx import api_to_tcp, gripper_max
        from scipy.spatial.transform import Rotation
        from uni_robot_agent.services.environment.contracts import (
            ArmCommand, Pose, PoseCommand, StepRequest,
        )

        horizon = int(chunk["left_ee"]["position"].shape[0])
        limit = gripper_max(embodiment)
        executed = 0
        for index in range(start, min(start + count, horizon)):
            commands = {}
            for side, key in (("left", "left_ee"), ("right", "right_ee")):
                position = chunk[key]["position"][index]
                rpy = chunk[key]["rotation_rpy"][index]
                # The API pose is the bare flange; the simulator commands its TCP site.
                tcp = api_to_tcp(position, rpy)
                rotation = Rotation.from_euler("xyz", rpy)
                commands[side] = ArmCommand(
                    pose=Pose(position=tuple(float(x) for x in tcp),
                              quaternion=tuple(float(x) for x in np.roll(rotation.as_quat(), 1))),
                    gripper=float(np.clip(chunk[key]["gripper"][index] / limit, 0.0, 1.0)),
                )
            try:
                reply_step = self.episode.env.step(StepRequest(
                    command=PoseCommand(arms=commands),
                    expected_state_version=self.episode.state.state_version))
                self.episode.publish(reply_step)
                executed += 1
            except Exception as error:  # noqa: BLE001
                return executed, f"{type(error).__name__}: {str(error)[:200]}"
        return executed, None

    def vla_act(self, instruction: str = "", frames: int = 8,
                continuous: bool = False, chunks: int = 2):
        from uni_robot_agent.tools.scene.perception import snapshot_images
        from uni_robot_agent.tools.toolkit import ToolOutput
        from quanta_sim.wallx import (
            ARMS_ONLY, DEFAULT_EMBODIMENT, WallxClient, WallxError, describe_embodiment,
            shift_chunk, validate_chunk,
        )

        self.episode.require_active()
        instruction = (instruction or self.episode.instruction).strip()
        if not instruction:
            raise RequestRejected("Give WALL-X one non-empty instruction")
        frames = max(1, min(int(frames), 32))
        chunks = 1 if not continuous else max(1, min(int(chunks), 8))
        environment = self.episode.description.environment.metadata
        if environment.get("read_only"):
            return ToolOutput(extra={
                "mode": "preview",
                "instruction": instruction,
                "embodiment": os.environ.get("WALLX_EMBODIMENT") or DEFAULT_EMBODIMENT,
                "normalization": "provided",
                "return_body": dict(ARMS_ONLY),
                "requested_frames": frames,
                "requested_chunks": chunks,
                "cloud_called": False,
                "executed_frames": 0,
                "note": "Live state requires a verified per-arm body-frame transform before inference.",
            })
        if environment.get("physical_hardware"):
            raise RequestRejected("Real WALL-X actions require a verified per-arm body-frame transform")
        mapping = describe_embodiment(os.environ.get("WALLX_EMBODIMENT"))
        if not os.environ.get("WALLX_API_KEY"):
            raise RequestRejected(
                "WALLX_API_KEY is not set in this process, so the WALL-X action model "
                "cannot be called. Save the VLA key with keys_ui.py (port 8891) or "
                "set_keys.py, then start the run through llm_live.py or run_lab.sh vla, "
                "which export it as WALLX_API_KEY.")

        manifest = self.episode.observation()
        attachments = snapshot_images(self.episode.env, manifest,
                                      ("front", "left_wrist", "right_wrist"),
                                      mirror=self.episode.artifact_mirror)
        images = {item.name: _jpeg(item.data) for item in attachments}

        started = time.perf_counter()
        attempts = max(1, int(os.environ.get("WALLX_ATTEMPTS", "3")))
        executed_total = 0
        stop_reason = None
        used_chunks = 0
        timing = []
        metadata = reply = None
        client = None
        for attempt in range(1, attempts + 1):
            # WallxClient resolves the embodiment from WALLX_EMBODIMENT itself,
            # so the tool and the client cannot drift apart.
            client = WallxClient(api_key=os.environ.get("WALLX_API_KEY"))
            try:
                metadata = client.connect()
                break
            except Exception as error:  # noqa: BLE001
                client.close()
                client = None
                # Only the handshake is retried: a model request may have reached
                # the server, and this tool never replays a physical prefix.
                if attempt >= attempts or not _is_transient(error):
                    raise
        if client is None or metadata is None:
            raise RuntimeError("WALL-X handshake failed after retries")
        if (metadata.get("rtc") or {}).get("valid_last_index", 31) < frames:
            frames = int((metadata.get("rtc") or {}).get("valid_last_index", 31)) + 1

        try:
            previous = None
            for chunk_index in range(chunks):
                left, right = _request_state(self.episode)
                rtc = {}
                if previous is not None:
                    rtc = {"use_rtc": True, "inference_delay": 4,
                           "prev_action_chunk": shift_chunk(previous, frames)}
                reply = client.infer(instruction, images, left, right, **rtc)
                chunk = validate_chunk(reply, embodiment=client.embodiment)
                timing.append(reply.raw.get("server_timing"))
                previous = reply.actions
                done, reason = self._execute_rows(chunk, 0, frames, client.embodiment)
                executed_total += done
                used_chunks = chunk_index + 1
                if reason or done < frames:
                    stop_reason = reason or "environment stopped the prefix"
                    break
                if chunk_index + 1 < chunks:
                    # Re-observe before the next chunk: RTC glues the trajectories,
                    # but the images and state must be fresh.
                    manifest = self.episode.observation()
                    attachments = snapshot_images(
                        self.episode.env, manifest,
                        ("front", "left_wrist", "right_wrist"),
                        mirror=self.episode.artifact_mirror)
                    images = {item.name: _jpeg(item.data) for item in attachments}
        except WallxError as error:
            raise RequestRejected(f"{error}{(' — ' + error.hint) if error.hint else ''}")
        finally:
            client.close()
        elapsed = time.perf_counter() - started

        self.calls.append({"instruction": instruction, "executed": executed_total,
                           "chunks": used_chunks, "elapsed_s": round(elapsed, 3),
                           "stop_reason": stop_reason})
        return ToolOutput(extra={
            "instruction": instruction,
            "embodiment": reply.embodiment if reply else client.embodiment,
            "action_horizon": 32,
            "chunks": used_chunks,
            "executed_frames": executed_total,
            "stop_reason": stop_reason,
            "inference_elapsed_s": round(elapsed, 3),
            "server_timing": timing[-1] if timing else None,
            "rtc": (reply.rtc if reply else None),
            "model": metadata.get("model", "<not advertised>"),
            "model_version": metadata.get("model_version", "<not advertised>"),
            "state_version": self.episode.state.state_version,
            "gripper_mapping": mapping,
            "note": "Interface verification: synthetic images are out of the WALL-X training "
                    "distribution, so executed frames do not imply task success.",
        }, images=attachments)
