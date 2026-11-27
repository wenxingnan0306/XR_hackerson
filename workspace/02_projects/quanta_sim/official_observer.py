"""Present the official Client's retained observations as a native URA episode."""
from __future__ import annotations

import base64
import io
import time
from contextlib import contextmanager

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from planner_stream import CAMERAS
from official_state import gripper_opening
from uni_robot_agent.artifacts.store import ArtifactStore
from uni_robot_agent.services.environment.contracts import (
    ArmDescription, CameraDescription, EnvironmentDescription, EnvironmentState, EpisodeInfo, RequestRejected,
)
from uni_robot_agent.services.environment.owner import OwnedAdapter
from uni_robot_agent.services.environment.routes import build_router
from uni_robot_agent.services.environment.service import EnvironmentService
from uni_robot_agent.services.environment.snapshots import CameraFrame, CapturedObservation
from uni_robot_agent.services.hosting import HttpServer, create_app


class OfficialObservations:
    def __init__(self, control, task, episode_id):
        self.control, self.task, self.episode_id = control, task, episode_id
        self.ended = False
        self.description = EnvironmentDescription(
            arms=[ArmDescription(name=side, control_frame=f"ex001_{side}_ee", rotation_radius_m=0.12,
                                 grasp_site_description="Official EX001 bare flange", control=None)
                  for side in ("left", "right")],
            cameras=[CameraDescription(name=camera, role="scene" if camera == "front" else "wrist",
                                       has_depth=False, has_calibration=False) for camera in CAMERAS],
            control_frequency_hz=1 / 0.0337, max_episode_steps=2400,
            metadata={"physical_hardware": True, "read_only": True, "official_client": True},
        )

    def episode_identity(self):
        return self.task, {"read_only": True, "skill_namespace": "quanta_real"}

    def read_state(self):
        observation, version, steps = self.control.latest()
        return self._state(observation, version, steps)

    def _state(self, observation, version, steps):
        arms = {}
        extras = observation.get("extra_state", {})
        for index, side in enumerate(("left", "right"), start=1):
            actual = observation["state"][f"{side}_ee"]
            rotation = Rotation.from_euler("xyz", actual["rotation_rpy"]).as_quat(scalar_first=True)
            raw_gripper = float(actual["gripper"])
            grip = gripper_opening(raw_gripper)
            arms[side] = {"control_pose": {"position": [float(x) for x in actual["position"]], "quaternion": rotation.tolist()},
                          "joints": [float(x) for x in extras.get(f"follow{index}_joints", [])],
                          "gripper": grip, "gripper_command": grip, "metadata": {"raw_ex001_gripper": raw_gripper}}
        return EnvironmentState(arms=arms, state_version=version, native_steps=steps, ended=self.ended)

    def capture(self, cameras=None, *, high_resolution=False):
        observation, version, steps = self.control.latest()
        frames = {}
        for camera in cameras or CAMERAS:
            data = observation["images"][camera]
            if isinstance(data, str):
                data = base64.b64decode(data.split(",", 1)[-1])
            with Image.open(io.BytesIO(data)) as source:
                frames[camera] = CameraFrame(rgb=np.asarray(source.convert("RGB")))
        state = self._state(observation, version, steps)
        return CapturedObservation(self.episode_id, version, time.time(), state.model_dump(mode="json"),
                                   frames, terminated=self.ended)

    def validate_commands(self, *_):
        raise RequestRejected("Use the official EX001 action tools for motion")

    def finish(self, reason, status=None):
        self.ended = True
        return {"task_success": None, "score": None, "reason": reason,
                "native_steps": self.control.latest()[2]}

    def close(self):
        pass


@contextmanager
def observation_environment(control, task, episode_id, output):
    output.mkdir(parents=True, exist_ok=True)
    adapter = OwnedAdapter(lambda: OfficialObservations(control, task, episode_id))
    store = ArtifactStore(output / "artifacts")
    _, metadata = adapter.episode_identity()
    info = EpisodeInfo(episode_id=episode_id, task=task, integration="quanta_real",
                       environment=adapter.description, metadata=metadata,
                       capabilities=["published_observations"])
    service = EnvironmentService(adapter, info, store)
    try:
        service.initialize()
        server = HttpServer(create_app(build_router(service)))
        server.start_background()
        try:
            yield server.url
        finally:
            server.stop()
    finally:
        service.close()
