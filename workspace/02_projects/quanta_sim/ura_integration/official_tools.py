"""URA tools for the official EX001 sync client's single command channel."""
from __future__ import annotations

import os
from urllib.parse import urlsplit

import httpx

from uni_robot_agent.services.environment.contracts import CaptureRequest, EnvironmentState, RequestRejected
from uni_robot_agent.tools.toolkit import ToolOutput, ToolProvider, ToolSpec, bind_tools, schema


ARM = {"type": "string", "enum": ["left", "right"]}
INSTRUCTION = schema({"instruction": {"type": "string", "minLength": 1, "maxLength": 1000}}, ("instruction",))
OBSERVATION_VERSION = {"type": "integer", "minimum": 1}
TOOLS = (
    ToolSpec("move_relative", "Move one arm by the given displacement in the EX001 observation axes (metres, XYZ front, left, up).",
             schema({"arm": ARM, "delta_m": {"type": "array", "items": {"type": "number"},
                                             "minItems": 3, "maxItems": 3}}, ("arm", "delta_m"))),
    ToolSpec("grasp", "Close one gripper by one small step. Verify the resulting grasp in the observation.",
             schema({"arm": ARM}, ("arm",))),
    ToolSpec("release", "Open one gripper by one small step.", schema({"arm": ARM}, ("arm",))),
    ToolSpec("vla_act", "Ask WALL-X for one EX001 sync chunk for a short, concrete manipulation instruction.",
             INSTRUCTION),
    ToolSpec("capture_ex001", "Save the injected EX001 observation locally for replay. Use the observation version "
             "printed with the camera views. This saves the existing frame without requesting a WALL-X prediction.",
             schema({"observation_version": OBSERVATION_VERSION}, ("observation_version",)), readonly=True),
    ToolSpec("preview_vla", "Record a WALL-X prediction with zero action frames. Use the version shown with "
             "the injected official EX001 observation, from the same three views used for the instruction.",
             schema({"instruction": {"type": "string", "minLength": 1, "maxLength": 1000},
                     "observation_version": OBSERVATION_VERSION},
                    ("instruction", "observation_version"))),
    ToolSpec("set_grippers", "Open both G grippers fully or return both openings to zero. Hold both arm poses.",
             schema({"target": {"type": "string", "enum": ["open", "zero"]}}, ("target",))),
)


class OfficialTools(ToolProvider):
    provider_id = "official_ex001"

    def __init__(self, episode, names=None):
        self.episode = episode
        self.names = names
        url = os.environ.get("QUANTA_OFFICIAL_CONTROL_URL", "http://127.0.0.1:8003")
        parsed = urlsplit(url)
        if parsed.scheme != "http" or parsed.hostname != "127.0.0.1" or not parsed.port or \
                parsed.username or parsed.path not in {"", "/"} or parsed.query or parsed.fragment:
            raise ValueError("Official EX001 command URL must be HTTP on 127.0.0.1 with a port")
        self.http = httpx.Client(base_url=url, timeout=95, trust_env=False)

    def get_tools(self):
        specs = [spec for spec in TOOLS if self.names is None or spec.name in self.names]
        return bind_tools(specs, provider_id=self.provider_id, handlers={
            "move_relative": self.move_relative, "grasp": self.grasp, "release": self.release,
            "vla_act": self.vla_act, "capture_ex001": self.capture_ex001, "preview_vla": self.preview_vla,
            "set_grippers": self.set_grippers,
        }, invoke=self.episode.invoke)

    def get_declared_tools(self):
        return self.get_tools()

    def move_relative(self, arm, delta_m):
        return self._action(kind="move_relative", arm=arm, delta_m=delta_m)

    def grasp(self, arm):
        return self._action(kind="grasp", arm=arm)

    def release(self, arm):
        return self._action(kind="release", arm=arm)

    def vla_act(self, instruction):
        return self._action(kind="vla", instruction=instruction)

    def capture_ex001(self, observation_version):
        self.episode.require_active()
        try:
            result = self.http.post("/capture", json={"observation_version": observation_version}).json()
        except (httpx.RequestError, ValueError):
            return ToolOutput(success=False, error="EX001 local capture receipt unavailable")
        if not isinstance(result, dict) or result.get("status") != "capture_saved":
            error = result.get("error") if isinstance(result, dict) else None
            return ToolOutput(success=False, error=error or "EX001 observation could not be saved")
        return ToolOutput(extra=result)

    def preview_vla(self, instruction, observation_version):
        return self._action(kind="preview_vla", instruction=instruction,
                            observation_version=observation_version)

    def set_grippers(self, target):
        return self._action(kind="set_grippers", target=target)

    def _action(self, **command):
        self.episode.require_active()
        try:
            response = self.http.post("/action", json=command)
            result = response.json()
        except httpx.ConnectError as error:
            raise RequestRejected("EX001 relay is unavailable") from error
        except (httpx.RequestError, ValueError):
            return ToolOutput(success=False, error="EX001 command receipt unavailable; stop this task",
                              extra={"execution_status": "unknown"})
        if result.get("status") == "prediction_validated":
            return ToolOutput(extra=result)
        if result.get("status") != "client_completed":
            return ToolOutput(success=False, error=result.get("error", "EX001 action was not confirmed"),
                              extra={"execution_status": result.get("status", "unknown")})
        if command["kind"] == "set_grippers":
            return ToolOutput(extra=result)
        try:
            observation = self.episode.env.capture(CaptureRequest(high_resolution=False))
            self.episode.latest_snapshot = observation
            self.episode.state = EnvironmentState.model_validate(observation["state"])
        except Exception:  # A failed camera read doesn't invalidate the execution receipt.
            result["observation_refreshed"] = False
        else:
            result["observation_refreshed"] = True
        return ToolOutput(extra=result)

    def close(self):
        if self.http.is_closed:
            return
        try:
            self.http.post("/stop", timeout=3)
        except httpx.RequestError:
            pass
        finally:
            self.http.close()
