"""Offline checks for the task console's planner proxy and observation bridge."""
from __future__ import annotations

import io
import json
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np
from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse, StreamingResponse
from fastapi.testclient import TestClient
from PIL import Image

from planner_stream import OBSERVATION_MARKER, make_planner_app
from harness_bridge import WallxLog
from uni_robot_agent.services.environment.client import EnvironmentClient
from uni_robot_agent.services.environment.contracts import CaptureRequest
from uni_robot_agent.services.hosting import HttpServer


def jpeg(color=(40, 90, 160)):
    stream = io.BytesIO()
    Image.new("RGB", (16, 12), color).save(stream, format="JPEG")
    return stream.getvalue()


def observation(version=3, images=True):
    arms = {}
    for side, x in (("left", 0.1), ("right", -0.1)):
        arms[f"{side}_ee"] = {"position": [x, 0.2, 0.3],
                              "rotation_rpy": [0.0, 0.0, 0.0],
                              "gripper": 0.004}
    payload = {"state": arms, "extra_state": {"follow1_joints": [0.0] * 6,
                                              "follow2_joints": [0.0] * 6}}
    if images:
        payload["images"] = {"front": jpeg(), "left_wrist": jpeg((10, 10, 10)),
                             "right_wrist": jpeg((200, 200, 200))}
    return payload


class FakeControl:
    def __init__(self, payload="default"):
        self.payload = observation() if payload == "default" else payload
        self.version = 7
        self.completed = 4

    def latest(self):
        return self.payload, self.version, self.completed


class Upstream:
    """Collect forwarded requests and answer in the requested wire format."""

    def __init__(self, stream: bool, tool: bool = False):
        self.requests: list[dict] = []
        self.stream = stream
        self.tool = tool
        self.app = FastAPI()

        def output():
            if self.tool:
                return [{"type": "function_call", "name": "finish", "call_id": "call_1",
                         "arguments": "{}", "status": "completed"}]
            return [{"type": "message", "role": "assistant",
                     "content": [{"type": "output_text", "text": "Lifting the block."}]}]

        @self.app.post("/v1/responses")
        async def responses(request: Request):
            self.requests.append(await request.json())
            if self.stream:
                async def events():
                    if self.tool:
                        yield (b'data: {"type":"response.output_item.added","item":'
                               b'{"type":"function_call","name":"finish","call_id":"call_1"}}\n\n')
                    else:
                        yield b'data: {"type":"response.output_text.delta","delta":"Moving left arm."}\n\n'
                    completed = {"output": output()}
                    yield ('data: ' + json.dumps({"type": "response.completed",
                                                  "response": completed}) + "\n\n").encode()
                return StreamingResponse(events(), media_type="text/event-stream")
            return JSONResponse({"id": "resp_1", "output": output()})


class PlannerProxyTests(unittest.TestCase):
    def start(self, upstream):
        self.server = HttpServer(upstream.app, "127.0.0.1", 0)
        self.server.start_background()
        self.addCleanup(self.server.stop)
        return self.server.url + "/v1/responses"

    def client(self, control, upstream, *, mode="test", vision=True):
        self.directory = Path(tempfile.mkdtemp())
        app = make_planner_app(control, key="test-key", directory=self.directory,
                               mode=mode, vision=vision, upstream=upstream)
        self.http = TestClient(app)
        self.addCleanup(self.http.close)
        return self.directory

    def test_attaches_one_fresh_observation_and_replaces_the_old_one(self):
        upstream = Upstream(stream=False)
        control = FakeControl()
        self.client(control, self.start(upstream))
        history = [{"role": "user", "content": [{"type": "input_text", "text": "Pick the block."}]}]

        first = self.http.post("/v1/responses", json={"input": history, "stream": False})
        self.assertEqual(first.status_code, 200)
        self.assertEqual(first.json()["output"][0]["content"][0]["text"], "Lifting the block.")
        forwarded = upstream.requests[-1]["input"]
        self.assertEqual(forwarded[-1]["role"], "user")
        parts = forwarded[-1]["content"]
        self.assertTrue(parts[0]["text"].startswith(f"{OBSERVATION_MARKER}{control.version}."))
        self.assertEqual(sum(part.get("type") == "input_image" for part in parts), 3)
        self.assertEqual([part["text"] for part in parts if part.get("type") == "input_text"][1:],
                         ["front", "left_wrist", "right_wrist"])

        # The next turn forwards the prior injected observation in history again.
        control.version = 8
        second = self.http.post("/v1/responses", json={"input": [*forwarded,
            {"type": "function_call", "name": "move_relative", "call_id": "c1", "arguments": "{}"},
            {"type": "function_call_output", "call_id": "c1", "output": "done"}], "stream": False})
        self.assertEqual(second.status_code, 200)
        forwarded = upstream.requests[-1]["input"]
        markers = [part["text"] for item in forwarded for part in item.get("content") or ()
                   if isinstance(part, dict) and isinstance(part.get("text"), str)
                   and part["text"].startswith(OBSERVATION_MARKER)]
        self.assertEqual(len(markers), 1)
        self.assertTrue(markers[0].startswith(f"{OBSERVATION_MARKER}8."))
        self.assertEqual(len(forwarded), 5)
        self.assertIn("call finish now", forwarded[-1]["content"][0]["text"])

        log = (self.directory / "agent_live.jsonl").read_text(encoding="utf-8").splitlines()
        self.assertEqual([json.loads(line)["text"] for line in log],
                         ["Lifting the block."] * 2)

    def test_streamed_text_is_logged_from_deltas(self):
        upstream = Upstream(stream=True)
        self.client(FakeControl(), self.start(upstream))
        response = self.http.post("/v1/responses", json={"input": [], "stream": True})
        self.assertEqual(response.status_code, 200)
        self.assertIn("Moving left arm.", response.text)
        log = (self.directory / "agent_live.jsonl").read_text(encoding="utf-8").splitlines()
        self.assertEqual([json.loads(line)["text"] for line in log], ["Moving left arm."])

    def test_turn_log_records_model_and_effort(self):
        upstream = Upstream(stream=False)
        self.client(FakeControl(), self.start(upstream))
        self.http.post("/v1/responses", json={"input": [], "stream": False,
                                              "model": "gpt-5",
                                              "reasoning": {"effort": "medium"}})
        record = json.loads((self.directory / "agent_turns.jsonl").read_text(
            encoding="utf-8").splitlines()[0])
        self.assertEqual(record["model"], "gpt-5")
        self.assertEqual(record["effort"], "medium")
        self.assertEqual(record["turn"], 1)
        self.assertTrue(record["tool_called"] is False)
        self.assertEqual(upstream.requests[-1]["reasoning"]["effort"], "medium")

    def test_unchanged_observation_is_not_reinjected(self):
        upstream = Upstream(stream=False, tool=True)
        control = FakeControl()
        self.client(control, self.start(upstream))
        self.http.post("/v1/responses", json={"input": [], "stream": False})
        first = upstream.requests[-1]["input"]
        assistant = {"type": "function_call", "name": "finish", "call_id": "c1", "arguments": "{}"}
        self.http.post("/v1/responses", json={"input": [*first, assistant], "stream": False})
        self.assertEqual(upstream.requests[-1]["input"], [*first, assistant])

    def test_text_only_reply_is_nudged_towards_a_tool_call(self):
        upstream = Upstream(stream=False)
        self.client(FakeControl(), self.start(upstream))
        self.http.post("/v1/responses", json={"input": [], "stream": False})
        first = upstream.requests[-1]["input"]
        assistant = {"role": "assistant", "content": [{"type": "output_text", "text": "done"}]}
        self.http.post("/v1/responses", json={"input": [*first, assistant], "stream": False})
        texts = [part["text"] for item in upstream.requests[-1]["input"]
                 for part in item.get("content") or () if isinstance(part, dict) and part.get("text")]
        self.assertTrue(any("call finish now" in text for text in texts))
        self.assertFalse(any("call finish now" in part["text"] for item in first
                             for part in item.get("content") or () if isinstance(part, dict)
                             and part.get("text")))

    def test_tool_call_reply_is_not_nudged(self):
        upstream = Upstream(stream=False, tool=True)
        self.client(FakeControl(), self.start(upstream))
        self.http.post("/v1/responses", json={"input": [], "stream": False})
        first = upstream.requests[-1]["input"]
        assistant = {"type": "function_call", "name": "finish", "call_id": "c9", "arguments": "{}"}
        self.http.post("/v1/responses", json={"input": [*first, assistant], "stream": False})
        texts = [part["text"] for item in upstream.requests[-1]["input"]
                 for part in item.get("content") or () if isinstance(part, dict) and part.get("text")]
        self.assertFalse(any("call finish now" in text for text in texts))

    def test_operator_lines_reach_test_mode_once_and_never_final_mode(self):
        upstream = Upstream(stream=False)
        self.client(FakeControl(), self.start(upstream), mode="test")
        operator = self.directory / "operator.jsonl"
        operator.write_text(json.dumps("go slower", ensure_ascii=False) + "\n", encoding="utf-8")

        self.http.post("/v1/responses", json={"input": [], "stream": False})
        forwarded = upstream.requests[-1]["input"]
        first = [part["text"] for item in forwarded for part in item.get("content") or ()
                 if isinstance(part, dict) and part.get("text")]
        self.assertIn("Operator instruction: go slower", first)

        self.http.post("/v1/responses", json={"input": forwarded, "stream": False})
        forwarded = upstream.requests[-1]["input"]
        texts = [part["text"] for item in forwarded for part in item.get("content") or ()
                 if isinstance(part, dict) and part.get("text")]
        self.assertEqual(sum("go slower" in text for text in texts), 1)

        with operator.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps("stop", ensure_ascii=False) + "\n")
        self.http.post("/v1/responses", json={"input": forwarded, "stream": False})
        texts = [part["text"] for item in upstream.requests[-1]["input"]
                 for part in item.get("content") or () if isinstance(part, dict) and part.get("text")]
        self.assertEqual(sum("stop" in text for text in texts), 1)
        self.assertEqual(sum("go slower" in text for text in texts), 1)

    def test_final_mode_ignores_operator_lines(self):
        upstream = Upstream(stream=False)
        self.client(FakeControl(), self.start(upstream), mode="final")
        (self.directory / "operator.jsonl").write_text(json.dumps("go slower") + "\n",
                                                       encoding="utf-8")
        self.http.post("/v1/responses", json={"input": [], "stream": False})
        texts = [part["text"] for item in upstream.requests[-1]["input"]
                 for part in item.get("content") or () if isinstance(part, dict) and part.get("text")]
        self.assertFalse(any("Operator instruction" in text for text in texts))

    def test_vision_off_removes_history_images(self):
        upstream = Upstream(stream=False)
        self.client(FakeControl(), self.start(upstream), vision=False)
        history = [{"role": "user", "content": [
            {"type": "input_text", "text": "look"},
            {"type": "input_image", "image_url": "data:image/jpeg;base64,AAAA"}]}]
        self.http.post("/v1/responses", json={"input": history, "stream": False})
        self.assertEqual(upstream.requests[-1]["input"],
                         [{"role": "user", "content": [{"type": "input_text", "text": "look"}]}])

    def test_control_observation_missing_keeps_history(self):
        upstream = Upstream(stream=False)
        self.client(FakeControl(payload=None), self.start(upstream))
        history = [{"role": "user", "content": [{"type": "input_text", "text": "Pick."}]}]
        self.http.post("/v1/responses", json={"input": history, "stream": False})
        self.assertEqual(upstream.requests[-1]["input"], history)


class OfficialObserverTests(unittest.TestCase):
    def test_observer_serves_measured_state_and_cameras(self):
        from official_observer import observation_environment
        directory = Path(tempfile.mkdtemp())
        control = FakeControl()
        with observation_environment(control, "wave", "episode-1", directory) as url:
            client = EnvironmentClient(url, timeout_s=5)
            self.addCleanup(client.close)
            info = client.connect()
            self.assertEqual(info.integration, "quanta_real")
            self.assertEqual(info.metadata["read_only"], True)
            self.assertEqual([arm.name for arm in info.environment.arms], ["left", "right"])
            self.assertEqual([camera.name for camera in info.environment.cameras],
                             ["front", "left_wrist", "right_wrist"])
            capture = client.capture(CaptureRequest(cameras=["front", "left_wrist"],
                                                    high_resolution=False))
            self.assertEqual(set(capture["cameras"]), {"front", "left_wrist"})
            self.assertEqual(capture["state_version"], control.version)
            self.assertAlmostEqual(capture["state"]["arms"]["left"]["gripper"], 0.004 / 1.526)
            self.assertEqual(capture["state"]["arms"]["left"]["joints"], [0.0] * 6)
            self.assertEqual(capture["cameras"]["front"]["image_size"], [12, 16])
            image = client.artifact_bytes(capture["cameras"]["front"]["rgb"]["artifact_id"])
            self.assertTrue(image.startswith(b"\x89PNG"))
            with Image.open(io.BytesIO(image)) as frame:
                self.assertEqual(frame.size, (16, 12))


class WallxLogTests(unittest.TestCase):
    def payload(self):
        return {
            "embodiment": "quanta_x1_pro/gripper-g",
            "normalization": "provided",
            "instruction": "把螺丝套装放进 A 篮",
            "return_body": {"car_pose": False, "head_pose": False, "lift": False},
            "observation": {
                "images": {"front": jpeg(), "left_wrist": jpeg((9, 9, 9)),
                           "right_wrist": jpeg((180, 180, 180))},
                "state": {"left_ee": {"position": [0.3, 0.0, 0.4],
                                      "rotation_rpy": [0.0, 1.2, 0.0], "gripper": 0.004},
                          "right_ee": {"position": [-0.3, 0.0, 0.4],
                                       "rotation_rpy": [0.0, 1.2, 0.0], "gripper": 0.0}},
                "extra_state": {"follow1_joints": [0.0] * 6,
                                "follow2_joints": [0.1] * 6},
            },
        }

    def reply(self):
        block = {"position": [[0.3, 0.0, 0.4]] * 32,
                 "rotation_rpy": [[0.0, 1.2, 0.0]] * 32,
                 "gripper": [0.0] * 32}
        return {"embodiment": "quanta_x1_pro/gripper-g",
                "actions": {"left_ee": block, "right_ee": block}}

    def test_records_payload_images_and_reply_summary(self):
        root = Path(tempfile.mkdtemp()) / "wallx"
        log = WallxLog(root)
        log.record(self.payload(), self.reply(), kind="agent_vla", elapsed_s=0.25)
        record = json.loads((root / "calls.jsonl").read_text(encoding="utf-8").splitlines()[0])
        self.assertEqual(record["kind"], "agent_vla")
        self.assertEqual(record["instruction"], "把螺丝套装放进 A 篮")
        self.assertFalse(record["depth_sent"])
        self.assertEqual(record["state_keys"], ["left_ee", "right_ee"])
        self.assertEqual(record["extra_state_keys"], ["follow1_joints", "follow2_joints"])
        self.assertEqual(record["images"]["front"]["size"], [16, 12])
        self.assertIn("00001/front.jpg", record["images"]["front"]["file"])
        self.assertTrue((root / "00001" / "front.jpg").exists())
        self.assertEqual(record["reply"]["rows"], {"left_ee": 32, "right_ee": 32})
        self.assertAlmostEqual(record["reply"]["gripper_first"]["left_ee"], 0.0)
        self.assertEqual(record["latency_ms"], 250.0)

    def test_result_and_observation_calls_do_not_store_frames(self):
        root = Path(tempfile.mkdtemp()) / "wallx"
        log = WallxLog(root)
        log.record(self.payload(), {"error": "bad"}, kind="observation", elapsed_s=0.1)
        log.record(self.payload(), {"error": "bad"}, kind="preview", elapsed_s=0.2)
        lines = [json.loads(line) for line in
                 (root / "calls.jsonl").read_text(encoding="utf-8").splitlines()]
        self.assertEqual([entry["index"] for entry in lines], [1, 2])
        self.assertNotIn("file", lines[0]["images"]["front"])
        self.assertFalse((root / "00001").exists())
        self.assertIn("file", lines[1]["images"]["front"])
        self.assertEqual(lines[0]["reply"], {"error": "bad"})


class JointSamplerTests(unittest.TestCase):
    def test_samples_are_incremental_rounded_and_rate_limited(self):
        import time as _time
        from types import SimpleNamespace

        from quanta_sim.server import JointSampler

        class Arm:
            def get_joint_states(self, timeout=None):
                return SimpleNamespace(position=[0.123456] * 6, velocity=[0.01] * 6,
                                       effort=[-6.789123] * 6)

        class Gripper:
            def get_position(self, timeout=None):
                return SimpleNamespace(position=0.08297)

        robot = SimpleNamespace(left_arm=Arm(), right_arm=Arm(),
                                left_gripper=Gripper(), right_gripper=Gripper())
        backend = SimpleNamespace(robot=robot)
        sampler = JointSampler(backend, hz=50, window_s=10, idle_s=2)
        self.addCleanup(sampler.close)
        sampler.touch()
        deadline = _time.monotonic() + 3
        while sampler.seq < 4 and _time.monotonic() < deadline:
            _time.sleep(0.02)
        self.assertGreaterEqual(sampler.seq, 4)
        first = sampler.since(0, limit=10)
        self.assertGreaterEqual(len(first), 4)
        sample = first[-1]
        self.assertEqual(sample["L"]["p"], [0.1235] * 6)
        self.assertEqual(sample["L"]["e"], [-6.789] * 6)
        self.assertEqual(sample["L"]["g"], 0.083)
        self.assertGreaterEqual(sampler.measured_hz, 1)
        self.assertEqual(sampler.since(sample["s"]), [])
        sampler.close()
        deadline = _time.monotonic() + 2
        while sampler.thread is not None and _time.monotonic() < deadline:
            _time.sleep(0.05)
        self.assertIsNone(sampler.thread)


class TaskConsoleTests(unittest.TestCase):
    def setUp(self):
        from task_console import Tasks, make_app

        self.root = Path(tempfile.mkdtemp())
        self.hosts = self.root / "known_hosts"
        self.hosts.write_text("", encoding="utf-8")
        self.tasks = Tasks(self.root, "127.0.0.1", "ws://127.0.0.1:8002", str(self.hosts))
        self.http = TestClient(make_app(self.tasks))
        self.addCleanup(self.http.close)

    def request(self, **overrides):
        payload = {"instruction": "把桌面螺丝套装放进 A 篮", "mode": "final",
                   "skill_writing": False, "provider": "deepseek", "planner": "d",
                   "wallx": "w", "robot_password": "p"}
        payload.update(overrides)
        return payload

    def test_page_and_initial_state(self):
        page = self.http.get("/task")
        self.assertEqual(page.status_code, 200)
        self.assertIn("自测版", page.text)
        self.assertIn("终测版", page.text)
        self.assertEqual(self.http.get("/api/task").json(),
                         {"status": "idle", "configured": False})

    def test_first_start_requires_all_credentials(self):
        response = self.http.post("/api/task", json=self.request(planner="", wallx="", robot_password=""))
        self.assertEqual(response.status_code, 422)

    def test_failed_connection_reports_error_and_keeps_credentials(self):
        response = self.http.post("/api/task", json=self.request())
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json()["status"], "starting")
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            state = self.http.get("/api/task").json()
            if state["status"] in {"error", "completed"}:
                break
            time.sleep(0.1)
        self.assertEqual(state["status"], "error")
        self.assertIn("Error", state["error"])
        self.assertTrue(state["configured"])
        self.assertNotIn("planner_keys", str(state))
        self.assertNotIn("'w'", str(state))
        self.assertNotIn("robot_password", str(state))
        self.assertEqual(self.http.post("/api/task/stop", json={}).status_code, 409)

    def test_console_serves_live_frames_and_wallx_manifest(self):
        self.tasks.current = {"id": "run1", "status": "running", "mode": "test"}
        control = self.root / "control" / "run1"
        (control / "live").mkdir(parents=True)
        (control / "live" / "front.jpg").write_bytes(b"\xff\xd8front-frame")
        (control / "live" / "state.json").write_text(json.dumps({
            "state_version": 9, "arms": {"left": {"joints": [0.0] * 6}},
            "extra_state_keys": ["follow1_joints"], "cameras_have_depth": False}),
            encoding="utf-8")
        image = jpeg()
        (control / "wallx" / "00001").mkdir(parents=True)
        (control / "wallx" / "00001" / "front.jpg").write_bytes(image)
        manifest = {"index": 1, "time": 1.0, "kind": "agent_vla", "instruction": "wave",
                    "depth_sent": False, "state_keys": ["left_ee", "right_ee"],
                    "extra_state_keys": ["follow1_joints"],
                    "images": {"front": {"bytes": len(image), "size": [12, 16],
                                         "file": "00001/front.jpg"}},
                    "reply": {"rows": {"left_ee": 32}, "gripper_first": {"left_ee": 0.0}}}
        (control / "wallx" / "calls.jsonl").write_text(json.dumps(manifest) + "\n",
                                                       encoding="utf-8")

        frame = self.http.get("/api/task/frame/front.jpg")
        self.assertEqual(frame.status_code, 200)
        self.assertEqual(frame.content, b"\xff\xd8front-frame")
        self.assertEqual(self.http.get("/api/task/frame/right_wrist.jpg").status_code, 404)

        entries = self.http.get("/api/task/wallx").json()
        self.assertEqual(len(entries), 1)
        self.assertEqual(entries[0]["images"]["front"]["url"], "/api/task/wallx/1/front.jpg")
        served = self.http.get(entries[0]["images"]["front"]["url"])
        self.assertEqual(served.content, image)
        self.assertEqual(self.http.get("/api/task/wallx/1/left_wrist.jpg").status_code, 404)

        state = self.http.get("/api/task").json()
        self.assertEqual(state["live"]["state_version"], 9)
        self.assertTrue(state["has_frames"])
        self.assertEqual(state["wallx_calls"], 1)

    def test_page_embeds_live_cameras_and_wallx_panel(self):
        page = self.http.get("/task").text
        for token in ('id="cam-front"', 'id="cam-left_wrist"', 'id="cam-right_wrist"',
                      'data-panel="wallx"', '/api/task/live.mjpg', '/api/task/wallx'):
            self.assertIn(token, page)

    def test_telemetry_endpoint_reports_joints_and_system(self):
        self.tasks.current = {"id": "run3", "status": "running", "mode": "final"}
        control = self.root / "control" / "run3"
        (control / "live").mkdir(parents=True)
        (control / "live" / "state.json").write_text(json.dumps({
            "state_version": 4, "native_steps": 9,
            "arms": {"left": {"joints": [0.1] * 6}, "right": {"joints": [0.2] * 6}},
            "motors": {"left": {"current": [1.5] * 6, "deviation": [0.01] * 6,
                                "external_torque": [0.4] * 6}}}), encoding="utf-8")

        observed = {}

        class FakeResponse:
            status_code = 200

            def json(self):
                return {"available": True,
                        "arms": {"left": {"names": ["j1", "j2", "j3", "j4", "j5", "j6"],
                                          "position": [0.1] * 6, "velocity": [0.0] * 6,
                                          "effort": [-6.8] * 6, "gripper_raw": 0.02}},
                        "system": {"battery_percent": 64.0, "cpu_percent": 24.0,
                                   "memory_mb": 8022.0, "core_temp_celsius": 82.0}}

        import task_console

        original = task_console.httpx.get
        task_console.httpx.get = lambda *args, **kwargs: observed.setdefault("called", FakeResponse())
        self.addCleanup(setattr, task_console.httpx, "get", original)
        self.tasks.observe_url = "http://127.0.0.1:18840"

        data = self.http.get("/api/task/telemetry").json()
        self.assertEqual(data["task"]["state_version"], 4)
        self.assertEqual(data["system"]["system"]["core_temp_celsius"], 82.0)
        self.assertEqual(len(data["samples"]), 1)
        self.assertEqual(data["samples"][0]["arms"]["left"]["position"], [0.1] * 6)
        self.assertFalse(data["calibration"]["available"])

        second = self.http.get("/api/task/telemetry").json()
        self.assertEqual(len(second["samples"]), 1)
        self.assertIn("called", observed)

    def test_joint_samples_proxy_returns_observe_payload(self):
        import task_console

        self.tasks.observe_url = "http://127.0.0.1:18840"

        class FakeResponse:
            status_code = 200

            def json(self):
                return {"available": True, "hz": 20.0, "seq": 7, "missed": 0,
                        "samples": [{"s": 7, "t": 1.0, "L": {"p": [0.1] * 6}}]}

        calls = []

        def fake_get(url, **kwargs):
            calls.append((url, kwargs.get("params")))
            return FakeResponse()

        original = task_console.httpx.get
        task_console.httpx.get = fake_get
        self.addCleanup(setattr, task_console.httpx, "get", original)

        data = self.http.get("/api/task/telemetry/joints?since=5").json()
        self.assertEqual(data["samples"][0]["s"], 7)
        self.assertEqual(calls[0][0], "http://127.0.0.1:18840/telemetry/joints")
        self.assertEqual(calls[0][1], {"since": 5, "limit": 4096})

    def test_joint_sampler_backs_off_when_calls_are_slow(self):
        import time as _time
        from types import SimpleNamespace

        from quanta_sim.server import JointSampler

        class SlowArm:
            def get_joint_states(self, timeout=None):
                _time.sleep(0.12)
                return SimpleNamespace(position=[0.0] * 6, velocity=[0.0] * 6,
                                       effort=[0.0] * 6)

        robot = SimpleNamespace(left_arm=SlowArm(), right_arm=SlowArm(),
                                left_gripper=None, right_gripper=None)
        sampler = JointSampler(SimpleNamespace(robot=robot), hz=20, window_s=10, idle_s=2)
        self.addCleanup(sampler.close)
        sampler.touch()
        _time.sleep(1.2)
        # Each sample is two serial 120 ms calls, so the adaptive delay (4x call
        # time) must keep the loop far below the requested 20 Hz and never queue.
        self.assertGreaterEqual(sampler.seq, 1)
        self.assertLess(sampler.seq, 6)
        self.assertGreater(sampler.last_call_s, 0.2)
        self.assertLess(sampler.measured_hz, 6)

    def test_model_settings_reach_the_agent_command(self):
        from types import SimpleNamespace

        from task_console import agent_command

        options = SimpleNamespace(reasoning_effort="high", max_turns=7, model="deepseek-pro")
        cli = agent_command(8002, "/agent-x", "/runs", "/runs/control/x", "test", False, options)
        self.assertEqual(cli[cli.index("--reasoning-effort") + 1], "high")
        self.assertEqual(cli[cli.index("--max-turns") + 1], "7")
        self.assertEqual(cli[cli.index("--model") + 1], "deepseek-pro")
        self.assertEqual(cli[cli.index("--planner-base-url") + 1], "https://api.deepseek.com/v1")
        self.assertEqual(cli[cli.index("--provider") + 1], "deepseek")
        self.assertNotIn("--skill-writing", cli)

        default = agent_command(8002, "/agent-x", "/runs", "/runs/control/x", "final", True)
        self.assertEqual(default[default.index("--reasoning-effort") + 1], "low")
        self.assertEqual(default[default.index("--max-turns") + 1], "32")
        self.assertEqual(default[default.index("--model") + 1], "deepseek-flash")
        self.assertIn("--skill-writing", default)

        openai = agent_command(8002, "/agent-x", "/runs", "/runs/control/x", "final", False,
                               None, provider="openai", model="gpt-5", effort="medium")
        self.assertEqual(openai[openai.index("--planner-base-url") + 1], "https://api.openai.com/v1")
        self.assertEqual(openai[openai.index("--model") + 1], "gpt-5")
        self.assertEqual(openai[openai.index("--reasoning-effort") + 1], "medium")

    def test_effort_is_clamped_per_provider(self):
        from task_console import normalize_effort

        self.assertEqual(normalize_effort("deepseek", "max"), "max")
        self.assertEqual(normalize_effort("openai", "max"), "high")
        self.assertEqual(normalize_effort("openai", "xhigh"), "high")
        self.assertEqual(normalize_effort("openai", "none"), "minimal")
        self.assertEqual(normalize_effort("openai", "medium"), "medium")

    def test_steering_only_in_test_mode_while_running(self):
        from fastapi import HTTPException

        self.tasks.credentials = {"deepseek": "d", "wallx": "w", "robot_password": "p"}
        self.tasks.current = {"id": "abc", "status": "running", "mode": "final"}
        (self.root / "control" / "abc").mkdir(parents=True)
        with self.assertRaises(HTTPException) as final:
            self.tasks.steer("go slower")
        self.assertEqual(final.exception.status_code, 409)

        self.tasks.current["mode"] = "test"
        self.tasks.steer("go slower")
        lines = (self.root / "control" / "abc" / "operator.jsonl").read_text(
            encoding="utf-8").splitlines()
        self.assertEqual([json.loads(line) for line in lines], ["go slower"])


if __name__ == "__main__":
    unittest.main()
