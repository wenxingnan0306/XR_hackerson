import json
import os
import time
import unittest
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

import harness_bridge as bridge
from e27_vla_review import logged_observation
from official_control import OfficialControl, control_server, direct_prediction
from ura_integration.official_tools import OfficialTools


BODY = "quanta_x1_pro/gripper-g"
HANDSHAKE = {"action_horizon": 32}
POSE = {"position": [0.3, 0.1, 0.9], "rotation_rpy": [0, 0, 0], "gripper": 0.6}
REQUEST = {"embodiment": BODY, "instruction": "original instruction", "normalization": "provided",
           "observation": {"state": {"left_ee": POSE, "right_ee": POSE}}}


def prediction():
    return direct_prediction({"kind": "move_relative", "arm": "right", "delta_m": [0.0, 0.0, 0.1]},
                             REQUEST, horizon=bridge.HORIZON, gripper_max=bridge.GRIPPER_MAX[BODY])


class ReplaySocket:
    def __init__(self, incoming):
        self.incoming = deque(bridge.pack(item) for item in incoming)
        self.sent = []
        self.closed = None

    def recv(self, timeout=None):
        return self.incoming.popleft()

    def send(self, payload):
        self.sent.append(bridge.unpack(payload))

    def close(self, code, reason):
        self.closed = (code, reason)


class OfficialPreviewTests(unittest.TestCase):
    def start(self, control, api, robot, log_dir, executor):
        with patch("websockets.sync.client.connect", return_value=nullcontext(api)), patch(
            "websockets.sync.server.serve", side_effect=lambda handler, *args, **kwargs: handler,
        ):
            handler, state = bridge.make_server(
                host="127.0.0.1", port=0, mode="passthrough", api_url="ws://mock",
                api_key="mock", limits=bridge.ClampLimits(), record_dir=None, max_chunks=None,
                control=control, wallx_dir=log_dir,
            )
            # The imported connect function above is captured by the handler.
            runner = executor.submit(handler, robot)
        deadline = time.monotonic() + 2
        while not control.status()["observation_ready"] and time.monotonic() < deadline:
            time.sleep(0.001)
        self.assertTrue(control.status()["observation_ready"])
        return runner, state

    def test_repeated_previews_stay_on_same_observation_and_never_dispatch(self):
        control = OfficialControl(idle_timeout=2, action_timeout=2)
        api = ReplaySocket([HANDSHAKE, prediction(), prediction()])
        robot = ReplaySocket([REQUEST])
        with TemporaryDirectory() as directory, ThreadPoolExecutor(max_workers=1) as executor:
            root = Path(directory)
            future, state = self.start(control, api, robot, root, executor)
            try:
                stale = control.submit({"kind": "preview_vla", "instruction": "old", "observation_version": 2})
                self.assertEqual(stale["status"], "not_started")
                receipts = [
                    control.submit({"kind": "preview_vla", "instruction": text, "observation_version": 1})
                    for text in ("approach the seated bulb", "turn the bulb around the socket axis")
                ]
                self.assertEqual([receipt["wallx_log_index"] for receipt in receipts], [1, 2])
                for receipt in receipts:
                    self.assertEqual(receipt["status"], "prediction_validated")
                    self.assertEqual(receipt["client_action_frames"], 0)
                    self.assertEqual(receipt["observation_version"], 1)
                    self.assertEqual(receipt["session_id"], control.session_id)
                    self.assertFalse(receipt["geometry_reviewed"])
                self.assertEqual(control.latest()[2], 0)
            finally:
                control.stop()
            future.result(timeout=2)
            records = [json.loads(line) for line in (root / "calls.jsonl").read_text(encoding="utf-8").splitlines()]
        self.assertEqual(state["chunks"], 0)
        self.assertEqual(robot.sent, [HANDSHAKE])
        self.assertEqual([entry["kind"] for entry in records], ["preview", "preview"])
        self.assertEqual([entry["observation_version"] for entry in records], [1, 1])
        self.assertEqual([entry["session_id"] for entry in records], [control.session_id] * 2)
        self.assertEqual([entry["model_metadata"] for entry in records], [HANDSHAKE] * 2)
        self.assertTrue(all("candidate_actions" in entry for entry in records))
        self.assertTrue(all(call["return_body"] == {"car_pose": False, "head_pose": False, "lift": False}
                            for call in api.sent))

    def test_invalid_preview_is_not_sent_to_client(self):
        control = OfficialControl(idle_timeout=2, action_timeout=2)
        api = ReplaySocket([HANDSHAKE, {"embodiment": BODY, "actions": {}}])
        robot = ReplaySocket([REQUEST])
        with ThreadPoolExecutor(max_workers=1) as executor:
            future, _ = self.start(control, api, robot, None, executor)
            receipt = control.submit({"kind": "preview_vla", "instruction": "approach", "observation_version": 1})
            future.result(timeout=2)
        self.assertEqual(receipt["status"], "not_started")
        self.assertEqual(robot.sent, [HANDSHAKE])
        self.assertEqual(robot.closed[0], 1011)

    def test_preview_then_existing_vla_action_keeps_the_two_paths_separate(self):
        control = OfficialControl(idle_timeout=2, action_timeout=2)
        reply = prediction()
        api = ReplaySocket([HANDSHAKE, reply, reply])
        robot = ReplaySocket([REQUEST, REQUEST])
        with ThreadPoolExecutor(max_workers=1) as executor:
            future, state = self.start(control, api, robot, None, executor)
            try:
                preview = control.submit({"kind": "preview_vla", "instruction": "preview only", "observation_version": 1})
                self.assertEqual(preview["client_action_frames"], 0)
                executed = control.submit({"kind": "vla", "instruction": "existing execution path"})
                self.assertEqual(executed["status"], "client_completed")
            finally:
                control.stop()
            future.result(timeout=2)
        self.assertEqual(robot.sent, [HANDSHAKE, reply])
        self.assertEqual(state["chunks"], 1)
        self.assertEqual(control.latest()[2], 1)

    def test_original_gripper_cycle_preview_still_has_zero_motion(self):
        control = OfficialControl(idle_timeout=2, action_timeout=2, gripper_cycle=True)
        api = ReplaySocket([HANDSHAKE, prediction()])
        robot = ReplaySocket([REQUEST])
        with ThreadPoolExecutor(max_workers=1) as executor:
            future, _ = self.start(control, api, robot, None, executor)
            try:
                receipt = control.submit({"kind": "vla", "instruction": "check stationary grip"})
                self.assertEqual(receipt["client_action_frames"], 0)
                self.assertTrue(control.prediction_previewed)
                self.assertEqual(control.gripper_phase, 0)
            finally:
                control.stop()
            future.result(timeout=2)
        self.assertEqual(robot.sent, [HANDSHAKE])

    def test_preview_only_rejects_other_commands_at_the_relay(self):
        control = OfficialControl(idle_timeout=2, action_timeout=2, preview_only=True)
        api = ReplaySocket([HANDSHAKE, prediction()])
        robot = ReplaySocket([REQUEST])
        with ThreadPoolExecutor(max_workers=1) as executor:
            future, state = self.start(control, api, robot, None, executor)
            try:
                for command in ({"kind": "vla", "instruction": "move"},
                                {"kind": "move_relative", "arm": "right", "delta_m": [0.01, 0, 0]},
                                {"kind": "grasp", "arm": "right"}, {"kind": "set_grippers", "target": "open"}):
                    result = control.submit(command)
                    self.assertEqual(result["status"], "not_started")
                    self.assertIn("preview-only", result["error"])
                accepted = control.submit({"kind": "preview_vla", "instruction": "propose approach",
                                           "observation_version": 1})
                self.assertEqual(accepted["status"], "prediction_validated")
            finally:
                control.stop()
            future.result(timeout=2)
        self.assertEqual(robot.sent, [HANDSHAKE])
        self.assertEqual(len(api.sent), 1)
        self.assertEqual(state["chunks"], 0)

    def test_preview_is_not_a_direct_motion_command(self):
        with self.assertRaisesRegex(ValueError, "direct EX001"):
            direct_prediction({"kind": "preview_vla", "instruction": "x", "observation_version": 1},
                              REQUEST, horizon=32, gripper_max=1.526)

    def test_capture_tool_keeps_exact_ex001_frame_and_can_be_replayed_without_vla(self):
        control = OfficialControl(idle_timeout=5, action_timeout=2, preview_only=True)
        images = {name: b"\xff\xd8" + name.encode() for name in ("front", "left_wrist", "right_wrist")}
        joints = {"follow1_joints": [0.1] * 6, "follow2_joints": [0.2] * 6}
        observation = dict(REQUEST["observation"], images=images, extra_state=joints)
        api = ReplaySocket([HANDSHAKE, prediction()])
        robot = ReplaySocket([dict(REQUEST, observation=observation)])
        with TemporaryDirectory() as directory, ThreadPoolExecutor(max_workers=2) as executor:
            root = Path(directory) / "captures"
            captures = bridge.WallxLog(root)
            with control_server(control, 0, capture_log=captures) as server:
                serving = executor.submit(server.serve_forever, 0.01)
                try:
                    future, state = self.start(control, api, robot, None, executor)
                    env = {"QUANTA_OFFICIAL_CONTROL_URL": f"http://127.0.0.1:{server.server_port}"}
                    episode = SimpleNamespace(require_active=lambda: None,
                                              invoke=lambda handler, **kwargs: handler(**kwargs))
                    with patch.dict(os.environ, env):
                        tools = OfficialTools(episode, names=("capture_ex001", "preview_vla"))
                    try:
                        capture, preview = tools.get_tools()
                        self.assertEqual((capture.name, preview.name), ("capture_ex001", "preview_vla"))
                        self.assertTrue(capture.readonly)
                        stale = capture.handler(observation_version=2)
                        self.assertFalse(stale.success)
                        self.assertIn("changed", stale.error)
                        receipt = capture.handler(observation_version=1)
                        self.assertTrue(receipt.success, receipt.error)
                        self.assertEqual(receipt.extra["capture_log_index"], 1)
                        self.assertEqual(receipt.extra["client_action_frames"], 0)
                        self.assertEqual(api.sent, [])
                        with patch.object(captures, "record_capture", side_effect=OSError("disk full")):
                            failed = capture.handler(observation_version=1)
                            self.assertFalse(failed.success)
                            self.assertIn("stored locally", failed.error)
                        self.assertTrue(preview.handler(instruction="approach", observation_version=1).success)
                    finally:
                        tools.http.close()
                finally:
                    control.stop()
                    server.shutdown()
                serving.result(timeout=2)
                future.result(timeout=2)
            record = json.loads((root / "calls.jsonl").read_text(encoding="utf-8"))
            self.assertEqual(record["kind"], "capture")
            self.assertEqual(record["session_id"], control.session_id)
            self.assertEqual(record["observation_version"], 1)
            self.assertIsNone(record["reply"])
            self.assertNotIn("candidate_actions", record)
            replay = logged_observation(record, session_id=control.session_id, observation_version=1)
            self.assertEqual(replay["observation"]["state"], observation["state"])
            self.assertEqual(replay["observation"]["extra_state"], joints)
            self.assertEqual(set(record["images"]), set(images))
            for name, expected in images.items():
                self.assertEqual((root / record["images"][name]["file"]).read_bytes(), expected)
        self.assertEqual(len(api.sent), 1)
        self.assertEqual(robot.sent, [HANDSHAKE])
        self.assertEqual(state["chunks"], 0)

    def test_official_startup_passes_planner_settings_and_installs_capture_log(self):
        import official_agent

        control = OfficialControl()
        control.observation_ready = True
        session = Mock(session_dir="mock-session", result=SimpleNamespace(error=None))
        command_server = Mock(server_port=9330)
        with TemporaryDirectory() as directory, ExitStack() as stack:
            root = Path(directory)
            args = SimpleNamespace(environment=None, provider="deepseek", model="default-model", gripper_cycle=False,
                                   preview_only=True, control_directory=root, port=8001, client_path="/mock",
                                   client_timeout=1, mode="test", planner_base_url="http://mock/v1",
                                   skill_writing=False, output=root, context_policy="observation_window",
                                   reasoning_effort="low", max_turns=3, monitor_port=8776)
            settings = {
                "OfficialControl": Mock(return_value=control),
                "control_server": Mock(return_value=nullcontext(command_server)),
                "make_server": Mock(return_value=(MagicMock(), {})),
                "observation_environment": Mock(return_value=nullcontext("http://localhost:9331")),
                "make_planner_app": Mock(),
                "HttpServer": Mock(return_value=Mock(url="http://localhost:9332")),
                "Session": Mock(return_value=nullcontext(session)),
                "LiveMonitor": Mock(),
                "Thread": Mock(),
                "background": Mock(),
            }
            stack.enter_context(patch.multiple(official_agent, **settings))
            stack.enter_context(patch.dict(os.environ))
            stack.enter_context(patch.object(official_agent.time, "sleep"))
            official_agent.run(args, {"instruction": "save a local observation", "wallx": "test-wallx",
                                      "planner": "test-planner", "model": "chosen-model"})
            config = settings["Session"].call_args.args[0]
            self.assertEqual(config.tool_profile, "official_preview")
            self.assertEqual(config.agent.model, "chosen-model")
            self.assertEqual(config.agent.api_key, "test-planner")
            self.assertEqual(settings["control_server"].call_args.kwargs["capture_log"].root, root / "captures")
            session.run_agent.assert_called_once()


if __name__ == "__main__":
    unittest.main()
