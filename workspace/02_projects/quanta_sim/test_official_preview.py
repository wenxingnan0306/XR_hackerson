import json
import time
import unittest
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import harness_bridge as bridge
from official_control import OfficialControl, direct_prediction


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


if __name__ == "__main__":
    unittest.main()
