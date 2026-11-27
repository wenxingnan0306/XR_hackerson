"""Sample EX001 sensors and call the installed vendor WebSocket client once.

Run in the official client container with its ROS environment loaded. This
process only creates sensor subscriptions and never starts the dispatcher.
"""
from __future__ import annotations

import argparse
import time


CAMERA_TOPICS = {
    "camera_front": "/camera_head_front/color/image_raw/compressed",
    "camera_left": "/camera1/usb_cam1/image_raw/image_compressed",
    "camera_right": "/camera3/usb_cam3/image_raw/image_compressed",
}


def read_observation(instruction: str):
    import numpy as np
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import CompressedImage, JointState

    rclpy.init()
    node = rclpy.create_node("ura_ex001_read_only_observation")
    messages = {}

    def subscribe(name, message_type, topic):
        def receive(message):
            messages[name] = (message, time.monotonic())

        node.create_subscription(message_type, topic, receive, qos_profile_sensor_data)

    try:
        for name, topic in CAMERA_TOPICS.items():
            subscribe(name, CompressedImage, topic)
        for side in ("left", "right"):
            subscribe(f"{side}_pose", PoseStamped, f"/{side}_arm/end_pose")
            subscribe(f"{side}_gripper", JointState, f"/{side}_gripper/joint_states")
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
            if len(messages) == 7:
                times = [received for _, received in messages.values()]
                if max(times) - min(times) <= 0.5:
                    break
        else:
            raise RuntimeError(f"No fresh EX001 sample; observed {sorted(messages)}")

        views = {name: bytes(messages[name][0].data) for name in CAMERA_TOPICS}
        if any(not image.startswith(b"\xff\xd8") for image in views.values()):
            raise ValueError("EX001 camera data must be JPEG")
        state = {}
        for index, side in enumerate(("left", "right"), start=1):
            measured = messages[f"{side}_pose"][0]
            position, quaternion = measured.pose.position, measured.pose.orientation
            rpy = Rotation.from_quat([quaternion.x, quaternion.y, quaternion.z, quaternion.w]).as_euler("xyz")
            gripper = messages[f"{side}_gripper"][0].position[0]
            state[f"follow{index}_pos"] = np.array([position.x, position.y, position.z, *rpy, gripper], dtype=np.float32)
            if not np.isfinite(state[f"follow{index}_pos"]).all():
                raise ValueError(f"Invalid pose or gripper reading for {side} arm")
            print(f"[ex001 probe] {side} pose frame={measured.header.frame_id}", flush=True)
        print(f"[ex001 probe] three live JPEGs, acquisition spread {(max(times)-min(times))*1000:.0f} ms", flush=True)
        return {"instruction": instruction, "state": state, "views": views}
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    from websockets.exceptions import ConnectionClosedOK
    from x2robot_client.inference_client import ModelTransportError, RobotClient

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--relay", required=True)
    parser.add_argument("--instruction", required=True)
    args = parser.parse_args()
    observation = read_observation(args.instruction)
    client = RobotClient(uri=args.relay, open_timeout_s=15, image_wire_format="jpeg")
    client.prepare_for_session({
        "api_schema": "public_v2", "normalization": "provided",
        "embodiment": "quanta_x1_pro/gripper-g", "algorithm": "sync", "use_history": False,
        "return_body": {"car_pose": False, "head_pose": False, "lift": False},
    })
    try:
        client.connect_sync()
        try:
            client.predict_sync(observation)
        except (ConnectionClosedOK, ModelTransportError) as error:
            closed = error if isinstance(error, ConnectionClosedOK) else error.__cause__
            if not isinstance(closed, ConnectionClosedOK) or closed.rcvd is None or \
                    closed.rcvd.reason != "inspection completed without actions":
                raise
            print("[ex001 probe] receipt verified; the robot received zero action frames", flush=True)
        else:
            raise RuntimeError("Expected the inspection relay to close without delivering actions")
    finally:
        client.close_sync()


if __name__ == "__main__":
    main()
