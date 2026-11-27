"""Focused tests for the local Quanta rehearsal simulator."""
import math
import unittest

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from quanta_sim.backend import QuantaBackend
from quanta_sim.kinematics import solve_tcp
from quanta_sim.robot import GRIPPER_MAX, QuantaRobot, build_robot
from quanta_sim.scenes import make
from uni_robot_agent.services.environment.contracts import ArmCommand, Pose, PoseCommand


class QuantaSimTests(unittest.TestCase):
    def test_all_nine_scenes_build(self):
        for task in ("D1", "D2", "D3"):
            for case in (1, 2, 3):
                scene = make(task, case)
                self.assertGreater(scene.model.nbody, 50)
                self.assertLess(scene.score()["score"], 9.5)

    def test_tcp_site_and_gripper_mapping(self):
        model = build_robot()
        data = mujoco.MjData(model)
        robot = QuantaRobot(model, data)
        robot.reset()
        left, _ = robot.tcp_pose("left")
        right, _ = robot.tcp_pose("right")
        self.assertAlmostEqual(left[2], right[2], places=6)
        self.assertGreater(left[0], 0.5)
        robot.set_gripper(0.0, 1.0)
        self.assertAlmostEqual(robot.gripper["left"], 0.0)
        self.assertAlmostEqual(robot.gripper["right"], 1.0)
        self.assertAlmostEqual(robot.gripper_gap("left"), 0.0)
        self.assertAlmostEqual(robot.gripper_gap("right"), 0.0975, places=6)

    def test_ik_reaches_a_table_pose(self):
        scene = make("D1", 1)
        target = np.array([0.46, -0.30, 0.90])
        rotation = Rotation.from_euler("xyz", [0.0, 1.2, 0.0])
        q = solve_tcp(scene.model, scene.data, scene.robot, "right", target, rotation)
        self.assertEqual(q.shape, (6,))
        self.assertTrue(np.isfinite(q).all())

    def test_backend_step_and_capture(self):
        scene = make("D1", 1)
        backend = QuantaBackend(scene)
        rotation = Rotation.from_euler("xyz", [0.0, 1.2, 0.0])
        command = PoseCommand(arms={
            "right": ArmCommand(pose=Pose(position=(0.46, -0.30, 0.90),
                                          quaternion=tuple(np.roll(rotation.as_quat(), 1))),
                               gripper=1.0)
        })
        receipt = backend.step_pose(command)
        self.assertTrue(receipt.accepted)
        self.assertEqual(backend.steps, 1)
        capture = backend.capture()
        self.assertEqual(set(capture.cameras), {"front", "left_wrist", "right_wrist"})
        for frame in capture.cameras.values():
            self.assertEqual(frame.rgb.shape, (600, 800, 3))
        backend.close()

    def test_d1_grasp_attach(self):
        scene = make("D1", 1)
        backend = QuantaBackend(scene)
        rotation = Rotation.from_euler("xyz", [0.0, 1.2, 0.0])
        def command(xyz, grip):
            return PoseCommand(arms={
                "right": ArmCommand(pose=Pose(position=tuple(xyz),
                                              quaternion=tuple(np.roll(rotation.as_quat(), 1))),
                                   gripper=grip)
            })
        for _ in range(4):
            backend.step_pose(command([0.46, -0.30, 0.80], 1.0))
        for _ in range(5):
            backend.step_pose(command([0.46, -0.30, 0.80], 0.0))
        self.assertIsNotNone(backend.attached)
        self.assertEqual(backend.attached.name, "screw_box_0")
        for _ in range(5):
            backend.step_pose(command([0.46, -0.30, 0.94], 0.0))
        self.assertGreater(scene.body_position("screw_box_0")[2], 0.82)
        backend.close()


if __name__ == "__main__":
    unittest.main()
