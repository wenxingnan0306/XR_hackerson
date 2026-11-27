"""Focused checks for simulation setup and the D1 Case 1 scorer."""
import unittest

import mujoco
import numpy as np

import d1_scene
import d1_score
import import_robot
import wallx_adapter
import execution
import kinematics


class SimulationTests(unittest.TestCase):
    def test_dual_arm_execution_uses_shared_clock(self):
        model = import_robot.prepare_simulation(import_robot.robot_spec()).compile()
        model.opt.gravity[:] = 0
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        left = kinematics.ee_pose(model, data, "left")
        right = kinematics.ee_pose(model, data, "right")
        target = wallx_adapter.Pose(left.position + [0, 0, 0.01], left.rotation)
        executor = execution.SimulatorExecutor(model, data)
        for _ in range(30):
            executor.apply_frame(target, right, 0, 0)
        self.assertAlmostEqual(data.time, 30 * 0.0337, delta=model.opt.timestep)
        error = np.linalg.norm(kinematics.ee_pose(model, data, "left").position - target.position)
        self.assertLess(error, 0.002)

    def test_tcp_offset_rotates_with_ee(self):
        pose = wallx_adapter.pose_from_rpy([0.4, -0.2, 0.8], [0, 0, np.pi / 2])
        tcp = wallx_adapter.ee_to_tcp(pose)
        np.testing.assert_allclose(tcp.position, [0.4, 0.017, 0.79], atol=1e-9)
        reconstructed = wallx_adapter.tcp_to_ee(tcp)
        np.testing.assert_allclose(reconstructed.position, pose.position, atol=1e-9)

    def test_chunk_validates_both_arms_before_use(self):
        def arm():
            return {"position": np.zeros((32, 3)), "rotation_rpy": np.zeros((32, 3)),
                    "gripper": np.zeros(32)}
        reply = {"embodiment": "quanta_x1_pro/gripper-g", "actions": {"left_ee": arm(), "right_ee": arm()}}
        checked = wallx_adapter.validate_actions(reply)
        self.assertEqual(checked["left_ee"]["position"].shape, (32, 3))
        reply["actions"]["right_ee"]["gripper"][31] = 2
        with self.assertRaises(ValueError):
            wallx_adapter.validate_actions(reply)

    def test_gripper_mimic_without_external_contacts(self):
        model = import_robot.prepare_simulation(import_robot.robot_spec()).compile()
        model.opt.gravity[:] = 0
        data = mujoco.MjData(model)
        servo = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_arm_gripper_servo")
        data.ctrl[servo] = 1.0
        for _ in range(2000):
            mujoco.mj_step(model, data)
        self.assertAlmostEqual(data.time, 4.0, places=5)
        self.assertTrue(np.isfinite(data.qpos).all())
        positions = []
        for name in ("left_arm_gripper", "left_arm_gripper_left_joint", "left_arm_gripper_right_joint"):
            joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            positions.append(data.qpos[model.jnt_qposadr[joint]])
        self.assertAlmostEqual(positions[0], 1.0, places=2)
        self.assertAlmostEqual(positions[1], positions[0] * 0.00852694, places=4)
        self.assertAlmostEqual(positions[2], -positions[0] * 0.00852694, places=4)

    def test_case_one_scores_basket_contents(self):
        model = d1_scene.make_scene()
        data = mujoco.MjData(model)

        def place(name, x):
            body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
            address = model.jnt_qposadr[model.body_jntadr[body]]
            data.qpos[address:address + 3] = [x, 0.27, 0.77]
            mujoco.mj_forward(model, data)

        mujoco.mj_forward(model, data)
        self.assertEqual(d1_score.score_case_1(model, data)["score"], 2)
        place("screw_box_0", 0.49)
        place("tape_0", 0.54)
        self.assertEqual(d1_score.score_case_1(model, data)["score"], 10)
        place("pliers_0", 0.57)
        self.assertEqual(d1_score.score_case_1(model, data)["score"], 8)


if __name__ == "__main__":
    unittest.main()
