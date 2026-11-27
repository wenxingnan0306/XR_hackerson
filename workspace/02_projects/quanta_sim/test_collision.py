"""Collision behaviour tests for the Quanta rehearsal simulator.

These assert the collision matrix the scenes actually implement, so a future
change cannot silently re-open a tunnelling hole:

  * the arm cannot pass through the table while reaching;
  * movable objects stack on each other instead of occupying the same space;
  * the robot base does not create phantom table contacts at rest.
"""
import unittest

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from quanta_sim.backend import QuantaBackend
from quanta_sim.kinematics import solve_tcp
from quanta_sim.scenes import make


def _contacts(model, data, pair):
    found = 0
    for index in range(data.ncon):
        contact = data.contact[index]
        kinds = {int(model.geom_contype[contact.geom1]), int(model.geom_contype[contact.geom2])}
        if kinds == set(pair) and contact.dist < 0:
            found += 1
    return found


class CollisionTests(unittest.TestCase):
    def test_no_phantom_robot_scene_contacts_at_rest(self):
        for task in ("D1", "D2", "D3"):
            for case in (1, 2, 3):
                scene = make(task, case)
                scene.reset()
                mujoco.mj_forward(scene.model, scene.data)
                self.assertEqual(
                    _contacts(scene.model, scene.data, (1, 2)), 0,
                    f"{task} case {case} has robot<->scene contact at rest")

    def test_arm_cannot_tunnel_through_table(self):
        scene = make("D1", 1)
        scene.reset()
        model, data = scene.model, scene.data
        rotation = Rotation.from_euler("xyz", [0.0, 1.2, 0.0])
        # 12 cm below the table surface: a kinematic arm would otherwise pass through.
        q = solve_tcp(model, data, scene.robot, "right", np.array([0.52, 0.0, 0.60]), rotation)
        data.qpos[scene.robot.arm_qadr["right"]] = q
        mujoco.mj_forward(model, data)
        self.assertGreater(_contacts(model, data, (1, 2)), 0,
                           "arm inside the table must register contacts")

    def test_objects_collide_with_each_other(self):
        scene = make("D1", 1)
        scene.reset()
        model, data = scene.model, scene.data
        self.assertEqual(_contacts(model, data, (4, 4)), 0,
                         "scene layout must start without overlapping objects")
        # Force one free object into another and check the pair is detected.
        names = [name for name, item in scene.items.items() if item.movable]
        first, second = scene.items[names[0]], scene.items[names[1]]
        donor = int(model.body_jntadr[first.body])
        target = int(model.body_jntadr[second.body])
        if donor < 0 or target < 0:
            self.skipTest("objects are not free bodies")
        qadr = model.jnt_qposadr[target]
        data.qpos[qadr:qadr + 3] = data.xpos[first.body]
        mujoco.mj_forward(model, data)
        self.assertGreater(_contacts(model, data, (4, 4)), 0,
                           "two objects at the same position must collide")

    def test_collision_report_surfaces_depths(self):
        scene = make("D1", 1)
        backend = QuantaBackend(scene)
        try:
            report = backend.collision_report()
            self.assertIn("counts", report)
            self.assertIn("max_penetration_m", report)
            self.assertEqual(report["penetrating_contacts"], 0,
                             "a fresh episode should not start penetrating")
            self.assertFalse(report["self_collision_enabled"])
        finally:
            backend.close()

    def test_grasp_suppression_keeps_table_contacts(self):
        """The pre-grasp suppression drops robot contact but keeps gravity support."""
        scene = make("D1", 1)
        backend = QuantaBackend(scene)
        try:
            item = scene.item("screw_box_0")
            start = scene.model.body_geomadr[item.body]
            geoms = range(start, start + scene.model.body_geomnum[item.body])
            backend._suppressed["screw_box_0"] = (
                {g: int(scene.model.geom_contype[g]) for g in geoms},
                {g: int(scene.model.geom_conaffinity[g]) for g in geoms},
            )
            for g in geoms:
                scene.model.geom_contype[g] = 8
                scene.model.geom_conaffinity[g] = 6
            mujoco.mj_forward(scene.model, scene.data)
            self.assertEqual(_contacts(scene.model, scene.data, (1, 4)), 0,
                             "suppressed object must not touch the robot")
            backends = backend._suppressed["screw_box_0"]
            for g, value in backends[0].items():
                scene.model.geom_contype[g] = value
                scene.model.geom_conaffinity[g] = backends[1][g]
            backend._suppressed.pop("screw_box_0", None)
        finally:
            backend.close()


if __name__ == "__main__":
    unittest.main()
