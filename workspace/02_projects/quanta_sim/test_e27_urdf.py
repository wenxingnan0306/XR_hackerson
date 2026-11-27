import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco
import numpy as np

from e27_urdf import compile_urdf_scene


URDF = """
<robot name="test_e27_fixture">
  <link name="base"/>
  <link name="left_arm">
    <visual><geometry><mesh filename="not_needed_visual.obj"/></geometry></visual>
    <collision name="left_pad"><origin xyz=".35 0 0"/><geometry><sphere radius=".035"/></geometry></collision>
  </link>
  <link name="right_arm">
    <collision name="right_pad"><origin xyz=".35 0 0"/><geometry><sphere radius=".035"/></geometry></collision>
  </link>
  <joint name="left_joint" type="revolute">
    <parent link="base"/><child link="left_arm"/><origin xyz="0 -.50 .70"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="100" velocity="1"/>
  </joint>
  <joint name="right_joint" type="revolute">
    <parent link="base"/><child link="right_arm"/><origin xyz="0 .50 .70"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="100" velocity="1"/>
  </joint>
</robot>
"""

FLANGES = {
    f"{side}_flange": {"parent_link": f"{side}_arm", "position_m": [0.3, 0, 0],
                       "quaternion_wxyz": [1, 0, 0, 0]}
    for side in ("left", "right")
}
OBSTACLES = {"fixture": {"shape": "sphere", "size_m": [0.04], "position_m": [0.35, 0.8, 0.7],
                         "quaternion_wxyz": [1, 0, 0, 0]}}
CACHED_MESH = """v 0 0 0
v 0.1 0 0
v 0 0.1 0
v 0 0 0.1
f 1 3 2
f 1 2 4
f 2 3 4
f 3 1 4
"""


class LocalUrdfTests(unittest.TestCase):
    def build(self, path, **overrides):
        args = dict(flange_mounts=FLANGES, scene_obstacles=OBSTACLES,
                    required_collision_links=["left_arm", "right_arm"])
        return compile_urdf_scene(path, **(args | overrides))

    def test_mounts_real_site_dimensions_without_needing_visual_assets(self):
        with TemporaryDirectory() as directory:
            urdf = Path(directory) / "robot.urdf"
            urdf.write_text(URDF, encoding="utf-8")
            m = self.build(urdf)
        self.assertEqual(m.ngeom, 3)
        data = mujoco.MjData(m)
        mujoco.mj_kinematics(m, data)
        np.testing.assert_allclose(data.site_xpos[m.site("left_flange").id], [0.3, -0.5, 0.7])
        np.testing.assert_allclose(data.geom_xpos[m.geom("fixture").id], [0.35, 0.8, 0.7])

    def test_ros_mesh_resolution_uses_explicit_local_package(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            urdf = root / "robot.urdf"
            meshes = root / "collision_assets"
            meshes.mkdir()
            (meshes / "pad.obj").write_text(CACHED_MESH, encoding="utf-8")
            document = URDF.replace('<sphere radius=".035"/>',
                                    '<mesh filename="package://g_description/pad.obj"/>', 1)
            urdf.write_text(document, encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "no local package root"):
                self.build(urdf)
            m = self.build(urdf, package_roots={"g_description": "collision_assets"})
            self.assertEqual(m.nmesh, 1)
            urdf.write_text(document.replace("/pad.obj", "/../other.obj"), encoding="utf-8")
            (root / "other.obj").write_text(CACHED_MESH, encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "outside its declared root"):
                self.build(urdf, package_roots={"g_description": "collision_assets"})

    def test_missing_collision_or_unsupported_obstacle_does_not_compile(self):
        with TemporaryDirectory() as directory:
            urdf = Path(directory) / "robot.urdf"
            urdf.write_text(URDF, encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "lacks imported collision"):
                self.build(urdf, required_collision_links=["base", "right_arm"])
            with self.assertRaisesRegex(ValueError, "invalid or conflicting"):
                self.build(urdf, scene_obstacles={"bad": {"shape": "mesh"}})

    def test_duplicate_urdf_geom_labels_are_replaced_with_link_specific_names(self):
        with TemporaryDirectory() as directory:
            urdf = Path(directory) / "robot.urdf"
            urdf.write_text(URDF.replace('name="left_pad"', 'name="pad"').replace('name="right_pad"', 'name="pad"'),
                            encoding="utf-8")
            m = self.build(urdf)
            self.assertNotEqual(m.geom("__e27_left_arm_collision_1").id, m.geom("__e27_right_arm_collision_1").id)

    def test_vendor_tiny_fixed_frame_inertia_does_not_change_urdf_geometry(self):
        camera = """<link name="fixed_camera">
          <inertial><mass value="4e-7"/><inertia ixx="1e-14" ixy="0" ixz="0" iyy="1e-14" iyz="0" izz="1e-14"/></inertial>
          <collision name="fixed_camera_collision"><geometry><sphere radius=".025"/></geometry></collision>
        </link>
        <joint name="fixed_camera_joint" type="fixed">
          <parent link="base"/><child link="fixed_camera"/><origin xyz="0 0 1"/>
        </joint>
        """
        with TemporaryDirectory() as directory:
            urdf = Path(directory) / "robot.urdf"
            document = URDF.replace("</robot>", camera + "</robot>")
            urdf.write_text(document, encoding="utf-8")
            m = self.build(urdf)
            self.assertEqual(m.ngeom, 4)
            self.assertEqual(urdf.read_text(encoding="utf-8"), document)


if __name__ == "__main__":
    unittest.main()
