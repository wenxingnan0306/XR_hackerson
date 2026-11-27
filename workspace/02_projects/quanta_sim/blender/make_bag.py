"""Create a low-poly folded trash-bag visual for the D3 rehearsal scene.

Run with Blender 4.2 headless:
  .work/blender/blender-4.2.9-linux-x64/blender -b -P this_file.py
"""
import bpy
from mathutils import Vector

bpy.ops.wm.read_factory_settings(use_empty=True)

# Folded bag body.
bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 0))
body = bpy.context.object
body.name = "bag_body"
body.scale = (0.070, 0.048, 0.007)
bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
bevel = body.modifiers.new("bevel", "BEVEL")
bevel.width = 0.006
bevel.segments = 3
bpy.ops.object.modifier_apply(modifier="bevel")

# Handle loop (torus in the XZ plane).
bpy.ops.mesh.primitive_torus_add(major_radius=0.026, minor_radius=0.0035,
                                 major_segments=24, minor_segments=8,
                                 location=(0, 0, 0.022))
handle = bpy.context.object
handle.name = "bag_handle"
handle.rotation_euler[0] = 1.5707963
bpy.ops.object.transform_apply(location=False, rotation=True, scale=False)

# Join into one mesh.
bpy.ops.object.select_all(action="DESELECT")
body.select_set(True)
handle.select_set(True)
bpy.context.view_layer.objects.active = body
bpy.ops.object.join()
body = bpy.context.object
body.name = "bag_visual"

# A little horizontal crease so the silhouette is not a plain box.
bpy.ops.object.mode_set(mode="EDIT")
bpy.ops.mesh.select_all(action="SELECT")
bpy.ops.mesh.subdivide(number_cuts=1)
bpy.ops.object.mode_set(mode="OBJECT")

for obj in bpy.context.selected_objects:
    obj.select_set(True)
bpy.ops.wm.obj_export(
    filepath="/data/Harness/02_projects/quanta_sim/assets/bag.obj",
    export_selected_objects=True,
    forward_axis="Y",
    up_axis="Z",
    apply_modifiers=True,
)
print("BAG_EXPORTED")
