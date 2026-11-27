"""Build the low-poly visual props used by the Quanta rehearsal scenes.

Run with the portable Blender 4.2 build:
  .work/blender/blender-4.2.9-linux-x64/blender -b -P this_file.py

The OBJ files are visual-only; the MuJoCo collision proxies stay primitive so
that the task behaviour remains deterministic and cheap.
"""
from __future__ import annotations

import math
from pathlib import Path

import bpy
from mathutils import Vector

ASSETS = Path("/data/Harness/02_projects/quanta_sim/assets")
ASSETS.mkdir(parents=True, exist_ok=True)


def clear():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def cube(name, size, loc=(0, 0, 0), bevel=0.0, segments=3):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=loc)
    obj = bpy.context.object
    obj.name = name
    obj.scale = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    if bevel > 0:
        mod = obj.modifiers.new("bevel", "BEVEL")
        mod.width = bevel
        mod.segments = segments
        bpy.ops.object.modifier_apply(modifier=mod.name)
    return obj


def cylinder(name, radius, depth, loc=(0, 0, 0), vertices=48, bevel=0.0):
    bpy.ops.mesh.primitive_cylinder_add(vertices=vertices, radius=radius, depth=depth,
                                        location=loc)
    obj = bpy.context.object
    obj.name = name
    if bevel > 0:
        mod = obj.modifiers.new("bevel", "BEVEL")
        mod.width = bevel
        mod.segments = 2
        bpy.ops.object.modifier_apply(modifier=mod.name)
    return obj


def torus(name, major, minor, loc=(0, 0, 0), rot=(0, 0, 0)):
    bpy.ops.mesh.primitive_torus_add(major_radius=major, minor_radius=minor,
                                     major_segments=32, minor_segments=8,
                                     location=loc, rotation=rot)
    obj = bpy.context.object
    obj.name = name
    return obj


def boolean_difference(target, cutter):
    bpy.context.view_layer.objects.active = target
    mod = target.modifiers.new("cut", "BOOLEAN")
    mod.operation = "DIFFERENCE"
    mod.object = cutter
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(cutter, do_unlink=True)


def join(objects, name):
    bpy.ops.object.select_all(action="DESELECT")
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    bpy.ops.object.join()
    obj = bpy.context.object
    obj.name = name
    return obj


def export(obj, filename):
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.wm.obj_export(
        filepath=str(ASSETS / filename),
        export_selected_objects=True,
        forward_axis="Y",
        up_axis="Z",
        apply_modifiers=True,
    )
    print("EXPORTED", filename)


def make_basket():
    clear()
    outer = cube("outer", (0.24, 0.24, 0.15), (0, 0, 0.075), bevel=0.006)
    inner = cube("inner", (0.216, 0.216, 0.14), (0, 0, 0.082))
    boolean_difference(outer, inner)
    export(outer, "basket.obj")


def make_boxes():
    clear()
    box = cube("screw_box", (0.056, 0.040, 0.024), (0, 0, 0), bevel=0.003)
    export(box, "screw_box.obj")
    clear()
    body = cube("driver_body", (0.064, 0.044, 0.028), (0, 0, 0), bevel=0.004)
    handle = cube("driver_handle", (0.022, 0.008, 0.006), (0, 0, 0.017), bevel=0.001)
    obj = join([body, handle], "driver_box")
    export(obj, "driver_box.obj")


def make_tape():
    clear()
    outer = cylinder("tape_outer", 0.026, 0.024, (0, 0, 0), vertices=48, bevel=0.001)
    inner = cylinder("tape_inner", 0.0115, 0.030, (0, 0, 0), vertices=48)
    boolean_difference(outer, inner)
    export(outer, "tape.obj")


def make_scissors():
    clear()
    objects = []
    for sign in (-1, 1):
        blade = cube(f"blade{sign}", (0.008, 0.085, 0.0028),
                     (sign * 0.011, 0.035, sign * 0.002))
        blade.rotation_euler[2] = sign * math.radians(7)
        bpy.context.view_layer.objects.active = blade
        bpy.ops.object.transform_apply(location=False, rotation=True, scale=False)
        objects.append(blade)
        ring = torus(f"ring{sign}", 0.014, 0.0032,
                     (sign * 0.014, -0.052, sign * 0.002))
        objects.append(ring)
    obj = join(objects, "scissors")
    export(obj, "scissors.obj")


def make_pliers():
    clear()
    objects = []
    for sign in (-1, 1):
        handle = cube(f"handle{sign}", (0.010, 0.062, 0.007),
                      (sign * 0.012, -0.030, 0))
        handle.rotation_euler[2] = sign * math.radians(6)
        bpy.context.view_layer.objects.active = handle
        bpy.ops.object.transform_apply(location=False, rotation=True, scale=False)
        objects.append(handle)
        jaw = cube(f"jaw{sign}", (0.011, 0.030, 0.007),
                   (sign * 0.006, 0.030, 0))
        objects.append(jaw)
    obj = join(objects, "pliers")
    export(obj, "pliers.obj")


def make_socket():
    clear()
    body = cylinder("socket_body", 0.045, 0.084, (0, 0, 0), vertices=48, bevel=0.002)
    collar = cylinder("socket_collar", 0.052, 0.016, (0, 0, 0.040), vertices=48,
                      bevel=0.002)
    ring = torus("socket_ring", 0.050, 0.004, (0, 0, 0.048))
    obj = join([body, collar, ring], "socket")
    export(obj, "socket.obj")


def make_bulb():
    clear()
    bpy.ops.mesh.primitive_uv_sphere_add(segments=40, ring_count=20, radius=0.034,
                                        location=(0, 0, 0))
    glass = bpy.context.object
    glass.name = "glass"
    base = cylinder("base", 0.017, 0.040, (0, 0, -0.040), vertices=40, bevel=0.001)
    threads = [torus(f"thread{i}", 0.0175, 0.0022, (0, 0, z))
               for i, z in enumerate((-0.024, -0.034, -0.044))]
    obj = join([glass, base, *threads], "bulb")
    export(obj, "bulb.obj")


def make_bin():
    clear()
    outer = cylinder("bin_outer", 0.115, 0.27, (0, 0, 0.135), vertices=64, bevel=0.002)
    inner = cylinder("bin_inner", 0.106, 0.27, (0, 0, 0.145), vertices=64)
    boolean_difference(outer, inner)
    rim = torus("bin_rim", 0.111, 0.004, (0, 0, 0.270))
    obj = join([outer, rim], "bin")
    export(obj, "bin.obj")


def make_pad_tray():
    clear()
    pad = cylinder("pad", 0.050, 0.016, (0, 0, 0), vertices=48, bevel=0.003)
    export(pad, "pad.obj")
    clear()
    outer = cube("tray_outer", (0.24, 0.20, 0.024), (0, 0, 0), bevel=0.004)
    inner = cube("tray_inner", (0.216, 0.176, 0.020), (0, 0, 0.006))
    boolean_difference(outer, inner)
    export(outer, "tray.obj")


def make_bags():
    clear()
    body = cube("bag_old", (0.140, 0.096, 0.014), (0, 0, 0), bevel=0.006)
    handle = torus("bag_old_handle", 0.026, 0.0035, (0, 0, 0.018),
                   rot=(math.radians(90), 0, 0))
    export(join([body, handle], "bag_old"), "bag.obj")
    clear()
    body = cube("bag_new", (0.240, 0.240, 0.012), (0, 0, 0), bevel=0.006)
    handle = torus("bag_new_handle", 0.040, 0.004, (0, 0, 0.018),
                   rot=(math.radians(90), 0, 0))
    export(join([body, handle], "bag_new"), "bag_new.obj")


if __name__ == "__main__":
    make_basket()
    make_boxes()
    make_tape()
    make_scissors()
    make_pliers()
    make_socket()
    make_bulb()
    make_bin()
    make_pad_tray()
    make_bags()
    print("ALL_ASSETS_DONE")
