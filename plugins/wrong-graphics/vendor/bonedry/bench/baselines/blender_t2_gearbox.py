"""
Reference headless Blender 5.3.0 (bpy) baseline for T2:
Import bench/fixtures/forma_gearbox.glb, animate 2:1 counter-rotating gears +
rigidly locked output arm for 61 frames (2.0s @ 30fps), compute exact mesh
volume/mass via bmesh for URDF, and export rigged animated GLB + URDF.
"""
import math
import os
import sys
import xml.etree.ElementTree as ET
import bpy
import bmesh

argv = sys.argv
args = argv[argv.index("--") + 1:] if "--" in argv else []
in_glb = os.path.abspath(args[0])
out_glb = os.path.abspath(args[1])
out_urdf = os.path.abspath(args[2])

# Clear default scene
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.fps = 30
scene.frame_start = 0
scene.frame_end = 60

# Import Forma CAD GLB
bpy.ops.import_scene.gltf(filepath=in_glb)

objs = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
base = objs["base"]
drive = objs["drive_gear"]
pinion = objs["pinion_gear"]
arm = objs["output_arm"]

# Compute exact polyhedral mass (steel 7850 kg/m^3) via bmesh.calc_volume()
masses = {}
for name in ["base", "drive_gear", "pinion_gear", "output_arm"]:
    o = objs[name]
    bm = bmesh.new()
    bm.from_mesh(o.data)
    bm.transform(o.matrix_world)
    vol = abs(bm.calc_volume())
    bm.free()
    masses[name] = vol * 7850.0

# Write minimal valid URDF with inertial masses
robot = ET.Element("robot", name="forma_gearbox_blender")
for name, mass in masses.items():
    lk = ET.SubElement(robot, "link", name=name)
    inert = ET.SubElement(lk, "inertial")
    ET.SubElement(inert, "mass", value=f"{mass:.8f}")
    ET.SubElement(inert, "inertia", ixx="1e-4", ixy="0", ixz="0", iyy="1e-4", iyz="0", izz="1e-4")
ET.ElementTree(robot).write(out_urdf, encoding="utf-8", xml_declaration=True)

# Keyframe drive_gear (+360 deg around Z at origin), pinion_gear (-720 deg around Z at shaft (0.0885, 0, 0.044)),
# and output_arm rigidly locked to pinion_gear
from mathutils import Euler, Vector
pivot_p = Vector((0.0885, 0.0, 0.044))

for o in (base, drive, pinion, arm):
    o.rotation_mode = "QUATERNION"

prev_q = {}
for f in range(61):
    scene.frame_set(f)
    u = f / 60.0
    ang_d = 2.0 * math.pi * u
    ang_p = -4.0 * math.pi * u
    for o, ang, piv in (
        (base, 0.0, Vector((0.0, 0.0, 0.0))),
        (drive, ang_d, Vector((0.0, 0.0, 0.0))),
        (pinion, ang_p, pivot_p),
        (arm, ang_p, pivot_p),
    ):
        q = Euler((0.0, 0.0, ang), "XYZ").to_quaternion()
        if o.name in prev_q and prev_q[o.name].dot(q) < 0.0:
            q = -q
        prev_q[o.name] = q.copy()
        o.rotation_quaternion = q
        o.location = piv - (q.to_matrix() @ piv)
        o.keyframe_insert(data_path="rotation_quaternion", frame=f)
        o.keyframe_insert(data_path="location", frame=f)

bpy.ops.export_scene.gltf(
    filepath=out_glb,
    export_format="GLB",
    export_animations=True,
    export_animation_mode="SCENE",
    export_anim_scene_split_object=False,
    export_bake_animation=True,
    export_frame_range=True,
    export_frame_step=1,
    export_optimize_animation_size=False,
)
