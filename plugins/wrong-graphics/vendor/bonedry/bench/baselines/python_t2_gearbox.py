"""
Reference pure-Python (trimesh + scipy + numpy) baseline for T2:
Loads bench/fixtures/forma_gearbox.glb, computes exact polyhedral inertia for
URDF, builds a valid animated glTF 2.0 (.glb) with 2:1 counter-rotating gears
and rigidly locked output_arm, and writes both GLB and URDF.
"""
import json
import math
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

in_glb = Path(sys.argv[1])
out_glb = Path(sys.argv[2])
out_urdf = Path(sys.argv[3])

# 1. Exact polyhedral inertia via trimesh -> URDF
scene = trimesh.load(in_glb)
robot = ET.Element("robot", name="forma_gearbox_python")
for name, geom in scene.geometry.items():
    vol = abs(float(geom.volume))
    mass = vol * 7850.0
    lk = ET.SubElement(robot, "link", name=name)
    inert = ET.SubElement(lk, "inertial")
    ET.SubElement(inert, "mass", value=f"{mass:.8f}")
    I = geom.moment_inertia * 7850.0
    ET.SubElement(
        inert, "inertia",
        ixx=f"{I[0,0]:.8f}", ixy=f"{I[0,1]:.8f}", ixz=f"{I[0,2]:.8f}",
        iyy=f"{I[1,1]:.8f}", iyz=f"{I[1,2]:.8f}", izz=f"{I[2,2]:.8f}",
    )
ET.ElementTree(robot).write(out_urdf, encoding="utf-8", xml_declaration=True)

# 2. Parse input GLB, append animation chunk with 61 frames (2:1 counter-rotation)
raw = in_glb.read_bytes()
off = 12
gltf = None
bin_chunk = bytearray()
while off + 8 <= len(raw):
    clen, ctype = struct.unpack_from("<II", raw, off)
    off += 8
    payload = raw[off:off + clen]
    if ctype == 0x4E4F534A:
        gltf = json.loads(payload.decode("utf-8"))
    elif ctype == 0x004E4942:
        bin_chunk = bytearray(payload)
    off += clen

nodes = gltf["nodes"]
name_to_idx = {n.get("name", ""): i for i, n in enumerate(nodes)}

# Align bin_chunk to 4 bytes
while len(bin_chunk) % 4 != 0:
    bin_chunk.append(0)

def add_accessor(arr: np.ndarray, acc_type: str, include_minmax=False):
    b = arr.astype(np.float32).tobytes()
    start = len(bin_chunk)
    bin_chunk.extend(b)
    while len(bin_chunk) % 4 != 0:
        bin_chunk.append(0)
    bv_idx = len(gltf["bufferViews"])
    gltf["bufferViews"].append({"buffer": 0, "byteOffset": start, "byteLength": len(b)})
    acc = {
        "bufferView": bv_idx,
        "componentType": 5126,
        "count": len(arr),
        "type": acc_type,
    }
    if include_minmax:
        acc["min"] = [float(np.min(arr))]
        acc["max"] = [float(np.max(arr))]
    acc_idx = len(gltf["accessors"])
    gltf["accessors"].append(acc)
    return acc_idx

n_frames = 61
times = np.linspace(0.0, 2.0, n_frames, dtype=np.float32)
t_acc = add_accessor(times, "SCALAR", include_minmax=True)

# Note: glTF is Y-up; Z-up rotation around +Z maps to glTF rotation around +Y!
def make_rot_track(total_deg):
    qs = []
    for k in range(n_frames):
        ang = math.radians(total_deg * (k / (n_frames - 1)))
        q = Rotation.from_euler("y", ang).as_quat()  # xyzw
        if qs and np.dot(qs[-1], q) < 0:
            q = -q
        qs.append(q)
    return np.array(qs, dtype=np.float32)

# Rigidly pivot pinion_gear and output_arm around pinion shaft (0.0885, 0, 0.044) Z-up -> (0.0885, 0.044, 0) Y-up
# Because input GLB vertices are baked in world space (node translation = [0,0,0]),
# rotating around pivot P requires translation t(k) = P - R(k) @ P.
p_pinion = np.array([0.0885, 0.044, 0.0], dtype=np.float64)
q_pinion = make_rot_track(-720.0)
pinion_pos = np.array([p_pinion - Rotation.from_quat(q_pinion[k]).as_matrix() @ p_pinion for k in range(n_frames)], dtype=np.float32)

channels = []
samplers = []

def add_channel(node_name, path, arr, acc_type):
    out_acc = add_accessor(arr, acc_type)
    s_idx = len(samplers)
    samplers.append({"input": t_acc, "interpolation": "LINEAR", "output": out_acc})
    channels.append({"sampler": s_idx, "target": {"node": name_to_idx[node_name], "path": path}})

add_channel("base", "rotation", make_rot_track(0.0), "VEC4")
add_channel("drive_gear", "rotation", make_rot_track(360.0), "VEC4")
add_channel("pinion_gear", "rotation", q_pinion, "VEC4")
add_channel("pinion_gear", "translation", pinion_pos, "VEC3")
add_channel("output_arm", "rotation", q_pinion, "VEC4")
add_channel("output_arm", "translation", pinion_pos, "VEC3")

gltf["animations"] = [{"name": "gear_cycle", "channels": channels, "samplers": samplers}]
gltf["buffers"][0]["byteLength"] = len(bin_chunk)

json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
while len(json_bytes) % 4 != 0:
    json_bytes += b" "
while len(bin_chunk) % 4 != 0:
    bin_chunk.append(0)

total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_chunk)
out = bytearray()
out.extend(struct.pack("<4sII", b"glTF", 2, total_len))
out.extend(struct.pack("<II", len(json_bytes), 0x4E4F534A))
out.extend(json_bytes)
out.extend(struct.pack("<II", len(bin_chunk), 0x004E4942))
out.extend(bin_chunk)
out_glb.write_bytes(bytes(out))
