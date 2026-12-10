use crate::coords::{gltf_to_z_up_quat, gltf_to_z_up_vec3};
use bonedry_core::{
    Clip, JointKind, Link, LinkId, LinkTrack, MassProperties, MaterialPbr, Mat3, Quat, RigGraph,
    SkinBinding, Transform, TriMesh, Vec3,
};
use serde_json::Value;

#[derive(Debug, Clone)]
pub struct ImportedPart {
    pub name: String,
    pub mesh: TriMesh,
    pub rest_world: Transform,
    /// Attached `UCX_<part>_<idx>` / `UCX_<part>` convex collision hulls (baked into this part's local frame).
    pub collision_hulls: Vec<TriMesh>,
    /// Attached `<part>_LOD<n>` LOD meshes (baked into this part's local frame).
    pub lod_meshes: Vec<(u8, TriMesh)>,
}

/// Detect Hullyeah / Unreal convex collision hull naming: `UCX_<owner>_<idx>` or `UCX_<owner>` or `UCX_<idx>`.
fn parse_ucx_owner(name: &str) -> Option<(String, Option<String>)> {
    if name.len() < 4 || !name[..4].eq_ignore_ascii_case("ucx_") {
        return None;
    }
    let rest = &name[4..];
    if rest.is_empty() {
        return Some((String::new(), None));
    }
    if rest.chars().all(|c| c.is_ascii_digit()) {
        return Some((String::new(), None));
    }
    // Check for trailing `_<digits>` index (e.g. `UCX_arm_00` -> primary="arm", alt=Some("arm_00"))
    if let Some(pos) = rest.rfind('_') {
        let suffix = &rest[pos + 1..];
        if !suffix.is_empty() && suffix.chars().all(|c| c.is_ascii_digit()) {
            let stripped = rest[..pos].to_string();
            return Some((stripped, Some(rest.to_string())));
        }
    }
    Some((rest.to_string(), None))
}

/// Detect Hullyeah / game-engine LOD naming: `<owner>_LOD<n>` or `LOD<n>` (n >= 1).
fn parse_lod_owner(name: &str) -> Option<(String, u8)> {
    let upper = name.to_ascii_uppercase();
    if let Some(rest) = upper.strip_prefix("LOD") {
        if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
            if let Ok(lvl) = rest.parse::<u8>() {
                if lvl >= 1 {
                    return Some((String::new(), lvl));
                }
            }
        }
    }
    if let Some(pos) = upper.rfind("_LOD") {
        let digits = &upper[pos + 4..];
        if !digits.is_empty() && digits.chars().all(|c| c.is_ascii_digit()) {
            if let Ok(lvl) = digits.parse::<u8>() {
                if lvl >= 1 {
                    return Some((name[..pos].to_string(), lvl));
                }
            }
        }
    }
    None
}

fn transform_mesh_by(mesh: &TriMesh, tf: &Transform) -> TriMesh {
    let positions: Vec<Vec3> = mesh
        .positions
        .iter()
        .map(|&p| tf.transform_point(p))
        .collect();
    let mut out = TriMesh::new(mesh.name.clone(), positions, mesh.indices.clone());
    out.material = mesh.material.clone();
    out
}

fn find_owner_index(parts: &[ImportedPart], primary: &str, alt: Option<&str>) -> Option<usize> {
    if parts.is_empty() {
        return None;
    }
    if !primary.is_empty() {
        if let Some(i) = parts.iter().position(|p| p.name == primary) {
            return Some(i);
        }
        if let Some(i) = parts.iter().position(|p| p.name.eq_ignore_ascii_case(primary)) {
            return Some(i);
        }
    }
    if let Some(a) = alt {
        if let Some(i) = parts.iter().position(|p| p.name == a || p.name.eq_ignore_ascii_case(a)) {
            return Some(i);
        }
    }
    if primary.is_empty() || parts.len() == 1 {
        return Some(0);
    }
    // Fallback: longest matching prefix of `primary` against part names
    let p_low = primary.to_ascii_lowercase();
    parts
        .iter()
        .enumerate()
        .filter(|(_, p)| p_low.starts_with(&p.name.to_ascii_lowercase()))
        .max_by_key(|(_, p)| p.name.len())
        .map(|(i, _)| i)
}

fn read_u32_le(bytes: &[u8], off: usize) -> Result<u32, String> {
    let slice: [u8; 4] = bytes
        .get(off..off + 4)
        .ok_or("unexpected EOF in GLB")?
        .try_into()
        .map_err(|_| "GLB read error")?;
    Ok(u32::from_le_bytes(slice))
}

fn read_f32_le(bytes: &[u8], off: usize) -> Result<f32, String> {
    let slice: [u8; 4] = bytes
        .get(off..off + 4)
        .ok_or("unexpected EOF in GLB BIN")?
        .try_into()
        .map_err(|_| "GLB float read error")?;
    Ok(f32::from_le_bytes(slice))
}

fn read_u16_le(bytes: &[u8], off: usize) -> Result<u16, String> {
    let slice: [u8; 2] = bytes
        .get(off..off + 2)
        .ok_or("unexpected EOF in GLB BIN")?
        .try_into()
        .map_err(|_| "GLB u16 read error")?;
    Ok(u16::from_le_bytes(slice))
}

fn accessor_slice<'a>(
    json: &Value,
    bin: &'a [u8],
    acc_idx: usize,
) -> Result<(&'a [u8], usize, u64, usize), String> {
    let acc = json["accessors"]
        .get(acc_idx)
        .ok_or_else(|| format!("missing accessor {acc_idx}"))?;
    let bv_idx = acc["bufferView"]
        .as_u64()
        .ok_or("accessor missing bufferView")? as usize;
    let bv = json["bufferViews"]
        .get(bv_idx)
        .ok_or_else(|| format!("missing bufferView {bv_idx}"))?;
    let bv_off = bv["byteOffset"].as_u64().unwrap_or(0) as usize;
    let acc_off = acc["byteOffset"].as_u64().unwrap_or(0) as usize;
    let count = acc["count"].as_u64().ok_or("accessor missing count")? as usize;
    let comp_type = acc["componentType"]
        .as_u64()
        .ok_or("accessor missing componentType")?;
    let stride = bv["byteStride"].as_u64().unwrap_or(0) as usize;
    let start = bv_off + acc_off;
    let slice = bin.get(start..).ok_or("accessor offset out of BIN range")?;
    Ok((slice, count, comp_type, stride))
}

fn parse_node_local_tf(node: &Value) -> Transform {
    if let Some(m) = node.get("matrix").and_then(|v| v.as_array()) {
        if m.len() == 16 {
            let vals: Vec<f64> = m.iter().map(|x| x.as_f64().unwrap_or(0.0)).collect();
            let pos = Vec3::new(vals[12], vals[13], vals[14]);
            let c0 = Vec3::new(vals[0], vals[1], vals[2]);
            let c1 = Vec3::new(vals[4], vals[5], vals[6]);
            let c2 = Vec3::new(vals[8], vals[9], vals[10]);
            let sx = c0.length().max(1e-9);
            let sy = c1.length().max(1e-9);
            let sz = c2.length().max(1e-9);
            let rmat = Mat3::from_cols(c0 / sx, c1 / sy, c2 / sz);
            return Transform {
                pos,
                rot: Quat::from_mat3(&rmat),
                scale: Vec3::new(sx, sy, sz),
            };
        }
    }
    let pos = node
        .get("translation")
        .and_then(|v| v.as_array())
        .map(|a| {
            Vec3::new(
                a.first().and_then(|x| x.as_f64()).unwrap_or(0.0),
                a.get(1).and_then(|x| x.as_f64()).unwrap_or(0.0),
                a.get(2).and_then(|x| x.as_f64()).unwrap_or(0.0),
            )
        })
        .unwrap_or(Vec3::ZERO);
    let rot = node
        .get("rotation")
        .and_then(|v| v.as_array())
        .map(|a| {
            Quat::from_xyzw(
                a.first().and_then(|x| x.as_f64()).unwrap_or(0.0),
                a.get(1).and_then(|x| x.as_f64()).unwrap_or(0.0),
                a.get(2).and_then(|x| x.as_f64()).unwrap_or(0.0),
                a.get(3).and_then(|x| x.as_f64()).unwrap_or(1.0),
            )
            .normalize()
        })
        .unwrap_or(Quat::IDENTITY);
    let scale = node
        .get("scale")
        .and_then(|v| v.as_array())
        .map(|a| {
            Vec3::new(
                a.first().and_then(|x| x.as_f64()).unwrap_or(1.0),
                a.get(1).and_then(|x| x.as_f64()).unwrap_or(1.0),
                a.get(2).and_then(|x| x.as_f64()).unwrap_or(1.0),
            )
        })
        .unwrap_or(Vec3::ONE);
    Transform { pos, rot, scale }
}

/// Pure-Rust glTF 2.0 `.glb` importer for multi-part `forma` assemblies.
/// Converts glTF RH Y-up -> BoneDry canonical RH Z-up meters.
pub fn import_glb_bytes(bytes: &[u8]) -> Result<Vec<ImportedPart>, String> {
    if bytes.len() < 20 || &bytes[0..4] != b"glTF" {
        return Err("invalid GLB header".into());
    }
    let version = read_u32_le(bytes, 4)?;
    if version != 2 {
        return Err(format!("unsupported GLB version {version}"));
    }

    let mut off = 12usize;
    let mut json_bytes: Option<&[u8]> = None;
    let mut bin_bytes: &[u8] = &[];

    while off + 8 <= bytes.len() {
        let chunk_len = read_u32_le(bytes, off)? as usize;
        let chunk_type = read_u32_le(bytes, off + 4)?;
        off += 8;
        let payload = bytes
            .get(off..off + chunk_len)
            .ok_or("GLB chunk length out of bounds")?;
        if chunk_type == 0x4E4F_534A {
            json_bytes = Some(payload);
        } else if chunk_type == 0x004E_4942 {
            bin_bytes = payload;
        }
        off += chunk_len;
    }

    let json_raw = json_bytes.ok_or("GLB missing JSON chunk")?;
    let json_str = std::str::from_utf8(json_raw).map_err(|e| format!("GLB JSON UTF-8 error: {e}"))?;
    let json: Value = serde_json::from_str(json_str)
        .map_err(|e| format!("GLB JSON parse error: {e}"))?;

    let nodes = json["nodes"].as_array().cloned().unwrap_or_default();
    let meshes = json["meshes"].as_array().cloned().unwrap_or_default();
    let materials = json["materials"].as_array().cloned().unwrap_or_default();

    // Determine root nodes from active scene or unparented nodes
    let mut root_indices: Vec<usize> = Vec::new();
    if let Some(scenes) = json["scenes"].as_array() {
        let s_idx = json["scene"].as_u64().unwrap_or(0) as usize;
        if let Some(scene) = scenes.get(s_idx) {
            if let Some(rn) = scene["nodes"].as_array() {
                for v in rn {
                    if let Some(idx) = v.as_u64() {
                        root_indices.push(idx as usize);
                    }
                }
            }
        }
    }
    if root_indices.is_empty() {
        let mut has_parent = vec![false; nodes.len()];
        for n in &nodes {
            if let Some(ch) = n["children"].as_array() {
                for c in ch {
                    if let Some(ci) = c.as_u64() {
                        if (ci as usize) < has_parent.len() {
                            has_parent[ci as usize] = true;
                        }
                    }
                }
            }
        }
        for (i, &hp) in has_parent.iter().enumerate() {
            if !hp {
                root_indices.push(i);
            }
        }
    }

    let mut out_parts = Vec::new();
    let mut stack: Vec<(usize, Transform)> = root_indices
        .into_iter()
        .map(|i| (i, Transform::IDENTITY))
        .collect();

    while let Some((n_idx, parent_world_yup)) = stack.pop() {
        let Some(node) = nodes.get(n_idx) else {
            continue;
        };
        let local_yup = parse_node_local_tf(node);
        let world_yup = parent_world_yup.compose(&local_yup);

        if let Some(mesh_idx) = node["mesh"].as_u64().map(|v| v as usize) {
            if let Some(mesh_val) = meshes.get(mesh_idx) {
                let name = node["name"]
                    .as_str()
                    .or_else(|| mesh_val["name"].as_str())
                    .map(|s| s.to_string())
                    .unwrap_or_else(|| format!("part_{n_idx}"));

                let mut positions = Vec::new();
                let mut indices = Vec::new();
                let mut mat = MaterialPbr::default();

                if let Some(prims) = mesh_val["primitives"].as_array() {
                    for prim in prims {
                        let base_v = positions.len() as u32;
                        let pos_acc = prim["attributes"]["POSITION"]
                            .as_u64()
                            .ok_or("glTF primitive missing POSITION")?
                            as usize;
                        let (slice, count, comp_type, stride) =
                            accessor_slice(&json, bin_bytes, pos_acc)?;
                        if comp_type != 5126 {
                            return Err("POSITION accessor must be FLOAT (5126)".into());
                        }
                        let step = if stride > 0 { stride } else { 12 };
                        for i in 0..count {
                            let o = i * step;
                            let v_yup = Vec3::new(
                                read_f32_le(slice, o)? as f64,
                                read_f32_le(slice, o + 4)? as f64,
                                read_f32_le(slice, o + 8)? as f64,
                            );
                            positions.push(gltf_to_z_up_vec3(v_yup));
                        }

                        if let Some(idx_acc) = prim["indices"].as_u64().map(|v| v as usize) {
                            let (islice, icount, icomp, _) =
                                accessor_slice(&json, bin_bytes, idx_acc)?;
                            let mut raw_idx = Vec::with_capacity(icount);
                            for i in 0..icount {
                                let v = match icomp {
                                    5125 => read_u32_le(islice, i * 4)?,
                                    5123 => read_u16_le(islice, i * 2)? as u32,
                                    5121 => *islice.get(i).ok_or("EOF u8 index")? as u32,
                                    _ => return Err(format!("unsupported index type {icomp}")),
                                };
                                raw_idx.push(base_v + v);
                            }
                            for tri in raw_idx.chunks_exact(3) {
                                indices.push([tri[0], tri[1], tri[2]]);
                            }
                        } else {
                            for tri in (0..count as u32).step_by(3) {
                                if tri + 2 < count as u32 {
                                    indices.push([base_v + tri, base_v + tri + 1, base_v + tri + 2]);
                                }
                            }
                        }

                        if let Some(mi) = prim["material"].as_u64().map(|v| v as usize) {
                            if let Some(mv) = materials.get(mi) {
                                if let Some(mname) = mv["name"].as_str() {
                                    mat.name = mname.to_string();
                                }
                                let pbr = &mv["pbrMetallicRoughness"];
                                if let Some(cf) = pbr["baseColorFactor"].as_array() {
                                    if cf.len() == 4 {
                                        mat.base_color = [
                                            cf[0].as_f64().unwrap_or(0.7) as f32,
                                            cf[1].as_f64().unwrap_or(0.7) as f32,
                                            cf[2].as_f64().unwrap_or(0.7) as f32,
                                            cf[3].as_f64().unwrap_or(1.0) as f32,
                                        ];
                                    }
                                }
                                if let Some(mf) = pbr["metallicFactor"].as_f64() {
                                    mat.metallic = mf as f32;
                                }
                                if let Some(rf) = pbr["roughnessFactor"].as_f64() {
                                    mat.roughness = rf as f32;
                                }
                            }
                        }
                    }
                }

                let mut tri_mesh = TriMesh::new(name.clone(), positions, indices);
                tri_mesh.material = mat;

                let mut rest_zup = Transform {
                    pos: gltf_to_z_up_vec3(world_yup.pos),
                    rot: gltf_to_z_up_quat(world_yup.rot),
                    scale: Vec3::new(world_yup.scale.x, world_yup.scale.z, world_yup.scale.y),
                };
                // Bake non-unit scale directly into mesh vertices so rigid-body XPBD stays exact
                if (rest_zup.scale - Vec3::ONE).length_sq() > 1e-10 {
                    for p in &mut tri_mesh.positions {
                        *p = Vec3::new(
                            p.x * rest_zup.scale.x,
                            p.y * rest_zup.scale.y,
                            p.z * rest_zup.scale.z,
                        );
                    }
                    tri_mesh.recompute_normals();
                    rest_zup.scale = Vec3::ONE;
                }

                out_parts.push(ImportedPart {
                    name,
                    mesh: tri_mesh,
                    rest_world: rest_zup,
                    collision_hulls: Vec::new(),
                    lod_meshes: Vec::new(),
                });
            }
        }

        if let Some(children) = node["children"].as_array() {
            for c in children.iter().rev() {
                if let Some(ci) = c.as_u64() {
                    stack.push((ci as usize, world_yup));
                }
            }
        }
    }

    // Separate Hullyeah/UE `UCX_*` collision hulls and `*_LOD<n>` meshes and attach them
    // to their owning visual part in the owning part's local frame.
    let mut visual_parts: Vec<ImportedPart> = Vec::new();
    let mut pending_hulls: Vec<(String, Option<String>, TriMesh, Transform)> = Vec::new();
    let mut pending_lods: Vec<(String, u8, TriMesh, Transform)> = Vec::new();

    for part in out_parts {
        if let Some((primary, alt)) = parse_ucx_owner(&part.name) {
            pending_hulls.push((primary, alt, part.mesh, part.rest_world));
        } else if let Some((owner, lvl)) = parse_lod_owner(&part.name) {
            pending_lods.push((owner, lvl, part.mesh, part.rest_world));
        } else {
            visual_parts.push(part);
        }
    }

    // If a GLB ONLY contained UCX/LOD meshes (no base visual), preserve them as parts.
    if visual_parts.is_empty() {
        for (_, _, mesh, tf) in pending_hulls {
            let name = mesh.name.clone();
            visual_parts.push(ImportedPart {
                name,
                mesh,
                rest_world: tf,
                collision_hulls: Vec::new(),
                lod_meshes: Vec::new(),
            });
        }
        return Ok(visual_parts);
    }

    for (primary, alt, hull_mesh, hull_tf) in pending_hulls {
        if let Some(oi) = find_owner_index(&visual_parts, &primary, alt.as_deref()) {
            let rel = visual_parts[oi].rest_world.inverse_rigid().compose(&hull_tf);
            let local_hull = transform_mesh_by(&hull_mesh, &rel);
            visual_parts[oi].collision_hulls.push(local_hull);
        }
    }

    for (owner, lvl, lod_mesh, lod_tf) in pending_lods {
        if let Some(oi) = find_owner_index(&visual_parts, &owner, None) {
            let rel = visual_parts[oi].rest_world.inverse_rigid().compose(&lod_tf);
            let local_lod = transform_mesh_by(&lod_mesh, &rel);
            visual_parts[oi].lod_meshes.push((lvl, local_lod));
        }
    }

    // Deterministically deduplicate duplicate node names (e.g. from Forma `inst(...)` arrays)
    // while leaving unique part names untouched for strict rigid-stack contract parity.
    let mut seen: std::collections::HashMap<String, usize> = std::collections::HashMap::new();
    for part in &mut visual_parts {
        let count = seen.entry(part.name.clone()).or_insert(0);
        if *count > 0 {
            let new_name = format!("{}_{}", part.name, *count);
            part.name = new_name.clone();
            part.mesh.name = new_name;
        }
        *count += 1;
    }

    Ok(visual_parts)
}

fn read_f32_scalars(json: &Value, bin: &[u8], acc_idx: usize) -> Result<Vec<f64>, String> {
    let (slice, count, comp, stride) = accessor_slice(json, bin, acc_idx)?;
    if comp != 5126 {
        return Err(format!("expected f32 accessor {acc_idx}"));
    }
    let step = if stride > 0 { stride } else { 4 };
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        out.push(read_f32_le(slice, i * step)? as f64);
    }
    Ok(out)
}

fn read_vec3_f32(json: &Value, bin: &[u8], acc_idx: usize) -> Result<Vec<Vec3>, String> {
    let (slice, count, comp, stride) = accessor_slice(json, bin, acc_idx)?;
    if comp != 5126 {
        return Err(format!("expected f32 VEC3 accessor {acc_idx}"));
    }
    let step = if stride > 0 { stride } else { 12 };
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let off = i * step;
        out.push(Vec3::new(
            read_f32_le(slice, off)? as f64,
            read_f32_le(slice, off + 4)? as f64,
            read_f32_le(slice, off + 8)? as f64,
        ));
    }
    Ok(out)
}

fn read_quat_f32(json: &Value, bin: &[u8], acc_idx: usize) -> Result<Vec<Quat>, String> {
    let (slice, count, comp, stride) = accessor_slice(json, bin, acc_idx)?;
    if comp != 5126 {
        return Err(format!("expected f32 VEC4 accessor {acc_idx}"));
    }
    let step = if stride > 0 { stride } else { 16 };
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let off = i * step;
        out.push(
            Quat::from_xyzw(
                read_f32_le(slice, off)? as f64,
                read_f32_le(slice, off + 4)? as f64,
                read_f32_le(slice, off + 8)? as f64,
                read_f32_le(slice, off + 12)? as f64,
            )
            .normalize(),
        );
    }
    Ok(out)
}

fn sample_vec3(times: &[f64], vals: &[Vec3], t: f64) -> Vec3 {
    if times.is_empty() || vals.is_empty() {
        return Vec3::ZERO;
    }
    if t <= times[0] || times.len() == 1 {
        return vals[0];
    }
    let last = times.len().min(vals.len()) - 1;
    if t >= times[last] {
        return vals[last];
    }
    let i = times.partition_point(|&tk| tk <= t).saturating_sub(1).min(last - 1);
    let dt = (times[i + 1] - times[i]).max(1e-9);
    let a = ((t - times[i]) / dt).clamp(0.0, 1.0);
    vals[i] * (1.0 - a) + vals[i + 1] * a
}

fn sample_quat(times: &[f64], vals: &[Quat], t: f64) -> Quat {
    if times.is_empty() || vals.is_empty() {
        return Quat::IDENTITY;
    }
    if t <= times[0] || times.len() == 1 {
        return vals[0];
    }
    let last = times.len().min(vals.len()) - 1;
    if t >= times[last] {
        return vals[last];
    }
    let i = times.partition_point(|&tk| tk <= t).saturating_sub(1).min(last - 1);
    let dt = (times[i + 1] - times[i]).max(1e-9);
    let a = ((t - times[i]) / dt).clamp(0.0, 1.0);
    vals[i].slerp(vals[i + 1], a)
}

/// Import an animated glTF 2.0 `.glb` (Mixamo, Blender, UE5, or BoneDry) into a canonical Z-up
/// `(RigGraph, Vec<Clip>)` suitable for inspection or `retarget(...)`.
pub fn import_glb_animated_bytes(bytes: &[u8]) -> Result<(RigGraph, Vec<Clip>), String> {
    if bytes.len() < 20 || &bytes[0..4] != b"glTF" {
        return Err("invalid GLB header".into());
    }
    let json_len = read_u32_le(bytes, 12)? as usize;
    let json_end = 20 + json_len;
    let json_raw = bytes.get(20..json_end).ok_or("truncated GLB JSON")?;
    let json_str = std::str::from_utf8(json_raw).map_err(|e| format!("invalid GLB JSON UTF-8: {e}"))?;
    let json: Value = serde_json::from_str(json_str)
        .map_err(|e| format!("invalid GLB JSON: {e}"))?;
    let bin: &[u8] = if json_end + 8 <= bytes.len() {
        let bin_len = read_u32_le(bytes, json_end)? as usize;
        bytes
            .get(json_end + 8..json_end + 8 + bin_len)
            .ok_or("truncated GLB BIN")?
    } else {
        &[]
    };

    let nodes = json["nodes"]
        .as_array()
        .ok_or("GLB missing nodes array")?;
    let n = nodes.len();
    let mut parent_of: Vec<Option<usize>> = vec![None; n];
    let mut rest_local_y: Vec<Transform> = Vec::with_capacity(n);
    for (ni, nd) in nodes.iter().enumerate() {
        rest_local_y.push(parse_node_local_tf(nd));
        if let Some(ch) = nd.get("children").and_then(|v| v.as_array()) {
            for c in ch {
                if let Some(ci) = c.as_u64().map(|v| v as usize) {
                    if ci < n {
                        parent_of[ci] = Some(ni);
                    }
                }
            }
        }
    }

    let eval_world_y = |locals: &[Transform]| -> Vec<Transform> {
        let mut world = vec![Transform::IDENTITY; n];
        let mut done = vec![false; n];
        fn visit(
            i: usize,
            parent_of: &[Option<usize>],
            locals: &[Transform],
            world: &mut [Transform],
            done: &mut [bool],
        ) {
            if done[i] {
                return;
            }
            world[i] = if let Some(p) = parent_of[i] {
                visit(p, parent_of, locals, world, done);
                world[p].compose(&locals[i])
            } else {
                locals[i]
            };
            done[i] = true;
        }
        for i in 0..n {
            visit(i, &parent_of, locals, &mut world, &mut done);
        }
        world
    };

    let rest_world_y = eval_world_y(&rest_local_y);
    let to_zup_tf = |tf: Transform| Transform {
        pos: gltf_to_z_up_vec3(tf.pos),
        rot: gltf_to_z_up_quat(tf.rot).normalize(),
        scale: Vec3::new(tf.scale.x, tf.scale.z, tf.scale.y),
    };

    let mut rig = RigGraph::new("imported_glb_rig");
    for (ni, nd) in nodes.iter().enumerate() {
        let name = nd["name"]
            .as_str()
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("node_{ni}"));
        let id = LinkId(ni);
        rig.links.push(Link {
            id,
            name,
            mesh: None,
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
            rest_world: to_zup_tf(rest_world_y[ni]),
            bone_tail_local: None,
            inertial: MassProperties::default(),
            is_static: false,
            tags: Vec::new(),
            skin: SkinBinding::Rigid { link_id: id },
        });
    }
    for (ni, p_opt) in parent_of.iter().enumerate() {
        if let Some(pi) = *p_opt {
            rig.add_joint_world(
                format!("j_{ni}"),
                LinkId(pi),
                LinkId(ni),
                JointKind::Ball {
                    swing_limit: None,
                    twist_limit: None,
                },
                rig.links[ni].rest_world.pos,
                Vec3::Z,
                0.0,
            );
        }
    }

    let mut clips = Vec::new();
    if let Some(anims) = json.get("animations").and_then(|v| v.as_array()) {
        for (ai, anim) in anims.iter().enumerate() {
            let cname = anim["name"]
                .as_str()
                .filter(|s| !s.is_empty())
                .map(ToOwned::to_owned)
                .unwrap_or_else(|| format!("clip_{ai}"));
            let samplers = anim["samplers"].as_array().map(Vec::as_slice).unwrap_or(&[]);
            let channels = anim["channels"].as_array().map(Vec::as_slice).unwrap_or(&[]);

            enum ChanData {
                Trans(Vec<f64>, Vec<Vec3>),
                Rot(Vec<f64>, Vec<Quat>),
                Scale(Vec<f64>, Vec<Vec3>),
            }
            let mut parsed: Vec<(usize, ChanData)> = Vec::new();
            let mut max_t = 0.0_f64;
            for ch in channels {
                let Some(target_node) = ch["target"]["node"].as_u64().map(|v| v as usize) else {
                    continue;
                };
                if target_node >= n {
                    continue;
                }
                let Some(path) = ch["target"]["path"].as_str() else { continue };
                let Some(si) = ch["sampler"].as_u64().map(|v| v as usize) else { continue };
                let Some(smp) = samplers.get(si) else { continue };
                let Some(in_acc) = smp["input"].as_u64().map(|v| v as usize) else { continue };
                let Some(out_acc) = smp["output"].as_u64().map(|v| v as usize) else { continue };
                let Ok(ts) = read_f32_scalars(&json, bin, in_acc) else { continue };
                if let Some(&last) = ts.last() {
                    max_t = max_t.max(last);
                }
                match path {
                    "translation" => {
                        if let Ok(vs) = read_vec3_f32(&json, bin, out_acc) {
                            parsed.push((target_node, ChanData::Trans(ts, vs)));
                        }
                    }
                    "rotation" => {
                        if let Ok(qs) = read_quat_f32(&json, bin, out_acc) {
                            parsed.push((target_node, ChanData::Rot(ts, qs)));
                        }
                    }
                    "scale" => {
                        if let Ok(vs) = read_vec3_f32(&json, bin, out_acc) {
                            parsed.push((target_node, ChanData::Scale(ts, vs)));
                        }
                    }
                    _ => {}
                }
            }
            if parsed.is_empty() {
                continue;
            }
            let dur = max_t.max(1.0 / 30.0);
            let mut clip = Clip::new(cname, dur, 30.0, false);
            let nf = clip.num_frames();
            let mut tracks: Vec<LinkTrack> = rig
                .links
                .iter()
                .map(|l| LinkTrack {
                    link_id: l.id,
                    link_name: l.name.clone(),
                    positions: Vec::with_capacity(nf),
                    rotations: Vec::with_capacity(nf),
                    scales: Vec::with_capacity(nf),
                })
                .collect();
            for &t in &clip.times {
                let mut locs = rest_local_y.clone();
                for (ni, data) in &parsed {
                    match data {
                        ChanData::Trans(ts, vs) => locs[*ni].pos = sample_vec3(ts, vs, t),
                        ChanData::Rot(ts, qs) => locs[*ni].rot = sample_quat(ts, qs, t),
                        ChanData::Scale(ts, vs) => locs[*ni].scale = sample_vec3(ts, vs, t),
                    }
                }
                let world_y = eval_world_y(&locs);
                for (tr, wy) in tracks.iter_mut().zip(world_y.iter()) {
                    let wz = to_zup_tf(*wy);
                    tr.positions.push(wz.pos);
                    tr.rotations.push(wz.rot);
                    tr.scales.push(wz.scale);
                }
            }
            clip.link_tracks = tracks;
            clips.push(clip);
        }
    }
    Ok((rig, clips))
}
