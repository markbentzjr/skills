//! Spine 4.1/4.2 JSON Skeleton & Animation Exporter Addon (`bonedry-spine`).
//!
//! Exports any BoneDry [`Rig2D`] + [`Clip2D`] into standard Spine 4.2 `.spine.json` format
//! (Y-up, CCW degrees, pixel-scaled by `rig.ppu`), including hierarchical bones, painter's-order
//! slots, IK/path/transform constraints, mesh/weighted-mesh skins, and bone + drawOrder timelines.

use bonedry_core::d2::angle_diff;
use bonedry_core::{
    AddonManifest, BoneDryAddon, Clip2D, ExportArtifact, ExportContext, ExportContext2D,
    ExporterAddon, LinkId, Rig2D, Transform2D,
};
use serde_json::{json, Map, Value};
use std::collections::{HashMap, VecDeque};

fn rgba_hex_spine(c: [f32; 4]) -> String {
    let r = (c[0].clamp(0.0, 1.0) * 255.0).round() as u8;
    let g = (c[1].clamp(0.0, 1.0) * 255.0).round() as u8;
    let b = (c[2].clamp(0.0, 1.0) * 255.0).round() as u8;
    let a = (c[3].clamp(0.0, 1.0) * 255.0).round() as u8;
    format!("{r:02x}{g:02x}{b:02x}{a:02x}")
}

/// Emit a Spine 4.2 JSON document for `rig` and optional `clip`.
pub fn emit_spine_json(rig: &Rig2D, clip: Option<&Clip2D>) -> Result<Vec<u8>, String> {
    let ppu = rig.ppu.max(1.0);
    let (tree_joints, _) = rig.partition_spanning_tree();

    // Parent map and BFS topological bone order (Spine requires parents before children)
    let mut parent_of: HashMap<LinkId, LinkId> = HashMap::new();
    let mut children_of: HashMap<LinkId, Vec<LinkId>> = HashMap::new();
    for jid in &tree_joints {
        let j = &rig.joints[jid.0];
        parent_of.insert(j.child, j.parent);
        children_of.entry(j.parent).or_default().push(j.child);
    }

    let mut bone_order: Vec<LinkId> = Vec::with_capacity(rig.links.len());
    let mut visited = vec![false; rig.links.len()];
    if !rig.links.is_empty() {
        let mut q = VecDeque::new();
        q.push_back(rig.root);
        visited[rig.root.0] = true;
        while let Some(u) = q.pop_front() {
            bone_order.push(u);
            if let Some(ch) = children_of.get(&u) {
                for &v in ch {
                    if !visited[v.0] {
                        visited[v.0] = true;
                        q.push_back(v);
                    }
                }
            }
        }
        // Attach any disconnected dynamic bodies under root
        for l in &rig.links {
            if !visited[l.id.0] {
                bone_order.push(l.id);
                parent_of.insert(l.id, rig.root);
            }
        }
    }

    // 1. Bones array (local relative to parent rest transform)
    let mut bones_json = Vec::with_capacity(bone_order.len());
    let mut rest_local_by_link: HashMap<LinkId, Transform2D> = HashMap::new();
    for &lid in &bone_order {
        let link = &rig.links[lid.0];
        let local_tf = if let Some(&pid) = parent_of.get(&lid) {
            rig.links[pid.0].rest_world.inverse().compose(&link.rest_world)
        } else {
            link.rest_world
        };
        rest_local_by_link.insert(lid, local_tf);

        let mut obj = Map::new();
        obj.insert("name".into(), json!(link.name));
        if let Some(&pid) = parent_of.get(&lid) {
            obj.insert("parent".into(), json!(rig.links[pid.0].name));
        }
        if let Some(len) = link.bone_length {
            obj.insert("length".into(), json!((len * ppu * 100.0).round() / 100.0));
        }
        obj.insert("x".into(), json!((local_tf.pos.x * ppu * 100.0).round() / 100.0));
        obj.insert("y".into(), json!((local_tf.pos.y * ppu * 100.0).round() / 100.0));
        obj.insert(
            "rotation".into(),
            json!((local_tf.rot.angle().to_degrees() * 100.0).round() / 100.0),
        );
        if (local_tf.scale.x - 1.0).abs() > 1e-4 {
            obj.insert("scaleX".into(), json!(local_tf.scale.x));
        }
        if (local_tf.scale.y - 1.0).abs() > 1e-4 {
            obj.insert("scaleY".into(), json!(local_tf.scale.y));
        }
        if !link.inherit_rotation && !link.inherit_scale {
            obj.insert("transform".into(), json!("noRotationOrReflection"));
        } else if !link.inherit_scale {
            obj.insert("transform".into(), json!("noScale"));
        }
        bones_json.push(Value::Object(obj));
    }

    // 2. Slots sorted back-to-front by z_order
    let draw_order = rig.draw_order_links();
    let mut slots_json = Vec::new();
    let mut default_attachments = Map::new();

    for &lid in &draw_order {
        let link = &rig.links[lid.0];
        let Some(ref mesh) = link.mesh else { continue };
        let slot_name = format!("slot_{}", link.name);
        slots_json.push(json!({
            "name": slot_name,
            "bone": link.name,
            "color": rgba_hex_spine(mesh.style.fill),
            "attachment": link.name,
        }));

        let vertices: Vec<f64> = mesh
            .positions
            .iter()
            .flat_map(|p| [(p.x * ppu * 100.0).round() / 100.0, (p.y * ppu * 100.0).round() / 100.0])
            .collect();
        let uvs: Vec<f32> = mesh.uvs.iter().flat_map(|uv| [uv[0], 1.0 - uv[1]]).collect();
        let triangles: Vec<u32> = mesh.indices.iter().flat_map(|t| [t[0], t[1], t[2]]).collect();

        let mut att_map = Map::new();
        att_map.insert(
            link.name.clone(),
            json!({
                "type": "mesh",
                "uvs": uvs,
                "triangles": triangles,
                "vertices": vertices,
                "hull": mesh.outline.len(),
            }),
        );
        default_attachments.insert(slot_name, Value::Object(att_map));
    }

    // Skinned meshes exported as Spine weighted mesh attachments
    for sm in &rig.skinned_meshes {
        let slot_name = format!("slot_{}", sm.name);
        let root_name = rig.links[rig.root.0].name.clone();
        slots_json.push(json!({
            "name": slot_name,
            "bone": root_name,
            "color": rgba_hex_spine(sm.mesh.style.fill),
            "attachment": sm.name,
        }));

        let mut bone_idx_lookup: HashMap<LinkId, usize> = HashMap::new();
        for (idx, &lid) in bone_order.iter().enumerate() {
            bone_idx_lookup.insert(lid, idx);
        }

        // Spine weighted vertex encoding: [count, boneIdx, lx, ly, weight, ...]
        let mut weighted_verts: Vec<f64> = Vec::new();
        for (vi, &p_mesh) in sm.mesh.positions.iter().enumerate() {
            let p_world = sm.rest_world.transform_point(p_mesh);
            let active: Vec<(usize, f32)> = (0..4)
                .filter(|&k| sm.weights[vi][k] > 1e-4)
                .map(|k| (sm.joints[vi][k] as usize, sm.weights[vi][k]))
                .collect();
            weighted_verts.push(active.len() as f64);
            for (local_bi, w) in active {
                let lid = sm.joint_links[local_bi.min(sm.joint_links.len() - 1)];
                let spine_bi = bone_idx_lookup.get(&lid).copied().unwrap_or(0);
                let p_bone = rig.links[lid.0].rest_world.inverse().transform_point(p_world);
                weighted_verts.push(spine_bi as f64);
                weighted_verts.push((p_bone.x * ppu * 100.0).round() / 100.0);
                weighted_verts.push((p_bone.y * ppu * 100.0).round() / 100.0);
                weighted_verts.push(w as f64);
            }
        }
        let uvs: Vec<f32> = sm.mesh.uvs.iter().flat_map(|uv| [uv[0], 1.0 - uv[1]]).collect();
        let triangles: Vec<u32> = sm.mesh.indices.iter().flat_map(|t| [t[0], t[1], t[2]]).collect();
        let mut att_map = Map::new();
        att_map.insert(
            sm.name.clone(),
            json!({
                "type": "mesh",
                "uvs": uvs,
                "triangles": triangles,
                "vertices": weighted_verts,
                "hull": sm.mesh.outline.len(),
            }),
        );
        default_attachments.insert(slot_name, Value::Object(att_map));
    }

    // 2D XPBD Cloth garments exported as Spine mesh attachments (with native `deform` timelines below)
    let root_name_slots = rig.links[rig.root.0].name.clone();
    let root_rest_inv = rig.links[rig.root.0].rest_world.inverse();
    for cloth in &rig.cloths {
        let slot_name = format!("slot_cloth_{}", cloth.name);
        let slot_entry = json!({
            "name": slot_name,
            "bone": root_name_slots,
            "color": rgba_hex_spine(cloth.color),
            "attachment": cloth.name,
        });
        if cloth.z_order < 0 {
            slots_json.insert(0, slot_entry);
        } else {
            slots_json.push(slot_entry);
        }
        let vertices: Vec<f64> = cloth
            .rest_positions
            .iter()
            .flat_map(|&p| {
                let lp = root_rest_inv.transform_point(p);
                [(lp.x * ppu * 100.0).round() / 100.0, (lp.y * ppu * 100.0).round() / 100.0]
            })
            .collect();
        let uvs: Vec<f32> = cloth.uvs.iter().flat_map(|uv| [uv[0], 1.0 - uv[1]]).collect();
        let triangles: Vec<u32> = cloth.triangles.iter().flat_map(|t| [t[0], t[1], t[2]]).collect();
        let mut att_map = Map::new();
        att_map.insert(
            cloth.name.clone(),
            json!({
                "type": "mesh",
                "uvs": uvs,
                "triangles": triangles,
                "vertices": vertices,
                "hull": cloth.outline_indices.len(),
            }),
        );
        default_attachments.insert(slot_name, Value::Object(att_map));
    }

    // 3. Synthesize dedicated Spine IK target bones (appended after skeleton bones so weighted mesh bone indices stay valid)
    let root_rest = rig.links[rig.root.0].rest_world;
    let root_name = rig.links[rig.root.0].name.clone();
    let mut ik_target_info: Vec<(String, LinkId, bonedry_core::Vec2, bonedry_core::Vec2)> =
        Vec::with_capacity(rig.ik_constraints.len());
    let mut ik_json: Vec<Value> = Vec::with_capacity(rig.ik_constraints.len());

    for (i, ik) in rig.ik_constraints.iter().enumerate() {
        let target_name = format!("ik_target_{}", ik.name);
        let tip_lid = ik.bones.last().copied().unwrap_or(rig.root);
        let tip_local = bonedry_core::Vec2::new(
            rig.links[tip_lid.0].bone_length.unwrap_or(0.0),
            0.0,
        );
        let rest_tip_world = rig.links[tip_lid.0].rest_world.transform_point(tip_local);
        let rest_target_local = root_rest.inverse().transform_point(rest_tip_world);

        bones_json.push(json!({
            "name": target_name,
            "parent": root_name,
            "x": (rest_target_local.x * ppu * 100.0).round() / 100.0,
            "y": (rest_target_local.y * ppu * 100.0).round() / 100.0,
        }));
        ik_target_info.push((target_name.clone(), tip_lid, tip_local, rest_target_local));

        let bnames: Vec<&str> = ik.bones.iter().map(|b| rig.links[b.0].name.as_str()).collect();
        ik_json.push(json!({
            "name": ik.name,
            "order": i,
            "bones": bnames,
            "target": target_name,
            "mix": ik.mix,
            "softness": (ik.softness * ppu * 100.0).round() / 100.0,
            "bendPositive": ik.bend_dir >= 0,
            "stretch": ik.stretch,
        }));
    }

    let transform_json: Vec<Value> = rig
        .transform_constraints
        .iter()
        .enumerate()
        .map(|(i, tc)| {
            json!({
                "name": tc.name,
                "order": rig.ik_constraints.len() + i,
                "bones": [rig.links[tc.bone.0].name],
                "target": rig.links[tc.target.0].name,
                "mixRotate": tc.rot_mix,
                "mixX": tc.pos_mix,
                "mixY": tc.pos_mix,
                "mixScaleX": tc.scale_mix,
                "mixScaleY": tc.scale_mix,
                "rotation": tc.offset_angle.to_degrees(),
            })
        })
        .collect();

    // Emit 2D attachment sockets as Spine child bones
    for sock in &rig.sockets {
        let parent_name = &rig.links[sock.parent.0].name;
        bones_json.push(json!({
            "name": format!("socket_{}", sock.name),
            "parent": parent_name,
            "x": (sock.local_offset.x * ppu * 100.0).round() / 100.0,
            "y": (sock.local_offset.y * ppu * 100.0).round() / 100.0,
            "rotation": (sock.local_angle.to_degrees() * 100.0).round() / 100.0,
        }));
    }

    // 4. Animations map (exports ALL clips in `pack_clips([...])` + native Spine events & deform timelines!)
    let mut animations = Map::new();
    let mut events_defs = Map::new();
    if let Some(primary_clip) = clip {
        for c in primary_clip.all_clips() {
        let mut bones_anim = Map::new();
        let n = c.num_frames();
        for &lid in &bone_order {
            let link = &rig.links[lid.0];
            let Some(&rest_local) = rest_local_by_link.get(&lid) else { continue };
            let rest_local_ang = rest_local.rot.angle();

            let mut rot_keys = Vec::with_capacity(n);
            let mut trans_keys = Vec::with_capacity(n);
            let mut scale_keys = Vec::with_capacity(n);
            let mut shear_keys = Vec::with_capacity(n);
            let mut has_scale = false;
            let mut has_shear = false;

            for fi in 0..n {
                let t = c.times[fi];
                let w_tf = c.sample_link_pose(lid, t).unwrap_or(link.rest_world);
                let cur_local = if let Some(&pid) = parent_of.get(&lid) {
                    let p_tf = c.sample_link_pose(pid, t).unwrap_or(rig.links[pid.0].rest_world);
                    p_tf.inverse().compose(&w_tf)
                } else {
                    w_tf
                };
                let d_rot = angle_diff(rest_local_ang, cur_local.rot.angle()).to_degrees();
                let d_pos = (cur_local.pos - rest_local.pos) * ppu;
                rot_keys.push(json!({ "time": t, "value": (d_rot * 100.0).round() / 100.0 }));
                trans_keys.push(json!({
                    "time": t,
                    "x": (d_pos.x * 100.0).round() / 100.0,
                    "y": (d_pos.y * 100.0).round() / 100.0,
                }));
                let sx = cur_local.scale.x / rest_local.scale.x.max(1e-6);
                let sy = cur_local.scale.y / rest_local.scale.y.max(1e-6);
                if (sx - 1.0).abs() > 1e-3 || (sy - 1.0).abs() > 1e-3 {
                    has_scale = true;
                }
                scale_keys.push(json!({ "time": t, "x": sx, "y": sy }));
                if cur_local.shear.x.abs() > 1e-4 || cur_local.shear.y.abs() > 1e-4 {
                    has_shear = true;
                }
                shear_keys.push(json!({
                    "time": t,
                    "x": cur_local.shear.x.to_degrees(),
                    "y": cur_local.shear.y.to_degrees(),
                }));
            }

            let mut track_obj = Map::new();
            track_obj.insert("rotate".into(), Value::Array(rot_keys));
            track_obj.insert("translate".into(), Value::Array(trans_keys));
            if has_scale {
                track_obj.insert("scale".into(), Value::Array(scale_keys));
            }
            if has_shear {
                track_obj.insert("shear".into(), Value::Array(shear_keys));
            }
            bones_anim.insert(link.name.clone(), Value::Object(track_obj));
        }

        // Animated translate timelines for dedicated IK target bones
        for (target_name, tip_lid, tip_local, rest_target_local) in &ik_target_info {
            let mut trans_keys = Vec::with_capacity(n);
            for fi in 0..n {
                let t = c.times[fi];
                let r_tf = c.sample_link_pose(rig.root, t).unwrap_or(root_rest);
                let tip_tf = c
                    .sample_link_pose(*tip_lid, t)
                    .unwrap_or(rig.links[tip_lid.0].rest_world);
                let tip_world = tip_tf.transform_point(*tip_local);
                let cur_local = r_tf.inverse().transform_point(tip_world);
                let d_pos = (cur_local - *rest_target_local) * ppu;
                trans_keys.push(json!({
                    "time": t,
                    "x": (d_pos.x * 100.0).round() / 100.0,
                    "y": (d_pos.y * 100.0).round() / 100.0,
                }));
            }
            let mut track_obj = Map::new();
            track_obj.insert("translate".into(), Value::Array(trans_keys));
            bones_anim.insert(target_name.clone(), Value::Object(track_obj));
        }

        let mut anim_obj = Map::new();
        anim_obj.insert("bones".into(), Value::Object(bones_anim));

        // Native Spine 4.2 `events` timeline
        if !c.events.is_empty() {
            let mut ev_keys = Vec::with_capacity(c.events.len());
            for ev in &c.events {
                events_defs.entry(ev.name.clone()).or_insert_with(|| json!({}));
                let mut item = Map::new();
                item.insert("time".into(), json!(ev.time));
                item.insert("name".into(), json!(ev.name));
                if let Some(ref val) = ev.value {
                    item.insert("string".into(), json!(val));
                }
                ev_keys.push(Value::Object(item));
            }
            anim_obj.insert("events".into(), Value::Array(ev_keys));
        }

        // Native Spine 4.2 slot attachment swap timelines (`SlotSwap2D`)
        if !c.slot_swaps.is_empty() {
            let mut slots_anim: HashMap<String, Vec<Value>> = HashMap::new();
            for sw in &c.slot_swaps {
                slots_anim
                    .entry(sw.slot.clone())
                    .or_default()
                    .push(json!({ "time": sw.time, "name": sw.attachment }));
            }
            let mut s_map = Map::new();
            for (slot, keys) in slots_anim {
                s_map.insert(slot, json!({ "attachment": keys }));
            }
            anim_obj.insert("slots".into(), Value::Object(s_map));
        }

        // Native Spine 4.2 `deform` timelines for 2D XPBD cloth garments
        if !rig.cloths.is_empty() && !c.cloth_tracks.is_empty() {
            let mut slot_deforms = Map::new();
            for cloth in &rig.cloths {
                let Some(ct) = c.cloth_tracks.iter().find(|t| t.garment_name == cloth.name) else {
                    continue;
                };
                let mut deform_keys = Vec::with_capacity(n);
                for fi in 0..n.min(ct.frames.len()) {
                    let t = c.times[fi];
                    let r_tf = c.sample_link_pose(rig.root, t).unwrap_or(root_rest);
                    let r_inv = r_tf.inverse();
                    let mut deltas = Vec::with_capacity(cloth.rest_positions.len() * 2);
                    for (&p_cur, &p_rest) in ct.frames[fi].iter().zip(cloth.rest_positions.iter()) {
                        let cur_l = r_inv.transform_point(p_cur);
                        let rest_l = root_rest_inv.transform_point(p_rest);
                        let d = (cur_l - rest_l) * ppu;
                        deltas.push((d.x * 100.0).round() / 100.0);
                        deltas.push((d.y * 100.0).round() / 100.0);
                    }
                    deform_keys.push(json!({ "time": t, "vertices": deltas }));
                }
                let mut att_deform = Map::new();
                att_deform.insert(cloth.name.clone(), json!({ "deform": deform_keys }));
                slot_deforms.insert(format!("slot_cloth_{}", cloth.name), Value::Object(att_deform));
            }
            if !slot_deforms.is_empty() {
                let mut skins_deform = Map::new();
                skins_deform.insert("default".into(), Value::Object(slot_deforms));
                anim_obj.insert("attachments".into(), Value::Object(skins_deform));
            }
        }
        if !c.draw_order_events.is_empty() {
            let base_slots: Vec<LinkId> = draw_order
                .iter()
                .copied()
                .filter(|&id| rig.links[id.0].mesh.is_some())
                .collect();
            let mut do_keys = Vec::new();
            for ev in &c.draw_order_events {
                let mut offsets = Vec::new();
                for (new_pos, &lid) in ev.order.iter().enumerate() {
                    if let Some(old_pos) = base_slots.iter().position(|&b| b == lid) {
                        let off = new_pos as isize - old_pos as isize;
                        if off != 0 {
                            offsets.push(json!({
                                "slot": format!("slot_{}", rig.links[lid.0].name),
                                "offset": off,
                            }));
                        }
                    }
                }
                do_keys.push(json!({ "time": ev.time, "offsets": offsets }));
            }
            anim_obj.insert("drawOrder".into(), Value::Array(do_keys));
        }
        animations.insert(c.name.clone(), Value::Object(anim_obj));
        }
    }

    let doc = json!({
        "skeleton": {
            "spine": "4.2.00",
            "name": rig.name,
            "fps": clip.map(|c| c.fps).unwrap_or(30.0),
            "ppu": ppu,
        },
        "bones": bones_json,
        "slots": slots_json,
        "ik": ik_json,
        "transform": transform_json,
        "events": events_defs,
        "skins": [
            {
                "name": "default",
                "attachments": default_attachments,
            }
        ],
        "animations": animations,
    });

    serde_json::to_vec_pretty(&doc).map_err(|e| format!("failed to serialize .spine.json: {e}"))
}

pub struct SpineJsonExporter;

impl ExporterAddon for SpineJsonExporter {
    fn id(&self) -> &str {
        "spine.json"
    }

    fn extensions(&self) -> &[&str] {
        &[]
    }

    fn export(&self, _ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        Err("Spine exporter (.spine.json) targets 2D rigs".into())
    }

    fn extensions_2d(&self) -> &[&str] {
        &[".spine.json"]
    }

    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        let bytes = emit_spine_json(ctx.rig, ctx.clip)?;
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes,
            mime: "application/json".into(),
        }])
    }
}

pub struct SpineAddon;

impl BoneDryAddon for SpineAddon {
    fn manifest(&self) -> AddonManifest {
        AddonManifest {
            id: "bonedry-spine".into(),
            version: env!("CARGO_PKG_VERSION").into(),
            description: "Spine 4.2 JSON 2D skeletal animation exporter (.spine.json) with IK, skins, weighted meshes, and draw-order timelines".into(),
            extensions: vec![".spine.json".into()],
            profiles: vec!["spine42".into()],
        }
    }

    fn exporters(&self) -> Vec<Box<dyn ExporterAddon>> {
        vec![Box::new(SpineJsonExporter)]
    }
}
