use bonedry_bind::{bake_twist_bones, TwistBakeSpec};
use bonedry_core::{
    AddonManifest, BoneDryAddon, Clip, Clip2D, ExportArtifact, ExportContext, ExportContext2D,
    ExporterAddon, LinkId, LintIssue, LintReport, LintSeverity, Rig2D, RigGraph, RigProfileAddon,
    StateMachineSpec,
};
use bonedry_export::export_glb_bytes;
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::fmt::Write;
use std::path::{Path, PathBuf};

/// Map BoneDry semantic bones to Godot 4 `SkeletonProfileHumanoid` standard bone names.
pub fn build_godot_humanoid_bonemap(rig: &RigGraph) -> BTreeMap<&'static str, String> {
    let mut map = BTreeMap::new();
    let pairs: &[(&'static str, &[&str])] = &[
        ("Root", &["root"]),
        ("Hips", &["pelvis", "hips"]),
        ("Spine", &["spine", "spine_01"]),
        ("Chest", &["chest", "spine_03"]),
        ("Head", &["head"]),
        ("LeftUpperLeg", &["thigh_L", "thigh_l"]),
        ("LeftLowerLeg", &["shin_L", "calf_l"]),
        ("LeftFoot", &["foot_L", "foot_l"]),
        ("RightUpperLeg", &["thigh_R", "thigh_r"]),
        ("RightLowerLeg", &["shin_R", "calf_r"]),
        ("RightFoot", &["foot_R", "foot_r"]),
        ("LeftUpperArm", &["upper_arm_L", "upperarm_l"]),
        ("LeftLowerArm", &["forearm_L", "lowerarm_l"]),
        ("RightUpperArm", &["upper_arm_R", "upperarm_r"]),
        ("RightLowerArm", &["forearm_R", "lowerarm_r"]),
    ];
    for &(godot_bone, cands) in pairs {
        for &c in cands {
            if let Some(l) = rig.link_by_name(c) {
                map.insert(godot_bone, l.name.clone());
                break;
            }
        }
    }
    map
}

/// Emit a native Godot 4 `.bonemap.tres` text resource targeting `SkeletonProfileHumanoid`.
pub fn emit_godot_bonemap_tres(rig: &RigGraph) -> String {
    let map = build_godot_humanoid_bonemap(rig);
    let mut out = String::with_capacity(1024);
    let _ = writeln!(out, "[gd_resource type=\"BoneMap\" load_steps=2 format=3]\n");
    let _ = writeln!(out, "[sub_resource type=\"SkeletonProfileHumanoid\" id=\"SkeletonProfileHumanoid_1\"]\n");
    let _ = writeln!(out, "[resource]");
    let _ = writeln!(out, "profile = SubResource(\"SkeletonProfileHumanoid_1\")");
    for (profile_bone, src_bone) in &map {
        let _ = writeln!(out, "bone_map/{profile_bone} = &\"{src_bone}\"");
    }
    out
}

fn companion_bonemap_path(base: &Path) -> PathBuf {
    let mut p = base.to_path_buf();
    let fname = base.file_name().and_then(|s| s.to_str()).unwrap_or("rig");
    let stem = fname.strip_suffix(".godot.glb").unwrap_or(fname);
    p.set_file_name(format!("{stem}.bonemap.tres"));
    p
}

pub struct GodotRigProfile;

impl RigProfileAddon for GodotRigProfile {
    fn id(&self) -> &str {
        "godot4.humanoid"
    }

    fn description(&self) -> &str {
        "Godot 4 SkeletonProfileHumanoid rig profile (RH Y-up meters, <=4 skin influences, .bonemap.tres)"
    }

    fn validate(&self, rig: &RigGraph) -> LintReport {
        let mut rep = LintReport::default();
        if !rig.skinned_meshes.is_empty() {
            let map = build_godot_humanoid_bonemap(rig);
            if !map.contains_key("Hips") {
                rep.push(LintIssue {
                    severity: LintSeverity::Warning,
                    code: "GODOT_MISSING_HIPS".into(),
                    message: "SkeletonProfileHumanoid expects a 'pelvis'/'hips' bone for retargeting".into(),
                    time_range: None,
                    links: Vec::new(),
                    contact_point: None,
                });
            }
        }
        rep
    }
}

pub struct GodotGlbExporter;

impl ExporterAddon for GodotGlbExporter {
    fn id(&self) -> &str {
        "godot.glb"
    }

    fn extensions(&self) -> &[&str] {
        &[".godot.glb"]
    }

    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let mut g_rig = ctx.rig.clone();
        let mut g_clip = ctx.clip.cloned();

        // Bake twist bones on arms for Godot 4 GPU LBS shader quality
        if !g_rig.skinned_meshes.is_empty() {
            for tname in ["forearm_L", "forearm_R"] {
                if let Some(lid) = g_rig.link_id(tname) {
                    let _ = bake_twist_bones(
                        &mut g_rig,
                        g_clip.as_mut(),
                        &TwistBakeSpec { limb_link: lid, count: 2 },
                    );
                }
            }
        }

        let glb_bytes = export_glb_bytes(&g_rig, g_clip.as_ref())?;
        let mut artifacts = vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes: glb_bytes,
            mime: "model/gltf-binary".into(),
        }];

        // Emit SkeletonProfileHumanoid .bonemap.tres whenever humanoid bones are present
        let bmap = build_godot_humanoid_bonemap(&g_rig);
        if !bmap.is_empty() {
            let tres = emit_godot_bonemap_tres(&g_rig);
            artifacts.push(ExportArtifact {
                path: companion_bonemap_path(&ctx.requested_path),
                bytes: tres.into_bytes(),
                mime: "text/plain".into(),
            });
        }
        Ok(artifacts)
    }
}

/// Emit a native Godot 4 `.godot2d.tscn` scene with `Skeleton2D`, nested `Bone2D` hierarchy
/// (converted to Godot Y-down pixels via `rig.ppu`), `Polygon2D` meshes, and `AnimationPlayer`.
pub fn emit_godot2d_tscn(rig: &Rig2D, clip: Option<&Clip2D>) -> String {
    let ppu = rig.ppu.max(1.0);
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut parent_of: HashMap<LinkId, LinkId> = HashMap::new();
    let mut children_of: HashMap<LinkId, Vec<LinkId>> = HashMap::new();
    for jid in &tree_joints {
        let j = &rig.joints[jid.0];
        parent_of.insert(j.child, j.parent);
        children_of.entry(j.parent).or_default().push(j.child);
    }

    // BFS order so parent nodes are declared before children in .tscn
    let mut order = Vec::with_capacity(rig.links.len());
    let mut visited = vec![false; rig.links.len()];
    if !rig.links.is_empty() {
        let mut q = VecDeque::new();
        q.push_back(rig.root);
        visited[rig.root.0] = true;
        while let Some(u) = q.pop_front() {
            order.push(u);
            if let Some(ch) = children_of.get(&u) {
                for &v in ch {
                    if !visited[v.0] {
                        visited[v.0] = true;
                        q.push_back(v);
                    }
                }
            }
        }
        for l in &rig.links {
            if !visited[l.id.0] {
                order.push(l.id);
            }
        }
    }

    // Build Godot node paths under Skeleton2D
    let mut node_path: HashMap<LinkId, String> = HashMap::new();
    for &lid in &order {
        let name = &rig.links[lid.0].name;
        let path = if let Some(&pid) = parent_of.get(&lid) {
            format!("{}/{name}", node_path.get(&pid).map(String::as_str).unwrap_or("Skeleton2D"))
        } else {
            format!("Skeleton2D/{name}")
        };
        node_path.insert(lid, path);
    }

    let mut out = String::with_capacity(6144);
    let has_ik = !rig.ik_constraints.is_empty();
    let all_clips_vec: Vec<&bonedry_core::Clip2D> = clip.map(|c| c.all_clips()).unwrap_or_default();
    let all_hitboxes: Vec<(String, LinkId, bonedry_core::Vec2, f64)> = {
        let mut seen = std::collections::HashSet::new();
        let mut list = Vec::new();
        for c in &all_clips_vec {
            for hb in &c.hitboxes {
                if seen.insert(hb.name.clone()) {
                    list.push((hb.name.clone(), hb.bone, hb.local_offset, hb.radius));
                }
            }
        }
        list
    };
    let load_steps = 1
        + if !all_clips_vec.is_empty() { 1 + all_clips_vec.len() } else { 0 }
        + all_hitboxes.len()
        + if has_ik { 1 + rig.ik_constraints.len() } else { 0 };
    let _ = writeln!(out, "[gd_scene load_steps={load_steps} format=3]\n");

    for (hbi, (_, _, _, rad)) in all_hitboxes.iter().enumerate() {
        let _ = writeln!(out, "[sub_resource type=\"CircleShape2D\" id=\"HitboxShape_{hbi}\"]");
        let _ = writeln!(out, "radius = {:.2}\n", rad * ppu);
    }

    // Precompute Godot-space IK rest targets
    let mut ik_targets: Vec<(String, LinkId, bonedry_core::Vec2, bonedry_core::Vec2)> =
        Vec::with_capacity(rig.ik_constraints.len());
    for ik in &rig.ik_constraints {
        let tip_lid = ik.bones.last().copied().unwrap_or(rig.root);
        let tip_local = bonedry_core::Vec2::new(
            rig.links[tip_lid.0].bone_length.unwrap_or(0.0),
            0.0,
        );
        let rest_tip = rig.links[tip_lid.0].rest_world.transform_point(tip_local);
        ik_targets.push((format!("ik_target_{}", ik.name), tip_lid, tip_local, rest_tip));
    }

    // SkeletonModificationStack2D + per-IK sub-resources (TwoBoneIK or FABRIK)
    if has_ik {
        for (idx, ik) in rig.ik_constraints.iter().enumerate() {
            let target_node = &ik_targets[idx].0;
            if ik.bones.len() == 2 {
                let b0 = node_path.get(&ik.bones[0]).map(String::as_str).unwrap_or("Skeleton2D");
                let b1 = node_path.get(&ik.bones[1]).map(String::as_str).unwrap_or("Skeleton2D");
                let _ = writeln!(
                    out,
                    "[sub_resource type=\"SkeletonModification2DTwoBoneIK\" id=\"ModIK_{idx}\"]"
                );
                let _ = writeln!(out, "target_nodepath = NodePath(\"../{target_node}\")");
                let _ = writeln!(out, "flip_bend_direction = {}", ik.bend_dir > 0);
                let _ = writeln!(
                    out,
                    "joint_one_bone2d_node = NodePath(\"{}\")",
                    b0.strip_prefix("Skeleton2D/").unwrap_or(b0)
                );
                let _ = writeln!(
                    out,
                    "joint_two_bone2d_node = NodePath(\"{}\")\n",
                    b1.strip_prefix("Skeleton2D/").unwrap_or(b1)
                );
            } else {
                let _ = writeln!(
                    out,
                    "[sub_resource type=\"SkeletonModification2DFABRIK\" id=\"ModIK_{idx}\"]"
                );
                let _ = writeln!(out, "target_nodepath = NodePath(\"../{target_node}\")");
                let _ = writeln!(out, "fabrik_data_chain_length = {}", ik.bones.len());
                for (bi, &blid) in ik.bones.iter().enumerate() {
                    let bp = node_path.get(&blid).map(String::as_str).unwrap_or("Skeleton2D");
                    let _ = writeln!(
                        out,
                        "joint_data/{bi}/bone2d_node = NodePath(\"{}\")",
                        bp.strip_prefix("Skeleton2D/").unwrap_or(bp)
                    );
                }
                let _ = writeln!(out);
            }
        }
        let _ = writeln!(
            out,
            "[sub_resource type=\"SkeletonModificationStack2D\" id=\"ModStack_1\"]"
        );
        let _ = writeln!(out, "enabled = true");
        let _ = writeln!(out, "modification_count = {}", rig.ik_constraints.len());
        for idx in 0..rig.ik_constraints.len() {
            let _ = writeln!(out, "modifications/{idx} = SubResource(\"ModIK_{idx}\")");
        }
        let _ = writeln!(out);
    }

    if !all_clips_vec.is_empty() {
        let mut lib_entries = Vec::with_capacity(all_clips_vec.len());
        for (ci, c) in all_clips_vec.iter().enumerate() {
            let anim_id = format!("Animation_{}", ci + 1);
            lib_entries.push(format!("\"{}\": SubResource(\"{anim_id}\")", c.name));
            let _ = writeln!(out, "[sub_resource type=\"Animation\" id=\"{anim_id}\"]");
            let _ = writeln!(out, "resource_name = \"{}\"", c.name);
            let _ = writeln!(out, "length = {:.4}", c.duration);
            let _ = writeln!(out, "loop_mode = {}", if c.looped { 1 } else { 0 });
            let mut track_idx = 0usize;
            let times_s: String = c
                .times
                .iter()
                .map(|t| format!("{t:.4}"))
                .collect::<Vec<_>>()
                .join(", ");
            for &lid in &order {
                let Some(npath) = node_path.get(&lid) else { continue };
                let n = c.num_frames();
                let mut pos_vals = Vec::with_capacity(n);
                let mut rot_vals = Vec::with_capacity(n);
                for fi in 0..n {
                    let t = c.times[fi];
                    let w_tf = c.sample_link_pose(lid, t).unwrap_or(rig.links[lid.0].rest_world);
                    let local_tf = if let Some(&pid) = parent_of.get(&lid) {
                        let p_tf = c.sample_link_pose(pid, t).unwrap_or(rig.links[pid.0].rest_world);
                        p_tf.inverse().compose(&w_tf)
                    } else {
                        w_tf
                    };
                    pos_vals.push(format!("Vector2({:.2}, {:.2})", local_tf.pos.x * ppu, -local_tf.pos.y * ppu));
                    rot_vals.push(format!("{:.5}", -local_tf.rot.angle()));
                }
                let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                let _ = writeln!(out, "tracks/{track_idx}/path = NodePath(\"{npath}:position\")");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({times_s}), \"values\": [{}] }}",
                    pos_vals.join(", ")
                );
                track_idx += 1;
                let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                let _ = writeln!(out, "tracks/{track_idx}/path = NodePath(\"{npath}:rotation\")");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({times_s}), \"values\": [{}] }}",
                    rot_vals.join(", ")
                );
                track_idx += 1;
            }
            for (target_node, tip_lid, tip_local, _) in &ik_targets {
                let mut pos_vals = Vec::with_capacity(c.num_frames());
                for &t in &c.times {
                    let tip_tf = c
                        .sample_link_pose(*tip_lid, t)
                        .unwrap_or(rig.links[tip_lid.0].rest_world);
                    let w = tip_tf.transform_point(*tip_local);
                    pos_vals.push(format!("Vector2({:.2}, {:.2})", w.x * ppu, -w.y * ppu));
                }
                let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                let _ = writeln!(out, "tracks/{track_idx}/path = NodePath(\"{target_node}:position\")");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({times_s}), \"values\": [{}] }}",
                    pos_vals.join(", ")
                );
                track_idx += 1;
            }
            for cloth in &rig.cloths {
                let Some(ct) = c.cloth_tracks.iter().find(|t| t.garment_name == cloth.name) else {
                    continue;
                };
                let mut poly_vals = Vec::with_capacity(c.num_frames());
                for fi in 0..c.num_frames().min(ct.frames.len()) {
                    let pts: String = ct.frames[fi]
                        .iter()
                        .map(|p| format!("{:.2}, {:.2}", p.x * ppu, -p.y * ppu))
                        .collect::<Vec<_>>()
                        .join(", ");
                    poly_vals.push(format!("PackedVector2Array({pts})"));
                }
                let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/path = NodePath(\"cloth_{}:polygon\")",
                    cloth.name
                );
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({times_s}), \"values\": [{}] }}",
                    poly_vals.join(", ")
                );
                track_idx += 1;
            }
            // Active hitbox monitoring tracks (`Area2D:monitoring`)
            for hb in &c.hitboxes {
                let bpath = node_path.get(&hb.bone).map(String::as_str).unwrap_or("Skeleton2D");
                let _ = writeln!(out, "tracks/{track_idx}/type = \"value\"");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/path = NodePath(\"{bpath}/hitbox_{}:monitoring\")",
                    hb.name
                );
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array(0.0, {:.4}, {:.4}), \"values\": [false, true, false] }}",
                    hb.start_time, hb.end_time
                );
                track_idx += 1;
            }
            // Method call track for gameplay AnimEvents
            if !c.events.is_empty() {
                let ev_times: String = c.events.iter().map(|e| format!("{:.4}", e.time)).collect::<Vec<_>>().join(", ");
                let ev_vals: String = c
                    .events
                    .iter()
                    .map(|e| format!("{{ \"args\": [\"{}\"], \"method\": &\"on_bonedry_event\" }}", e.name))
                    .collect::<Vec<_>>()
                    .join(", ");
                let _ = writeln!(out, "tracks/{track_idx}/type = \"method\"");
                let _ = writeln!(out, "tracks/{track_idx}/path = NodePath(\".\")");
                let _ = writeln!(
                    out,
                    "tracks/{track_idx}/keys = {{ \"times\": PackedFloat32Array({ev_times}), \"values\": [{ev_vals}] }}"
                );
            }
            let _ = writeln!(out);
        }
        let _ = writeln!(out, "[sub_resource type=\"AnimationLibrary\" id=\"AnimationLibrary_1\"]");
        let _ = writeln!(out, "_data = {{ {} }}\n", lib_entries.join(", "));
    }

    let _ = writeln!(out, "[node name=\"{}\" type=\"Node2D\"]\n", rig.name);
    let _ = writeln!(out, "[node name=\"Skeleton2D\" type=\"Skeleton2D\" parent=\".\"]");
    if has_ik {
        let _ = writeln!(out, "modification_stack = SubResource(\"ModStack_1\")");
    }
    let _ = writeln!(out);

    for &lid in &order {
        let link = &rig.links[lid.0];
        let parent_attr = if let Some(&pid) = parent_of.get(&lid) {
            node_path.get(&pid).cloned().unwrap_or_else(|| "Skeleton2D".into())
        } else {
            "Skeleton2D".into()
        };
        let local_tf = if let Some(&pid) = parent_of.get(&lid) {
            rig.links[pid.0].rest_world.inverse().compose(&link.rest_world)
        } else {
            link.rest_world
        };
        let gx = local_tf.pos.x * ppu;
        let gy = -local_tf.pos.y * ppu;
        let grot = -local_tf.rot.angle();
        let len_px = link.bone_length.unwrap_or(0.1) * ppu;
        let _ = writeln!(out, "[node name=\"{}\" type=\"Bone2D\" parent=\"{parent_attr}\"]", link.name);
        let _ = writeln!(out, "position = Vector2({gx:.2}, {gy:.2})");
        let _ = writeln!(out, "rotation = {grot:.5}");
        let _ = writeln!(out, "z_index = {}", link.z_order);
        let _ = writeln!(out, "rest = Transform2D({:.5}, {:.5}, {:.5}, {:.5}, {gx:.2}, {gy:.2})",
            grot.cos(), grot.sin(), -grot.sin(), grot.cos());
        let _ = writeln!(out, "editor_settings/show_bone_gizmo = true");
        let _ = writeln!(out, "metadata/bone_length_px = {len_px:.2}\n");

        if let Some(ref mesh) = link.mesh {
            let poly_str: String = mesh
                .outline
                .iter()
                .map(|p| format!("{:.2}, {:.2}", p.x * ppu, -p.y * ppu))
                .collect::<Vec<_>>()
                .join(", ");
            let c = mesh.style.fill;
            let bpath = node_path.get(&lid).map(String::as_str).unwrap_or("Skeleton2D");
            let _ = writeln!(out, "[node name=\"{}_poly\" type=\"Polygon2D\" parent=\"{bpath}\"]", link.name);
            let _ = writeln!(out, "color = Color({:.3}, {:.3}, {:.3}, {:.3})", c[0], c[1], c[2], c[3]);
            let _ = writeln!(out, "polygon = PackedVector2Array({poly_str})\n");
        }
    }

    // Emit IK target Node2D handles
    for (target_node, _, _, rest_tip) in &ik_targets {
        let _ = writeln!(out, "[node name=\"{target_node}\" type=\"Node2D\" parent=\".\"]");
        let _ = writeln!(
            out,
            "position = Vector2({:.2}, {:.2})\n",
            rest_tip.x * ppu,
            -rest_tip.y * ppu
        );
    }

    // Emit Godot 4 weighted Polygon2D nodes bound to Skeleton2D for SkinnedMesh2D
    for sm in &rig.skinned_meshes {
        let poly_str: String = sm
            .mesh
            .positions
            .iter()
            .map(|&p| {
                let w = sm.rest_world.transform_point(p);
                format!("{:.2}, {:.2}", w.x * ppu, -w.y * ppu)
            })
            .collect::<Vec<_>>()
            .join(", ");
        let tris_str: String = sm
            .mesh
            .indices
            .iter()
            .map(|t| format!("PackedInt32Array({}, {}, {})", t[0], t[1], t[2]))
            .collect::<Vec<_>>()
            .join(", ");
        let mut bone_entries: Vec<String> = Vec::with_capacity(sm.joint_links.len() * 2);
        let n_verts = sm.mesh.positions.len();
        for (local_bi, &lid) in sm.joint_links.iter().enumerate() {
            let full_path = node_path.get(&lid).map(String::as_str).unwrap_or("Skeleton2D");
            let rel_path = full_path.strip_prefix("Skeleton2D/").unwrap_or(full_path);
            let mut weights_for_bone = vec![0.0f32; n_verts];
            for vi in 0..n_verts {
                for slot in 0..4 {
                    if sm.joints[vi][slot] as usize == local_bi && sm.weights[vi][slot] > 0.0 {
                        weights_for_bone[vi] += sm.weights[vi][slot];
                    }
                }
            }
            let w_str = weights_for_bone
                .iter()
                .map(|w| format!("{w:.4}"))
                .collect::<Vec<_>>()
                .join(", ");
            bone_entries.push(format!("\"{rel_path}\""));
            bone_entries.push(format!("PackedFloat32Array({w_str})"));
        }
        let c = sm.mesh.style.fill;
        let _ = writeln!(out, "[node name=\"{}\" type=\"Polygon2D\" parent=\".\"]", sm.name);
        let _ = writeln!(out, "color = Color({:.3}, {:.3}, {:.3}, {:.3})", c[0], c[1], c[2], c[3]);
        let _ = writeln!(out, "skeleton = NodePath(\"../Skeleton2D\")");
        let _ = writeln!(out, "polygon = PackedVector2Array({poly_str})");
        let _ = writeln!(out, "polygons = [{tris_str}]");
        let _ = writeln!(out, "bones = [{}]\n", bone_entries.join(", "));
    }

    // Emit Godot 4 Polygon2D nodes for 2D XPBD cloth garments
    for cloth in &rig.cloths {
        let poly_str: String = cloth
            .rest_positions
            .iter()
            .map(|p| format!("{:.2}, {:.2}", p.x * ppu, -p.y * ppu))
            .collect::<Vec<_>>()
            .join(", ");
        let tris_str: String = cloth
            .triangles
            .iter()
            .map(|t| format!("PackedInt32Array({}, {}, {})", t[0], t[1], t[2]))
            .collect::<Vec<_>>()
            .join(", ");
        let c = cloth.color;
        let _ = writeln!(out, "[node name=\"cloth_{}\" type=\"Polygon2D\" parent=\".\"]", cloth.name);
        let _ = writeln!(out, "z_index = {}", cloth.z_order);
        let _ = writeln!(out, "color = Color({:.3}, {:.3}, {:.3}, {:.3})", c[0], c[1], c[2], c[3]);
        let _ = writeln!(out, "polygon = PackedVector2Array({poly_str})");
        let _ = writeln!(out, "polygons = [{tris_str}]\n");
    }

    // Emit Marker2D socket handles on parent Bone2D nodes
    for sock in &rig.sockets {
        let bpath = node_path.get(&sock.parent).map(String::as_str).unwrap_or("Skeleton2D");
        let _ = writeln!(out, "[node name=\"socket_{}\" type=\"Marker2D\" parent=\"{bpath}\"]", sock.name);
        let _ = writeln!(
            out,
            "position = Vector2({:.2}, {:.2})",
            sock.local_offset.x * ppu,
            -sock.local_offset.y * ppu
        );
        let _ = writeln!(out, "rotation = {:.5}\n", -sock.local_angle);
    }

    // Emit Area2D + CollisionShape2D hitbox nodes on owning Bone2D nodes
    for (hbi, (hb_name, bone, local_off, _)) in all_hitboxes.iter().enumerate() {
        let bpath = node_path.get(bone).map(String::as_str).unwrap_or("Skeleton2D");
        let _ = writeln!(out, "[node name=\"hitbox_{hb_name}\" type=\"Area2D\" parent=\"{bpath}\"]");
        let _ = writeln!(
            out,
            "position = Vector2({:.2}, {:.2})",
            local_off.x * ppu,
            -local_off.y * ppu
        );
        let _ = writeln!(out, "monitoring = false\n");
        let _ = writeln!(
            out,
            "[node name=\"shape\" type=\"CollisionShape2D\" parent=\"{bpath}/hitbox_{hb_name}\"]"
        );
        let _ = writeln!(out, "shape = SubResource(\"HitboxShape_{hbi}\")\n");
    }

    if !all_clips_vec.is_empty() {
        let _ = writeln!(out, "[node name=\"AnimationPlayer\" type=\"AnimationPlayer\" parent=\".\"]");
        let _ = writeln!(out, "libraries = {{ \"\": SubResource(\"AnimationLibrary_1\") }}\n");
    }
    if let Some(sm) = clip.and_then(|c| c.state_machine.as_ref()) {
        emit_godot_state_machine_resources(&mut out, sm);
        let _ = writeln!(out, "[node name=\"AnimationTree\" type=\"AnimationTree\" parent=\".\"]");
        let _ = writeln!(out, "tree_root = SubResource(\"StateMachine_1\")");
        let _ = writeln!(out, "anim_player = NodePath(\"../AnimationPlayer\")");
        let _ = writeln!(out, "active = true\n");
    }

    out
}

fn emit_godot_state_machine_resources(out: &mut String, sm: &StateMachineSpec) {
    for (si, st) in sm.states.iter().enumerate() {
        let _ = writeln!(
            out,
            "[sub_resource type=\"AnimationNodeAnimation\" id=\"SMState_{si}\"]"
        );
        let _ = writeln!(out, "animation = &\"{}\"\n", st.clip_name);
    }
    for (ti, tr) in sm.transitions.iter().enumerate() {
        let _ = writeln!(
            out,
            "[sub_resource type=\"AnimationNodeStateMachineTransition\" id=\"SMTrans_{ti}\"]"
        );
        let _ = writeln!(out, "xfade_time = {:.3}", tr.blend_s);
        if !tr.condition.is_empty() {
            let _ = writeln!(out, "advance_expression = \"{}\"", tr.condition);
        }
        if tr.exit_time.is_some() {
            let _ = writeln!(out, "switch_mode = 2");
        }
        let _ = writeln!(out);
    }
    let _ = writeln!(
        out,
        "[sub_resource type=\"AnimationNodeStateMachine\" id=\"StateMachine_1\"]"
    );
    for (si, st) in sm.states.iter().enumerate() {
        let _ = writeln!(out, "states/{}/node = SubResource(\"SMState_{si}\")", st.name);
        let _ = writeln!(
            out,
            "states/{}/position = Vector2({:.1}, {:.1})",
            st.name, st.position[0], st.position[1]
        );
    }
    let mut trans_entries: Vec<String> = Vec::with_capacity(sm.transitions.len() + 1);
    if !sm.entry_state.is_empty() {
        trans_entries.push(format!("\"Start\", \"{}\", SubResource(\"SMTrans_0\")", sm.entry_state));
    }
    for (ti, tr) in sm.transitions.iter().enumerate() {
        trans_entries.push(format!(
            "\"{}\", \"{}\", SubResource(\"SMTrans_{ti}\")",
            tr.from, tr.to
        ));
    }
    let _ = writeln!(out, "transitions = [{}]\n", trans_entries.join(", "));
}

/// Emit a drop-in Godot 4 3D `.godot.tscn` scene with companion `.glb` reference, `BoneAttachment3D` +
/// `Marker3D` sockets, `Area3D` + `CollisionShape3D` hitboxes, and `AnimationTree` (`AnimationNodeStateMachine`).
#[must_use]
pub fn emit_godot3d_tscn(rig: &RigGraph, clip: Option<&Clip>, glb_filename: &str) -> String {
    let mut out = String::with_capacity(4096);
    let _ = writeln!(out, "[gd_scene load_steps=4 format=3]\n");
    let _ = writeln!(
        out,
        "[ext_resource type=\"PackedScene\" path=\"res://{glb_filename}\" id=\"Model_1\"]\n"
    );

    let all_clips_vec: Vec<&Clip> = clip.map(|c| c.all_clips()).unwrap_or_default();
    let mut all_hitboxes: Vec<(String, LinkId, bonedry_core::Vec3, f64)> = Vec::new();
    for c in &all_clips_vec {
        for hb in &c.hitboxes {
            if !all_hitboxes.iter().any(|(n, _, _, _)| n == &hb.name) {
                all_hitboxes.push((hb.name.clone(), hb.bone, hb.local_offset, hb.radius));
            }
        }
    }
    for (hbi, (_, _, _, rad)) in all_hitboxes.iter().enumerate() {
        let _ = writeln!(
            out,
            "[sub_resource type=\"SphereShape3D\" id=\"HitboxShape3D_{hbi}\"]"
        );
        let _ = writeln!(out, "radius = {:.4}\n", rad.max(0.05));
    }
    if let Some(sm) = clip.and_then(|c| c.state_machine.as_ref()) {
        emit_godot_state_machine_resources(&mut out, sm);
    }

    let _ = writeln!(out, "[node name=\"{}\" type=\"Node3D\"]\n", rig.name);
    let _ = writeln!(
        out,
        "[node name=\"Model\" parent=\".\" instance=ExtResource(\"Model_1\")]\n"
    );

    for sock in &rig.sockets {
        let bone_name = rig.links.get(sock.parent.0).map(|l| l.name.as_str()).unwrap_or("root");
        let _ = writeln!(
            out,
            "[node name=\"Attach_{}\" type=\"BoneAttachment3D\" parent=\"Model\"]",
            sock.name
        );
        let _ = writeln!(out, "bone_name = \"{bone_name}\"\n");
        let _ = writeln!(
            out,
            "[node name=\"SOCKET_{}\" type=\"Marker3D\" parent=\"Model/Attach_{}\"]",
            sock.name, sock.name
        );
        // Z-up -> Godot Y-up (x, z, -y)
        let _ = writeln!(
            out,
            "transform = Transform3D(1, 0, 0, 0, 1, 0, 0, 0, 1, {:.4}, {:.4}, {:.4})\n",
            sock.local_offset.x, sock.local_offset.z, -sock.local_offset.y
        );
    }

    for (hbi, (hb_name, bone, off, _)) in all_hitboxes.iter().enumerate() {
        let bone_name = rig.links.get(bone.0).map(|l| l.name.as_str()).unwrap_or("root");
        let _ = writeln!(
            out,
            "[node name=\"HitboxAttach_{hb_name}\" type=\"BoneAttachment3D\" parent=\"Model\"]"
        );
        let _ = writeln!(out, "bone_name = \"{bone_name}\"\n");
        let _ = writeln!(
            out,
            "[node name=\"hitbox_{hb_name}\" type=\"Area3D\" parent=\"Model/HitboxAttach_{hb_name}\"]"
        );
        let _ = writeln!(
            out,
            "transform = Transform3D(1, 0, 0, 0, 1, 0, 0, 0, 1, {:.4}, {:.4}, {:.4})",
            off.x, off.z, -off.y
        );
        let _ = writeln!(out, "monitoring = false\n");
        let _ = writeln!(
            out,
            "[node name=\"shape\" type=\"CollisionShape3D\" parent=\"Model/HitboxAttach_{hb_name}/hitbox_{hb_name}\"]"
        );
        let _ = writeln!(out, "shape = SubResource(\"HitboxShape3D_{hbi}\")\n");
    }

    if clip.and_then(|c| c.state_machine.as_ref()).is_some() {
        let _ = writeln!(out, "[node name=\"AnimationTree\" type=\"AnimationTree\" parent=\".\"]");
        let _ = writeln!(out, "tree_root = SubResource(\"StateMachine_1\")");
        let _ = writeln!(out, "anim_player = NodePath(\"../Model/AnimationPlayer\")");
        let _ = writeln!(out, "active = true\n");
    }

    out
}

pub struct Godot3DTscnExporter;

impl ExporterAddon for Godot3DTscnExporter {
    fn id(&self) -> &str { "godot.3d.tscn" }
    fn extensions(&self) -> &[&str] { &[".godot.tscn"] }
    fn export(&self, ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        let fname = ctx
            .requested_path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("rig.godot.tscn");
        let stem = fname.strip_suffix(".godot.tscn").unwrap_or(fname);
        let glb_name = format!("{stem}.godot.glb");
        let tscn = emit_godot3d_tscn(ctx.rig, ctx.clip, &glb_name);
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes: tscn.into_bytes(),
            mime: "text/plain".into(),
        }])
    }
}

pub struct Godot2DTscnExporter;

impl ExporterAddon for Godot2DTscnExporter {
    fn id(&self) -> &str { "godot.2d.tscn" }
    fn extensions(&self) -> &[&str] { &[] }
    fn export(&self, _ctx: &ExportContext<'_>) -> Result<Vec<ExportArtifact>, String> {
        Err("Godot 2D (.godot2d.tscn) targets 2D rigs".into())
    }
    fn extensions_2d(&self) -> &[&str] { &[".godot2d.tscn"] }
    fn export_2d(&self, ctx: &ExportContext2D<'_>) -> Result<Vec<ExportArtifact>, String> {
        let tscn = emit_godot2d_tscn(ctx.rig, ctx.clip);
        Ok(vec![ExportArtifact {
            path: ctx.requested_path.clone(),
            bytes: tscn.into_bytes(),
            mime: "text/plain".into(),
        }])
    }
}

/// First-party Forma-style Godot 4 addon: 3D `.godot.glb` + `.bonemap.tres`, and 2D `.godot2d.tscn`.
pub struct GodotAddon;

impl BoneDryAddon for GodotAddon {
    fn manifest(&self) -> AddonManifest {
        AddonManifest {
            id: "bonedry-godot".into(),
            version: env!("CARGO_PKG_VERSION").into(),
            description: "Godot 4 3D (.godot.glb + .bonemap.tres) and 2D (Skeleton2D/Polygon2D .godot2d.tscn) exporter & profile".into(),
            extensions: vec![".godot.glb".into(), ".godot.tscn".into(), ".godot2d.tscn".into()],
            profiles: vec!["godot4.humanoid".into(), "godot4.skeleton2d".into()],
        }
    }

    fn exporters(&self) -> Vec<Box<dyn ExporterAddon>> {
        vec![
            Box::new(GodotGlbExporter),
            Box::new(Godot3DTscnExporter),
            Box::new(Godot2DTscnExporter),
        ]
    }

    fn rig_profiles(&self) -> Vec<Box<dyn RigProfileAddon>> {
        vec![Box::new(GodotRigProfile)]
    }
}
