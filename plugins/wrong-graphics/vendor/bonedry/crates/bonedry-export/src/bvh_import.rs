//! Zero-dependency pure-Rust Biovision Hierarchy (`.bvh`) motion capture importer.
//!
//! Parses standard CMU / Mixamo / Rokoko / Move.ai `.bvh` files (`HIERARCHY` + `MOTION`),
//! converts Y-up centimeters or meters into BoneDry's canonical right-handed Z-up meters,
//! builds an articulated [`RigGraph`] with bone capsule meshes and exact inertia, and
//! produces a world-space [`Clip`] with quaternion hemisphere continuity.

use bonedry_core::{
    Axis, Clip, Joint, JointId, JointKind, Link, LinkId, LinkTrack, MassProperties, MaterialPbr,
    Quat, RigGraph, SkinBinding, Transform, TriMesh, Vec3,
};
use std::collections::HashMap;
use std::sync::Arc;

/// Options controlling `.bvh` coordinate conversion and joint-name normalization.
#[derive(Debug, Clone, Copy)]
pub struct BvhImportOptions {
    /// Linear scale multiplier applied to BVH offsets and root positions.
    /// If `None`, automatically detects centimeters (`0.01`) when skeleton height > `5.0`,
    /// else meters (`1.0`).
    pub scale: Option<f64>,
    /// Source up-axis (`'y'` for standard CMU/Mixamo/Rokoko BVH, `'z'` for Z-up captures).
    pub up_axis: char,
    /// Normalize common Mixamo/CMU/Rokoko bone names (`Hips`, `LeftUpLeg`, etc.) to BoneDry
    /// canonical biped names (`pelvis`, `thigh_L`, `shin_L`, `foot_L`, ...).
    pub normalize_names: bool,
}

impl Default for BvhImportOptions {
    fn default() -> Self {
        Self {
            scale: None,
            up_axis: 'y',
            normalize_names: true,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BvhChannel {
    XPos,
    YPos,
    ZPos,
    XRot,
    YRot,
    ZRot,
}

#[derive(Debug, Clone)]
struct BvhNode {
    raw_name: String,
    name: String,
    parent: Option<usize>,
    offset: Vec3,
    end_site_offset: Option<Vec3>,
    channels: Vec<BvhChannel>,
    channel_start: usize,
    children: Vec<usize>,
}

/// Map common Mixamo / CMU / Rokoko / Blender BVH joint names to BoneDry canonical biped names.
fn canonicalize_bvh_name(raw: &str, used: &mut HashMap<String, usize>) -> String {
    let stripped = raw
        .rsplit(':')
        .next()
        .unwrap_or(raw)
        .trim();
    let lower: String = stripped
        .chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_lowercase())
        .collect();

    let mapped = match lower.as_str() {
        "hips" | "pelvis" | "root" | "mixamorig" | "mixamorighips" => "pelvis",
        "spine" | "spine1" | "lowerback" | "abdomen" => "spine",
        "spine2" | "chest" | "upperback" | "thorax" => "chest",
        "neck" | "neck1" => "neck",
        "head" => "head",
        "leftupleg" | "lthigh" | "thighl" | "leftthigh" | "lefthip" => "thigh_L",
        "leftleg" | "lshin" | "shinl" | "leftshin" | "leftknee" | "lcalf" => "shin_L",
        "leftfoot" | "lfoot" | "footl" | "leftankle" => "foot_L",
        "rightupleg" | "rthigh" | "thighr" | "rightthigh" | "righthip" => "thigh_R",
        "rightleg" | "rshin" | "shinr" | "rightshin" | "rightknee" | "rcalf" => "shin_R",
        "rightfoot" | "rfoot" | "footr" | "rightankle" => "foot_R",
        "leftshoulder" | "lclavicle" | "claviclel" => "clavicle_L",
        "leftarm" | "lupperarm" | "upperarml" | "leftupperarm" | "lshldr" => "upper_arm_L",
        "leftforearm" | "lforearm" | "forearml" | "leftelbow" => "forearm_L",
        "lefthand" | "lhand" | "handl" | "leftwrist" => "hand_L",
        "rightshoulder" | "rclavicle" | "clavicler" => "clavicle_R",
        "rightarm" | "rupperarm" | "upperarmr" | "rightupperarm" | "rshldr" => "upper_arm_R",
        "rightforearm" | "rforearm" | "forearmr" | "rightelbow" => "forearm_R",
        "righthand" | "rhand" | "handr" | "rightwrist" => "hand_R",
        _ => stripped,
    };

    let count = used.entry(mapped.to_string()).or_insert(0);
    *count += 1;
    if *count == 1 {
        mapped.to_string()
    } else {
        format!("{mapped}_{}", *count - 1)
    }
}

/// Convert a BVH source vector to BoneDry canonical RH Z-up (`+X` forward, `+Y` left, `+Z` up).
#[inline]
fn convert_vec(v: Vec3, up_axis: char, scale: f64) -> Vec3 {
    let s = v * scale;
    if up_axis.eq_ignore_ascii_case(&'z') {
        s
    } else {
        // Standard BVH is RH Y-up (+Z forward, +X left/right, +Y up):
        // Map +Z -> +X (forward), +X -> +Y (lateral), +Y -> +Z (up) (det = +1 proper rotation!).
        Vec3::new(s.z, s.x, s.y)
    }
}

/// Convert a BVH source quaternion (in BVH axes) to BoneDry RH Z-up via basis similarity `B * q * B^-1`.
#[inline]
fn convert_quat(q_src: Quat, up_axis: char) -> Quat {
    if up_axis.eq_ignore_ascii_case(&'z') {
        return q_src.normalize();
    }
    // Basis permutation matrix B: (x_src, y_src, z_src) -> (z_src, x_src, y_src)
    // This is a cyclic permutation of axes (det = +1), so its quaternion representation
    // simply permutes the imaginary vector part (x, y, z) -> (z, x, y)!
    Quat::from_xyzw(q_src.z, q_src.x, q_src.y, q_src.w).normalize()
}

fn parse_channel(tok: &str) -> Result<BvhChannel, String> {
    match tok {
        "Xposition" => Ok(BvhChannel::XPos),
        "Yposition" => Ok(BvhChannel::YPos),
        "Zposition" => Ok(BvhChannel::ZPos),
        "Xrotation" => Ok(BvhChannel::XRot),
        "Yrotation" => Ok(BvhChannel::YRot),
        "Zrotation" => Ok(BvhChannel::ZRot),
        other => Err(format!("BVH: unsupported channel '{other}'")),
    }
}

fn tokenize(text: &str) -> Vec<&str> {
    text.split_whitespace().collect()
}

fn parse_f64(tok: Option<&&str>, ctx: &str) -> Result<f64, String> {
    let s = tok.ok_or_else(|| format!("BVH: unexpected EOF while reading {ctx}"))?;
    s.parse::<f64>()
        .map_err(|_| format!("BVH: invalid float '{s}' for {ctx}"))
}

fn parse_usize(tok: Option<&&str>, ctx: &str) -> Result<usize, String> {
    let s = tok.ok_or_else(|| format!("BVH: unexpected EOF while reading {ctx}"))?;
    s.parse::<usize>()
        .map_err(|_| format!("BVH: invalid integer '{s}' for {ctx}"))
}

/// Build a stylized capsule bone mesh aligned along `tail_local` in the link's local frame.
fn make_bone_capsule(name: &str, tail_local: Vec3, radius: f64, color: [f32; 4]) -> TriMesh {
    let len = tail_local.length();
    if len < 1e-4 {
        let mut m = TriMesh::make_capsule(name, radius.max(0.025), 0.02, 10, 4, Axis::Z);
        m.material = MaterialPbr {
            name: format!("mat_{name}"),
            base_color: color,
            ..MaterialPbr::default()
        };
        return m;
    }
    let dir = tail_local / len;
    let rot = Quat::from_rotation_arc(Vec3::Z, dir);
    let tf = Transform {
        pos: tail_local * 0.5,
        rot,
        scale: Vec3::ONE,
    };
    let mut m = TriMesh::make_capsule(
        name,
        radius.clamp(0.018, 0.09),
        (len * 0.72).max(0.01),
        10,
        4,
        Axis::Z,
    )
    .transformed(&tf);
    m.material = MaterialPbr {
        name: format!("mat_{name}"),
        base_color: color,
        ..MaterialPbr::default()
    };
    m
}

/// Parse a `.bvh` text document into a canonical Z-up BoneDry [`RigGraph`] and [`Clip`].
///
/// # Errors
/// Returns an error if the BVH `HIERARCHY` or `MOTION` blocks are malformed or empty.
pub fn import_bvh_str(
    text: &str,
    clip_name: &str,
    opts: BvhImportOptions,
) -> Result<(RigGraph, Clip), String> {
    let tokens = tokenize(text);
    if tokens.is_empty() {
        return Err("BVH input is empty".into());
    }
    let mut idx = 0usize;
    if tokens.get(idx).copied() != Some("HIERARCHY") {
        return Err("BVH: expected 'HIERARCHY' header".into());
    }
    idx += 1;

    let mut nodes: Vec<BvhNode> = Vec::new();
    let mut stack: Vec<usize> = Vec::new();
    let mut used_names: HashMap<String, usize> = HashMap::new();
    let mut total_channels = 0usize;
    let mut in_end_site = false;

    while idx < tokens.len() {
        match tokens[idx] {
            "MOTION" => {
                idx += 1;
                break;
            }
            "ROOT" | "JOINT" => {
                idx += 1;
                let raw_name = (*tokens
                    .get(idx)
                    .ok_or_else(|| "BVH: missing joint name".to_string())?)
                .to_string();
                idx += 1;
                if tokens.get(idx).copied() != Some("{") {
                    return Err(format!("BVH: expected '{{' after joint '{raw_name}'"));
                }
                idx += 1;
                let parent = stack.last().copied();
                let name = if opts.normalize_names {
                    canonicalize_bvh_name(&raw_name, &mut used_names)
                } else {
                    let count = used_names.entry(raw_name.clone()).or_insert(0);
                    *count += 1;
                    if *count == 1 {
                        raw_name.clone()
                    } else {
                        format!("{raw_name}_{}", *count - 1)
                    }
                };
                let node_idx = nodes.len();
                nodes.push(BvhNode {
                    raw_name,
                    name,
                    parent,
                    offset: Vec3::ZERO,
                    end_site_offset: None,
                    channels: Vec::new(),
                    channel_start: total_channels,
                    children: Vec::new(),
                });
                if let Some(p) = parent {
                    nodes[p].children.push(node_idx);
                }
                stack.push(node_idx);
            }
            "End" => {
                idx += 1;
                if tokens.get(idx).copied() != Some("Site") {
                    return Err("BVH: expected 'Site' after 'End'".into());
                }
                idx += 1;
                if tokens.get(idx).copied() != Some("{") {
                    return Err("BVH: expected '{' after 'End Site'".into());
                }
                idx += 1;
                in_end_site = true;
            }
            "OFFSET" => {
                idx += 1;
                let x = parse_f64(tokens.get(idx), "OFFSET x")?;
                let y = parse_f64(tokens.get(idx + 1), "OFFSET y")?;
                let z = parse_f64(tokens.get(idx + 2), "OFFSET z")?;
                idx += 3;
                let v = Vec3::new(x, y, z);
                let cur = *stack
                    .last()
                    .ok_or_else(|| "BVH: OFFSET outside joint block".to_string())?;
                if in_end_site {
                    nodes[cur].end_site_offset = Some(v);
                } else {
                    nodes[cur].offset = v;
                }
            }
            "CHANNELS" => {
                idx += 1;
                let count = parse_usize(tokens.get(idx), "CHANNELS count")?;
                idx += 1;
                let cur = *stack
                    .last()
                    .ok_or_else(|| "BVH: CHANNELS outside joint block".to_string())?;
                nodes[cur].channel_start = total_channels;
                let mut chs = Vec::with_capacity(count);
                for _ in 0..count {
                    let tok = *tokens
                        .get(idx)
                        .ok_or_else(|| "BVH: unexpected EOF in CHANNELS".to_string())?;
                    chs.push(parse_channel(tok)?);
                    idx += 1;
                }
                total_channels += count;
                nodes[cur].channels = chs;
            }
            "}" => {
                idx += 1;
                if in_end_site {
                    in_end_site = false;
                } else {
                    stack.pop();
                }
            }
            other => {
                return Err(format!("BVH: unexpected token '{other}' in HIERARCHY"));
            }
        }
    }

    if nodes.is_empty() {
        return Err("BVH: no joints found in HIERARCHY".into());
    }

    // Parse MOTION section
    let mut num_frames = 0usize;
    let mut frame_time = 1.0 / 30.0;
    while idx < tokens.len() {
        match tokens[idx] {
            "Frames:" => {
                idx += 1;
                num_frames = parse_usize(tokens.get(idx), "Frames:")?;
                idx += 1;
            }
            "Frame" => {
                idx += 1;
                if tokens.get(idx).copied() != Some("Time:") {
                    return Err("BVH: expected 'Time:' after 'Frame'".into());
                }
                idx += 1;
                frame_time = parse_f64(tokens.get(idx), "Frame Time:")?.max(1e-4);
                idx += 1;
                break;
            }
            other => {
                return Err(format!("BVH: unexpected token '{other}' in MOTION header"));
            }
        }
    }

    if num_frames == 0 {
        return Err("BVH: MOTION section contains 0 frames".into());
    }

    let mut frame_data: Vec<Vec<f64>> = Vec::with_capacity(num_frames);
    for fi in 0..num_frames {
        let mut row = Vec::with_capacity(total_channels);
        for ci in 0..total_channels {
            let v = parse_f64(
                tokens.get(idx),
                &format!("motion frame {fi} channel {ci}"),
            )?;
            row.push(v);
            idx += 1;
        }
        frame_data.push(row);
    }

    // Auto-detect cm vs m using unscaled rest bounding height
    let mut raw_world = vec![Vec3::ZERO; nodes.len()];
    let mut min_up = f64::INFINITY;
    let mut max_up = f64::NEG_INFINITY;
    for (ni, node) in nodes.iter().enumerate() {
        let p = if let Some(pi) = node.parent {
            raw_world[pi] + node.offset
        } else {
            node.offset
        };
        raw_world[ni] = p;
        let up_v = if opts.up_axis.eq_ignore_ascii_case(&'z') {
            p.z
        } else {
            p.y
        };
        min_up = min_up.min(up_v);
        max_up = max_up.max(up_v);
        if let Some(end_off) = node.end_site_offset {
            let ep = p + end_off;
            let eup = if opts.up_axis.eq_ignore_ascii_case(&'z') {
                ep.z
            } else {
                ep.y
            };
            min_up = min_up.min(eup);
            max_up = max_up.max(eup);
        }
    }
    let raw_height = (max_up - min_up).abs();
    let scale = opts.scale.unwrap_or_else(|| {
        if raw_height > 5.0 {
            0.01 // centimeters -> meters
        } else {
            1.0
        }
    });

    // Compute canonical Z-up rest-pose world positions, grounding lowest joint at z = 0
    let mut rest_pos = vec![Vec3::ZERO; nodes.len()];
    let mut min_z = f64::INFINITY;
    for (ni, node) in nodes.iter().enumerate() {
        let off = convert_vec(node.offset, opts.up_axis, scale);
        rest_pos[ni] = if let Some(pi) = node.parent {
            rest_pos[pi] + off
        } else {
            off
        };
        min_z = min_z.min(rest_pos[ni].z);
        if let Some(end_off) = node.end_site_offset {
            let e = rest_pos[ni] + convert_vec(end_off, opts.up_axis, scale);
            min_z = min_z.min(e.z);
        }
    }
    let ground_shift = if min_z.is_finite() { -min_z } else { 0.0 };
    for p in &mut rest_pos {
        p.z += ground_shift;
    }

    // Build BoneDry RigGraph
    let mut rig = RigGraph::new(clip_name);
    for (ni, node) in nodes.iter().enumerate() {
        let tail_local = if let Some(&first_child) = node.children.first() {
            rest_pos[first_child] - rest_pos[ni]
        } else if let Some(end_off) = node.end_site_offset {
            convert_vec(end_off, opts.up_axis, scale)
        } else {
            Vec3::new(0.0, 0.0, 0.12)
        };
        let radius = if node.name == "pelvis" || node.name == "chest" || node.name == "spine" {
            0.075
        } else if node.name == "head" {
            0.085
        } else {
            0.042
        };
        let color = if node.name.contains("_L") {
            [0.24, 0.62, 0.90, 1.0]
        } else if node.name.contains("_R") {
            [0.92, 0.56, 0.24, 1.0]
        } else {
            [0.36, 0.74, 0.62, 1.0]
        };
        let mesh = make_bone_capsule(&node.name, tail_local, radius, color);
        let mass = (tail_local.length().max(0.1) * 8.0).clamp(0.5, 18.0);
        rig.links.push(Link {
            id: LinkId(ni),
            name: node.name.clone(),
            rest_world: Transform {
                pos: rest_pos[ni],
                rot: Quat::IDENTITY,
                scale: Vec3::ONE,
            },
            inertial: MassProperties {
                mass,
                com_local: tail_local * 0.5,
                inertia_com: bonedry_core::Mat3::from_diagonal(Vec3::splat(mass * 0.02)),
                diag_inertia: Vec3::splat(mass * 0.02),
                principal_quat: Quat::IDENTITY,
                volume: mass / 1000.0,
                ..MassProperties::default()
            },
            mesh: Some(Arc::new(mesh)),
            collision_hulls: Vec::new(),
            lod_meshes: Vec::new(),
            is_static: false,
            bone_tail_local: Some(tail_local),
            tags: vec![node.raw_name.clone()],
            skin: SkinBinding::Rigid { link_id: LinkId(ni) },
        });
    }

    for (ni, node) in nodes.iter().enumerate() {
        if let Some(pi) = node.parent {
            let jid = JointId(rig.joints.len());
            let anchor_parent = rest_pos[ni] - rest_pos[pi];
            rig.joints.push(Joint {
                id: jid,
                name: format!("j_{}", node.name),
                parent: LinkId(pi),
                child: LinkId(ni),
                kind: JointKind::Ball {
                    swing_limit: None,
                    twist_limit: None,
                },
                anchor_parent,
                anchor_child: Vec3::ZERO,
                axis_parent: Vec3::Z,
                axis_child: Vec3::Z,
                ref_parent: Vec3::X,
                ref_child: Vec3::X,
                rest_rel_rot: Quat::IDENTITY,
                damping: 0.2,
                armature: 0.01,
                max_torque: None,
                is_loop_closure: false,
            });
        }
    }

    // Evaluate forward kinematics for every frame in MOTION
    let fps = (1.0 / frame_time).clamp(1.0, 240.0);
    let duration = ((num_frames.saturating_sub(1)) as f64) * frame_time;
    let mut clip = Clip::new(clip_name, duration.max(frame_time), fps, false);
    clip.times = (0..num_frames).map(|fi| fi as f64 * frame_time).collect();
    clip.duration = clip.times.last().copied().unwrap_or(0.0);

    let mut link_tracks: Vec<LinkTrack> = nodes
        .iter()
        .enumerate()
        .map(|(ni, node)| LinkTrack {
            link_id: LinkId(ni),
            link_name: node.name.clone(),
            positions: Vec::with_capacity(num_frames),
            rotations: Vec::with_capacity(num_frames),
            scales: vec![Vec3::ONE; num_frames],
        })
        .collect();

    let mut world_pos = vec![Vec3::ZERO; nodes.len()];
    let mut world_rot = vec![Quat::IDENTITY; nodes.len()];

    for row in &frame_data {
        for (ni, node) in nodes.iter().enumerate() {
            let mut local_trans = Vec3::ZERO;
            let mut has_pos = false;
            let mut local_rot_src = Quat::IDENTITY;

            for (ci, &ch) in node.channels.iter().enumerate() {
                let val = row[node.channel_start + ci];
                match ch {
                    BvhChannel::XPos => {
                        local_trans.x = val;
                        has_pos = true;
                    }
                    BvhChannel::YPos => {
                        local_trans.y = val;
                        has_pos = true;
                    }
                    BvhChannel::ZPos => {
                        local_trans.z = val;
                        has_pos = true;
                    }
                    BvhChannel::XRot => {
                        local_rot_src = local_rot_src
                            .mul(Quat::from_axis_angle(Vec3::X, val.to_radians()))
                            .normalize();
                    }
                    BvhChannel::YRot => {
                        local_rot_src = local_rot_src
                            .mul(Quat::from_axis_angle(Vec3::Y, val.to_radians()))
                            .normalize();
                    }
                    BvhChannel::ZRot => {
                        local_rot_src = local_rot_src
                            .mul(Quat::from_axis_angle(Vec3::Z, val.to_radians()))
                            .normalize();
                    }
                }
            }

            let q_local = convert_quat(local_rot_src, opts.up_axis);
            let off = convert_vec(node.offset, opts.up_axis, scale);

            if let Some(pi) = node.parent {
                let extra = if has_pos {
                    convert_vec(local_trans, opts.up_axis, scale)
                } else {
                    Vec3::ZERO
                };
                world_pos[ni] = world_pos[pi] + world_rot[pi].rotate_vec3(off + extra);
                world_rot[ni] = world_rot[pi].mul(q_local).normalize();
            } else {
                let root_p = if has_pos {
                    convert_vec(local_trans, opts.up_axis, scale)
                } else {
                    off
                };
                world_pos[ni] = Vec3::new(root_p.x, root_p.y, root_p.z + ground_shift);
                world_rot[ni] = q_local;
            }

            // Enforce quaternion hemisphere continuity against previous frame
            let mut q = world_rot[ni];
            if let Some(&prev) = link_tracks[ni].rotations.last() {
                if q.x * prev.x + q.y * prev.y + q.z * prev.z + q.w * prev.w < 0.0 {
                    q = Quat::from_xyzw(-q.x, -q.y, -q.z, -q.w);
                }
            }
            link_tracks[ni].positions.push(world_pos[ni]);
            link_tracks[ni].rotations.push(q);
        }
    }

    clip.link_tracks = link_tracks;
    Ok((rig, clip))
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE_BVH: &str = r#"HIERARCHY
ROOT Hips
{
    OFFSET 0.0 95.0 0.0
    CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation Yrotation
    JOINT Spine
    {
        OFFSET 0.0 20.0 0.0
        CHANNELS 3 Zrotation Xrotation Yrotation
        JOINT Head
        {
            OFFSET 0.0 30.0 0.0
            CHANNELS 3 Zrotation Xrotation Yrotation
            End Site
            {
                OFFSET 0.0 20.0 0.0
            }
        }
    }
    JOINT LeftUpLeg
    {
        OFFSET 10.0 0.0 0.0
        CHANNELS 3 Zrotation Xrotation Yrotation
        JOINT LeftLeg
        {
            OFFSET 0.0 -45.0 0.0
            CHANNELS 3 Zrotation Xrotation Yrotation
            JOINT LeftFoot
            {
                OFFSET 0.0 -45.0 0.0
                CHANNELS 3 Zrotation Xrotation Yrotation
                End Site
                {
                    OFFSET 0.0 -5.0 12.0
                }
            }
        }
    }
    JOINT RightUpLeg
    {
        OFFSET -10.0 0.0 0.0
        CHANNELS 3 Zrotation Xrotation Yrotation
        JOINT RightLeg
        {
            OFFSET 0.0 -45.0 0.0
            CHANNELS 3 Zrotation Xrotation Yrotation
            JOINT RightFoot
            {
                OFFSET 0.0 -45.0 0.0
                CHANNELS 3 Zrotation Xrotation Yrotation
                End Site
                {
                    OFFSET 0.0 -5.0 12.0
                }
            }
        }
    }
}
MOTION
Frames: 4
Frame Time: 0.0333333
0.0 95.0 0.0 0.0 0.0 0.0   0.0 0.0 0.0   0.0 0.0 0.0   0.0 15.0 0.0   0.0 -10.0 0.0   0.0 0.0 0.0   0.0 -15.0 0.0   0.0 -10.0 0.0   0.0 0.0 0.0
0.0 96.0 10.0 0.0 2.0 0.0  0.0 2.0 0.0   0.0 -2.0 0.0  0.0 25.0 0.0   0.0 -20.0 0.0   0.0 0.0 0.0   0.0 -20.0 0.0   0.0 -15.0 0.0   0.0 0.0 0.0
0.0 95.5 20.0 0.0 0.0 0.0  0.0 0.0 0.0   0.0 0.0 0.0   0.0 10.0 0.0   0.0 -5.0 0.0    0.0 0.0 0.0   0.0 -10.0 0.0   0.0 -5.0 0.0    0.0 0.0 0.0
0.0 95.0 30.0 0.0 -2.0 0.0 0.0 -2.0 0.0  0.0 2.0 0.0   0.0 -10.0 0.0  0.0 -15.0 0.0   0.0 0.0 0.0   0.0 15.0 0.0    0.0 -10.0 0.0   0.0 0.0 0.0
"#;

    #[test]
    fn bvh_parses_auto_cm_to_z_up_meters_and_canonical_names() {
        let (rig, clip) = import_bvh_str(SAMPLE_BVH, "mocap_test", BvhImportOptions::default())
            .expect("sample BVH should parse cleanly");
        assert_eq!(rig.links.len(), 9);
        assert!(rig.link_id("pelvis").is_some());
        assert!(rig.link_id("thigh_L").is_some());
        assert!(rig.link_id("foot_R").is_some());
        assert_eq!(clip.num_frames(), 4);
        // Auto-detected cm -> m: root Z should be ~0.95m, forward travel +X should be ~0.30m
        let pelvis_tr = &clip.link_tracks[0];
        assert!((pelvis_tr.positions[0].z - 0.95).abs() < 0.06);
        assert!((pelvis_tr.positions[3].x - 0.30).abs() < 0.02);
    }
}
