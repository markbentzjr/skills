use bonedry_core::{Clip, LinkId, LinkTrack, Quat, RigGraph, Transform, Vec3};
use std::collections::{HashMap, VecDeque};
use std::f64::consts::PI;

#[derive(Debug, Clone)]
pub struct WindSwayConfig {
    /// Predominant wind direction in XY plane (normalized).
    pub direction: Vec3,
    /// Mean wind speed in m/s (controls lean & sway amplitude).
    pub speed_mps: f64,
    /// Target gust oscillation frequency in Hz (snapped to integer harmonic of `duration` when looped).
    pub gust_hz: f64,
    /// Structural trunk/branch stiffness (higher = smaller bend).
    pub stiffness: f64,
}

impl Default for WindSwayConfig {
    fn default() -> Self {
        Self {
            direction: Vec3::X,
            speed_mps: 6.0,
            gust_hz: 1.0,
            stiffness: 1.0,
        }
    }
}

/// Biomechanical hierarchical cantilever wind-sway clip generator aligned with `../rootcause`.
/// Computes topological depth per bone (trunk -> branch -> twig), applies depth-scaled steady wind lean
/// plus phase-lagged periodic multi-harmonic gusts (guaranteed exact C^1 loop closure when `looped == true`).
pub fn generate_wind_sway(
    rig: &RigGraph,
    name: impl Into<String>,
    duration: f64,
    fps: f64,
    looped: bool,
    cfg: &WindSwayConfig,
) -> Clip {
    let mut clip = Clip::new(name, duration, fps, looped);
    let n = clip.num_frames();

    // Compute parent map and topological depth from root
    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut parent_map: HashMap<LinkId, LinkId> = HashMap::new();
    let mut children_map: HashMap<LinkId, Vec<LinkId>> = HashMap::new();
    for jid in tree_joints {
        let j = &rig.joints[jid.0];
        parent_map.insert(j.child, j.parent);
        children_map.entry(j.parent).or_default().push(j.child);
    }

    let mut order = Vec::with_capacity(rig.links.len());
    let mut depth = vec![0usize; rig.links.len()];
    if !rig.links.is_empty() {
        let mut q = VecDeque::new();
        q.push_back(rig.root);
        let mut seen = vec![false; rig.links.len()];
        seen[rig.root.0] = true;
        while let Some(u) = q.pop_front() {
            order.push(u);
            if let Some(ch) = children_map.get(&u) {
                for &v in ch {
                    if !seen[v.0] {
                        seen[v.0] = true;
                        depth[v.0] = depth[u.0] + 1;
                        q.push_back(v);
                    }
                }
            }
        }
        for l in &rig.links {
            if !seen[l.id.0] {
                order.push(l.id);
            }
        }
    }

    // Wind bend axis = Z x wind_dir (rotates upward +Z trunk toward wind_dir)
    let wind_dir = Vec3::new(cfg.direction.x, cfg.direction.y, 0.0).normalize_or_zero();
    let wind_dir = if wind_dir.length_sq() < 0.5 { Vec3::X } else { wind_dir };
    let bend_axis = Vec3::Z.cross(wind_dir).normalize_or_zero();
    let cross_axis = wind_dir; // gentle lateral vortex flutter

    // Snap gust frequency to integer cycles over duration so looped clips close with zero seam hitch
    let base_cycles = (cfg.gust_hz * clip.duration).round().max(1.0);
    let stiff = cfg.stiffness.max(0.15);
    let amp_scale = (cfg.speed_mps / 12.0).clamp(0.05, 1.5) / stiff;

    let mut tracks: Vec<LinkTrack> = rig
        .links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(n),
            rotations: Vec::with_capacity(n),
            scales: Vec::with_capacity(n),
        })
        .collect();

    for &t in &clip.times {
        let u = (t / clip.duration).clamp(0.0, 1.0);
        let mut world_poses: Vec<Transform> = rig.links.iter().map(|l| l.rest_world).collect();

        for &lid in &order {
            let link = &rig.links[lid.0];
            let d = depth[lid.0];
            let base_tf = if let Some(&pid) = parent_map.get(&lid) {
                let p_delta = world_poses[pid.0].compose(&rig.links[pid.0].rest_world.inverse_rigid());
                p_delta.compose(&link.rest_world)
            } else {
                link.rest_world
            };

            if d == 0 && link.is_static {
                world_poses[lid.0] = base_tf;
                continue;
            }

            // Semantic biomechanical flexibility weighting (rootcause contract)
            let tag_flex = if link.tags.iter().any(|tg| tg == "trunk") {
                0.22
            } else if link.tags.iter().any(|tg| tg == "branch") {
                0.55
            } else if link.tags.iter().any(|tg| tg == "twig" || tg == "canopy") {
                1.00
            } else {
                (0.25 * (d as f64)).min(1.0)
            };

            let phase_lag = 0.35 * (d as f64) + 0.17 * (lid.0 as f64);
            let primary_wave = (2.0 * PI * base_cycles * u - phase_lag).sin();
            let secondary_wave = 0.35 * (2.0 * PI * (2.0 * base_cycles) * u - 1.6 * phase_lag).sin();
            let flutter = 0.25 * (2.0 * PI * (2.0 * base_cycles) * u + 0.8 * (lid.0 as f64)).cos();

            let bend_angle = amp_scale * tag_flex * (0.18 + 0.26 * (primary_wave + secondary_wave));
            let flutter_angle = amp_scale * tag_flex * 0.14 * flutter;

            let q_bend = Quat::from_axis_angle(bend_axis, bend_angle)
                .mul(Quat::from_axis_angle(cross_axis, flutter_angle))
                .normalize();

            world_poses[lid.0] = Transform {
                pos: base_tf.pos,
                rot: q_bend.mul(base_tf.rot).normalize(),
                scale: base_tf.scale,
            };
        }

        for (tr, tf) in tracks.iter_mut().zip(world_poses.iter()) {
            let rot = if let Some(&prev) = tr.rotations.last() {
                tf.rot.normalize().align_hemisphere(prev)
            } else {
                tf.rot.normalize()
            };
            tr.positions.push(tf.pos);
            tr.rotations.push(rot);
            tr.scales.push(tf.scale);
        }
    }

    clip.link_tracks = tracks;
    clip
}
