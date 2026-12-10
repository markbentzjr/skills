//! 2D skeletal skinning: Geodesic 2D Grid Binding (2D GVB), Harmonic Laplace Binding,
//! and 2D LBS / Dual-Complex / Le & Hodgins (2016) Optimal Center-of-Rotation deformation.

use bonedry_core::d2::point_segment_distance;
use bonedry_core::{DeformMode2D, LinkId, Mesh2D, Rig2D, Rot2, SkinnedMesh2D, Transform2D, Vec2};
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::sync::Arc;

/// 2D automatic skinning algorithm selector.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Skin2DMethod {
    #[default]
    Geodesic,
    Harmonic,
}

/// Configuration for automatic 2D skeletal mesh binding.
#[derive(Debug, Clone)]
pub struct Skin2DConfig {
    /// Grid resolution along the longest mesh bounding-box axis for geodesic flood-fill.
    pub resolution: usize,
    /// Weight falloff sharpness in `[0.0, 1.0]`.
    pub stiffness: f64,
    pub method: Skin2DMethod,
    pub compute_cor: bool,
    pub deform_mode: DeformMode2D,
    pub z_order: i32,
}

impl Default for Skin2DConfig {
    fn default() -> Self {
        Self {
            resolution: 64,
            stiffness: 0.55,
            method: Skin2DMethod::Geodesic,
            compute_cor: true,
            deform_mode: DeformMode2D::Cor,
            z_order: 0,
        }
    }
}

#[derive(Copy, Clone)]
struct HeapNode {
    dist: f64,
    cell: u32,
}

impl PartialEq for HeapNode {
    fn eq(&self, other: &Self) -> bool {
        self.dist.to_bits() == other.dist.to_bits() && self.cell == other.cell
    }
}
impl Eq for HeapNode {}
impl Ord for HeapNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other.dist.total_cmp(&self.dist)
    }
}
impl PartialOrd for HeapNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn point_in_tri(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let c1 = (b - a).cross(p - a);
    let c2 = (c - b).cross(p - b);
    let c3 = (a - c).cross(p - c);
    (c1 >= -1e-10 && c2 >= -1e-10 && c3 >= -1e-10)
        || (c1 <= 1e-10 && c2 <= 1e-10 && c3 <= 1e-10)
}

fn prune_top4_weights(raw: &[f64]) -> ([u16; 4], [f32; 4]) {
    let mut pairs: Vec<(usize, f64)> = raw
        .iter()
        .enumerate()
        .filter(|&(_, &w)| w > 1e-12)
        .map(|(i, &w)| (i, w))
        .collect();
    pairs.sort_by(|a, b| b.1.total_cmp(&a.1));
    pairs.truncate(4);

    let sum: f64 = pairs.iter().map(|&(_, w)| w).sum();
    let mut joints = [0u16; 4];
    let mut weights = [0.0f32; 4];
    if sum <= 1e-15 || pairs.is_empty() {
        weights[0] = 1.0;
        return (joints, weights);
    }
    for (k, &(ji, w)) in pairs.iter().enumerate() {
        joints[k] = ji as u16;
        weights[k] = (w / sum) as f32;
    }
    // Re-normalize f32 weights to sum strictly to 1.0
    let fsum: f32 = weights.iter().sum();
    if fsum > 0.0 {
        for w in &mut weights {
            *w /= fsum;
        }
    }
    (joints, weights)
}

/// Bind a 2D mesh to `joint_links` in `rig` via 2D Geodesic Grid Binding or Harmonic Laplace weights.
///
/// # Errors
/// Returns an error if `mesh` has no vertices or `joint_links` is empty.
pub fn bind_skin_2d(
    rig: &Rig2D,
    mesh: Arc<Mesh2D>,
    mesh_rest_world: Transform2D,
    joint_links: &[LinkId],
    cfg: &Skin2DConfig,
) -> Result<SkinnedMesh2D, String> {
    if mesh.positions.is_empty() || joint_links.is_empty() {
        return Err("bind_skin_2d requires non-empty mesh and at least one bone".into());
    }
    let world_verts: Vec<Vec2> = mesh
        .positions
        .iter()
        .map(|&p| mesh_rest_world.transform_point(p))
        .collect();
    let segments: Vec<(Vec2, Vec2)> = joint_links
        .iter()
        .map(|&lid| rig.bone_segment_world(lid))
        .collect();

    let n_verts = world_verts.len();
    let n_bones = joint_links.len();

    let (joints, weights) = match cfg.method {
        Skin2DMethod::Geodesic => {
            bind_geodesic_weights(&world_verts, &mesh.indices, &segments, cfg.resolution, cfg.stiffness)
        }
        Skin2DMethod::Harmonic => {
            bind_harmonic_weights(&world_verts, &mesh.indices, &segments, cfg.stiffness)
        }
    };

    let inverse_bind_transforms: Vec<Transform2D> = joint_links
        .iter()
        .map(|&lid| rig.links[lid.0].rest_world.inverse().compose(&mesh_rest_world))
        .collect();

    let cor_centers = if cfg.compute_cor || cfg.deform_mode == DeformMode2D::Cor {
        Some(compute_cor_centers_2d(&mesh, &joints, &weights))
    } else {
        None
    };

    debug_assert_eq!(joints.len(), n_verts);
    debug_assert_eq!(weights.len(), n_verts);
    let _ = n_bones;

    Ok(SkinnedMesh2D {
        name: mesh.name.clone(),
        mesh,
        rest_world: mesh_rest_world,
        joint_links: joint_links.to_vec(),
        inverse_bind_transforms,
        joints,
        weights,
        cor_centers,
        z_order: cfg.z_order,
        deform_mode: cfg.deform_mode,
    })
}

fn bind_geodesic_weights(
    world_verts: &[Vec2],
    indices: &[[u32; 3]],
    segments: &[(Vec2, Vec2)],
    resolution: usize,
    stiffness: f64,
) -> (Vec<[u16; 4]>, Vec<[f32; 4]>) {
    let mut bb_min = Vec2::splat(f64::INFINITY);
    let mut bb_max = Vec2::splat(f64::NEG_INFINITY);
    for &p in world_verts {
        bb_min = bb_min.min(p);
        bb_max = bb_max.max(p);
    }
    let ext = (bb_max - bb_min).max(Vec2::splat(1e-4));
    let diag = ext.length().max(1e-4);
    let res = resolution.clamp(16, 160);
    let pitch = ext.x.max(ext.y) / (res as f64);

    let origin = bb_min - Vec2::splat(2.0 * pitch);
    let nx = ((ext.x / pitch).ceil() as usize + 5).clamp(5, res + 6);
    let ny = ((ext.y / pitch).ceil() as usize + 5).clamp(5, res + 6);
    let n_cells = nx * ny;

    // 1. Rasterize interior mesh triangles into occupancy grid
    let mut inside = vec![false; n_cells];
    for &[i0, i1, i2] in indices {
        let a = world_verts[i0 as usize];
        let b = world_verts[i1 as usize];
        let c = world_verts[i2 as usize];
        let tmin = a.min(b).min(c);
        let tmax = a.max(b).max(c);
        let x0 = (((tmin.x - origin.x) / pitch).floor() as isize).clamp(0, nx as isize - 1) as usize;
        let x1 = (((tmax.x - origin.x) / pitch).ceil() as isize).clamp(0, nx as isize - 1) as usize;
        let y0 = (((tmin.y - origin.y) / pitch).floor() as isize).clamp(0, ny as isize - 1) as usize;
        let y1 = (((tmax.y - origin.y) / pitch).ceil() as isize).clamp(0, ny as isize - 1) as usize;
        for gy in y0..=y1 {
            let cy = origin.y + (gy as f64 + 0.5) * pitch;
            for gx in x0..=x1 {
                let cx = origin.x + (gx as f64 + 0.5) * pitch;
                if point_in_tri(Vec2::new(cx, cy), a, b, c) {
                    inside[gy * nx + gx] = true;
                }
            }
        }
    }
    // Ensure vertex cells themselves are marked interior so boundary vertices always connect
    for &p in world_verts {
        let gx = (((p.x - origin.x) / pitch).floor() as isize).clamp(0, nx as isize - 1) as usize;
        let gy = (((p.y - origin.y) / pitch).floor() as isize).clamp(0, ny as isize - 1) as usize;
        inside[gy * nx + gx] = true;
    }

    let n_bones = segments.len();
    let n_verts = world_verts.len();
    let mut norm_dists = vec![1.0f64; n_bones * n_verts];

    let nbrs: [(isize, isize, f64); 8] = [
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, std::f64::consts::SQRT_2),
        (1, -1, std::f64::consts::SQRT_2),
        (-1, 1, std::f64::consts::SQRT_2),
        (1, 1, std::f64::consts::SQRT_2),
    ];

    let mut dist_grid = vec![f64::INFINITY; n_cells];
    let mut heap: BinaryHeap<HeapNode> = BinaryHeap::new();

    for (bi, &(h, t)) in segments.iter().enumerate() {
        dist_grid.fill(f64::INFINITY);
        heap.clear();

        // Seed cells near bone segment
        let seg_len = h.distance(t);
        let steps = ((seg_len / (0.4 * pitch)).ceil() as usize).max(2);
        for s in 0..=steps {
            let p = h.lerp(t, (s as f64) / (steps as f64));
            let gx = (((p.x - origin.x) / pitch).floor() as isize).clamp(0, nx as isize - 1) as usize;
            let gy = (((p.y - origin.y) / pitch).floor() as isize).clamp(0, ny as isize - 1) as usize;
            for dy in -1isize..=1 {
                for dx in -1isize..=1 {
                    let nx_i = gx as isize + dx;
                    let ny_i = gy as isize + dy;
                    if nx_i >= 0 && nx_i < nx as isize && ny_i >= 0 && ny_i < ny as isize {
                        let idx = (ny_i as usize) * nx + (nx_i as usize);
                        let cc = Vec2::new(
                            origin.x + (nx_i as f64 + 0.5) * pitch,
                            origin.y + (ny_i as f64 + 0.5) * pitch,
                        );
                        let d0 = point_segment_distance(cc, h, t);
                        if d0 < dist_grid[idx] {
                            dist_grid[idx] = d0;
                            heap.push(HeapNode { dist: d0, cell: idx as u32 });
                        }
                    }
                }
            }
        }

        // 8-connected Dijkstra heavily penalizing exterior traversal so arms don't bleed across gaps
        while let Some(HeapNode { dist, cell }) = heap.pop() {
            let ci = cell as usize;
            if dist > dist_grid[ci] + 1e-12 {
                continue;
            }
            let cx = (ci % nx) as isize;
            let cy = (ci / nx) as isize;
            for &(dx, dy, step_mul) in &nbrs {
                let nx_i = cx + dx;
                let ny_i = cy + dy;
                if nx_i < 0 || nx_i >= nx as isize || ny_i < 0 || ny_i >= ny as isize {
                    continue;
                }
                let ni = (ny_i as usize) * nx + (nx_i as usize);
                let penalty = if inside[ni] { 1.0 } else { 12.0 };
                let nd = dist + step_mul * pitch * penalty;
                if nd < dist_grid[ni] {
                    dist_grid[ni] = nd;
                    heap.push(HeapNode { dist: nd, cell: ni as u32 });
                }
            }
        }

        for (vi, &p) in world_verts.iter().enumerate() {
            let gx = (((p.x - origin.x) / pitch).floor() as isize).clamp(0, nx as isize - 1) as usize;
            let gy = (((p.y - origin.y) / pitch).floor() as isize).clamp(0, ny as isize - 1) as usize;
            let gd = dist_grid[gy * nx + gx];
            let euc = point_segment_distance(p, h, t);
            let d = if gd.is_finite() { gd.max(euc) } else { euc * 12.0 };
            norm_dists[bi * n_verts + vi] = (d / diag).max(1e-5);
        }
    }

    // Dionne & de Lasa falloff formula modulated by stiffness
    let alpha = stiffness.clamp(0.0, 1.0);
    let sharp = 2.0 + 6.0 * alpha;
    let mut joints = Vec::with_capacity(n_verts);
    let mut weights = Vec::with_capacity(n_verts);
    let mut raw = vec![0.0f64; n_bones];
    for vi in 0..n_verts {
        for bi in 0..n_bones {
            let d = norm_dists[bi * n_verts + vi];
            raw[bi] = 1.0 / ((1.0 - alpha) * d + alpha * d * d).powf(0.5 * sharp);
        }
        let (j, w) = prune_top4_weights(&raw);
        joints.push(j);
        weights.push(w);
    }
    (joints, weights)
}

fn bind_harmonic_weights(
    world_verts: &[Vec2],
    indices: &[[u32; 3]],
    segments: &[(Vec2, Vec2)],
    stiffness: f64,
) -> (Vec<[u16; 4]>, Vec<[f32; 4]>) {
    let n_verts = world_verts.len();
    let n_bones = segments.len();

    // Build vertex adjacency
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n_verts];
    for &[a, b, c] in indices {
        let (a, b, c) = (a as usize, b as usize, c as usize);
        for &(u, v) in &[(a, b), (b, c), (c, a)] {
            if !adj[u].contains(&v) {
                adj[u].push(v);
            }
            if !adj[v].contains(&u) {
                adj[v].push(u);
            }
        }
    }

    // Nearest-bone initialization + Dirichlet pins on vertices very close to bone segments
    let mut wmat = vec![vec![0.0f64; n_bones]; n_verts];
    let mut pinned = vec![false; n_verts];
    let mut min_bone_len = f64::INFINITY;
    for &(h, t) in segments {
        min_bone_len = min_bone_len.min(h.distance(t).max(1e-3));
    }
    let pin_tol = (0.18 * min_bone_len).max(1e-3);

    for (vi, &p) in world_verts.iter().enumerate() {
        let mut best_b = 0usize;
        let mut best_d = f64::INFINITY;
        for (bi, &(h, t)) in segments.iter().enumerate() {
            let d = point_segment_distance(p, h, t);
            if d < best_d {
                best_d = d;
                best_b = bi;
            }
        }
        wmat[vi][best_b] = 1.0;
        if best_d <= pin_tol {
            pinned[vi] = true;
        }
    }

    // Iterative SOR harmonic smoothing (higher stiffness = fewer smoothing passes)
    let iters = ((1.0 - stiffness.clamp(0.0, 0.95)) * 45.0).round() as usize + 6;
    let omega = 1.35;
    for _ in 0..iters {
        for vi in 0..n_verts {
            if pinned[vi] || adj[vi].is_empty() {
                continue;
            }
            let inv_deg = 1.0 / (adj[vi].len() as f64);
            #[allow(clippy::needless_range_loop)]
            for bi in 0..n_bones {
                let avg = adj[vi].iter().map(|&ni| wmat[ni][bi]).sum::<f64>() * inv_deg;
                wmat[vi][bi] = ((1.0 - omega) * wmat[vi][bi] + omega * avg).max(0.0);
            }
        }
    }

    let mut joints = Vec::with_capacity(n_verts);
    let mut weights = Vec::with_capacity(n_verts);
    for row in &wmat {
        let (j, w) = prune_top4_weights(row);
        joints.push(j);
        weights.push(w);
    }
    (joints, weights)
}

/// 2D Le & Hodgins (2016) optimal Centers of Rotation in mesh-local space.
#[must_use]
pub fn compute_cor_centers_2d(
    mesh: &Mesh2D,
    joints: &[[u16; 4]],
    weights: &[[f32; 4]],
) -> Vec<Vec2> {
    let n_verts = mesh.positions.len();
    let sigma2 = 0.1 * 0.1;

    // Precompute triangle centroids, areas, and average weights
    let mut tri_info: Vec<(Vec2, f64, [u16; 4], [f32; 4])> = Vec::with_capacity(mesh.indices.len());
    for &[i0, i1, i2] in &mesh.indices {
        let a = mesh.positions[i0 as usize];
        let b = mesh.positions[i1 as usize];
        let c = mesh.positions[i2 as usize];
        let area = 0.5 * (b - a).cross(c - a).abs();
        if area < 1e-12 {
            continue;
        }
        let centroid = (a + b + c) / 3.0;
        tri_info.push((centroid, area, joints[i0 as usize], weights[i0 as usize]));
    }

    let similarity = |ja: [u16; 4], wa: [f32; 4], jb: [u16; 4], wb: [f32; 4]| -> f64 {
        let mut s = 0.0f64;
        for p in 0..4 {
            let w1 = wa[p] as f64;
            if w1 < 1e-6 {
                continue;
            }
            for q in 0..4 {
                let w2 = wb[q] as f64;
                if w2 < 1e-6 || ja[p] == jb[q] {
                    continue;
                }
                let wp = w1 * w2;
                let diff = w1 - w2;
                s += wp * (-(diff * diff) / sigma2).exp();
            }
        }
        s
    };

    let mut cors = Vec::with_capacity(n_verts);
    for vi in 0..n_verts {
        let mut num = Vec2::ZERO;
        let mut den = 0.0f64;
        for &(c, area, tj, tw) in &tri_info {
            let sim = similarity(joints[vi], weights[vi], tj, tw);
            if sim > 1e-9 {
                let coeff = sim * area;
                num += c * coeff;
                den += coeff;
            }
        }
        if den > 1e-12 {
            cors.push(num / den);
        } else {
            cors.push(mesh.positions[vi]);
        }
    }
    cors
}

/// Evaluate deformed world-space vertex positions of a [`SkinnedMesh2D`] given current world bone poses.
#[must_use]
pub fn deform_skinned_mesh_2d(sm: &SkinnedMesh2D, bone_world_poses: &[Transform2D]) -> Vec<Vec2> {
    let n_bones = sm.joint_links.len();
    let skin_tfs: Vec<Transform2D> = (0..n_bones)
        .map(|k| {
            let lid = sm.joint_links[k];
            let pose = bone_world_poses.get(lid.0).copied().unwrap_or(Transform2D::IDENTITY);
            pose.compose(&sm.inverse_bind_transforms[k])
        })
        .collect();

    match sm.deform_mode {
        DeformMode2D::Lbs => deform_lbs_2d(&sm.mesh.positions, &sm.joints, &sm.weights, &skin_tfs),
        DeformMode2D::DualComplex => {
            deform_dual_complex_2d(&sm.mesh.positions, &sm.joints, &sm.weights, &skin_tfs)
        }
        DeformMode2D::Cor => {
            if let Some(ref cors) = sm.cor_centers {
                deform_cor_2d(&sm.mesh.positions, cors, &sm.joints, &sm.weights, &skin_tfs)
            } else {
                deform_dual_complex_2d(&sm.mesh.positions, &sm.joints, &sm.weights, &skin_tfs)
            }
        }
    }
}

#[must_use]
pub fn deform_lbs_2d(
    rest_positions: &[Vec2],
    joints: &[[u16; 4]],
    weights: &[[f32; 4]],
    skin_tfs: &[Transform2D],
) -> Vec<Vec2> {
    let mut out = Vec::with_capacity(rest_positions.len());
    for (vi, &p) in rest_positions.iter().enumerate() {
        let mut acc = Vec2::ZERO;
        for k in 0..4 {
            let w = weights[vi][k] as f64;
            if w > 0.0 {
                let tf = &skin_tfs[(joints[vi][k] as usize).min(skin_tfs.len() - 1)];
                acc += tf.transform_point(p) * w;
            }
        }
        out.push(acc);
    }
    out
}

/// 2D rigid-rotation blending (2D analog of Dual-Quaternion Skinning using unit complex numbers).
#[must_use]
pub fn deform_dual_complex_2d(
    rest_positions: &[Vec2],
    joints: &[[u16; 4]],
    weights: &[[f32; 4]],
    skin_tfs: &[Transform2D],
) -> Vec<Vec2> {
    let mut out = Vec::with_capacity(rest_positions.len());
    for (vi, &p) in rest_positions.iter().enumerate() {
        let mut c_acc = 0.0;
        let mut s_acc = 0.0;
        let mut t_acc = Vec2::ZERO;
        let mut scale_acc = Vec2::ZERO;
        let mut ref_r: Option<Rot2> = None;
        for k in 0..4 {
            let w = weights[vi][k] as f64;
            if w <= 0.0 {
                continue;
            }
            let tf = &skin_tfs[(joints[vi][k] as usize).min(skin_tfs.len() - 1)];
            let mut r = tf.rot;
            if let Some(rr) = ref_r {
                if r.c * rr.c + r.s * rr.s < 0.0 {
                    r = Rot2 { c: -r.c, s: -r.s };
                }
            } else {
                ref_r = Some(r);
            }
            c_acc += w * r.c;
            s_acc += w * r.s;
            t_acc += tf.pos * w;
            scale_acc += tf.scale * w;
        }
        let rot = Rot2 { c: c_acc, s: s_acc }.normalize();
        out.push(t_acc + rot.rotate(p.comp_mul(scale_acc)));
    }
    out
}

/// 2D Le & Hodgins (2016) optimal Center-of-Rotation skinning: preserves local area & bends cleanly.
#[must_use]
pub fn deform_cor_2d(
    rest_positions: &[Vec2],
    cor_centers: &[Vec2],
    joints: &[[u16; 4]],
    weights: &[[f32; 4]],
    skin_tfs: &[Transform2D],
) -> Vec<Vec2> {
    let mut out = Vec::with_capacity(rest_positions.len());
    for (vi, &p) in rest_positions.iter().enumerate() {
        let cor = cor_centers[vi];
        let mut c_acc = 0.0;
        let mut s_acc = 0.0;
        let mut cor_world = Vec2::ZERO;
        let mut scale_acc = Vec2::ZERO;
        let mut ref_r: Option<Rot2> = None;
        for k in 0..4 {
            let w = weights[vi][k] as f64;
            if w <= 0.0 {
                continue;
            }
            let tf = &skin_tfs[(joints[vi][k] as usize).min(skin_tfs.len() - 1)];
            let mut r = tf.rot;
            if let Some(rr) = ref_r {
                if r.c * rr.c + r.s * rr.s < 0.0 {
                    r = Rot2 { c: -r.c, s: -r.s };
                }
            } else {
                ref_r = Some(r);
            }
            c_acc += w * r.c;
            s_acc += w * r.s;
            cor_world += tf.transform_point(cor) * w;
            scale_acc += tf.scale * w;
        }
        let rot = Rot2 { c: c_acc, s: s_acc }.normalize();
        out.push(cor_world + rot.rotate((p - cor).comp_mul(scale_acc)));
    }
    out
}
