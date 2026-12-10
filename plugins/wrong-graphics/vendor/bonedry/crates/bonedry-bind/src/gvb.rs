use bonedry_core::{DeformMode, LinkId, RigGraph, SkinnedMesh, Transform, TriMesh, Vec3};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, VecDeque};
use std::sync::Arc;

#[derive(Debug, Clone)]
pub struct GvbConfig {
    /// Grid resolution along the longest bounding-box axis (default 48; supports up to 256).
    pub resolution: usize,
    /// Stiffness / falloff sharpness knob in `[0.0, 1.0]` (higher => crisper local weights).
    pub stiffness: f64,
    /// Optional precomputation of Le & Hodgins (2016) Centers of Rotation.
    pub compute_cor: bool,
    pub deform_mode: DeformMode,
}

impl Default for GvbConfig {
    fn default() -> Self {
        Self {
            resolution: 48,
            stiffness: 0.5,
            compute_cor: true,
            deform_mode: DeformMode::Cor,
        }
    }
}

/// Decoupled geodesic distances per `(bone, vertex)` so stiffness `alpha` can be re-tuned in O(V)
/// without re-running 26-connected Dijkstra!
#[derive(Debug, Clone)]
pub struct GvbDistanceCache {
    pub joint_links: Vec<LinkId>,
    /// Row-major `[bone_idx * num_verts + vert_idx]`, normalized by bounding-box diagonal.
    pub normalized_distances: Vec<f64>,
    pub num_verts: usize,
}

#[derive(Copy, Clone)]
struct HeapEntry {
    dist: f64,
    voxel: u32,
}

impl PartialEq for HeapEntry {
    fn eq(&self, other: &Self) -> bool {
        self.dist.to_bits() == other.dist.to_bits() && self.voxel == other.voxel
    }
}
impl Eq for HeapEntry {}

impl Ord for HeapEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other.dist.total_cmp(&self.dist) // min-heap
    }
}
impl PartialOrd for HeapEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Dionne & de Lasa (SCA 2013 / TVCG 2014) Geodesic Voxel Binding in zero-dependency pure Rust.
/// Survives non-manifold, open, self-intersecting, and multi-shell meshes cleanly.
pub fn bind_geodesic_voxel(
    rig: &RigGraph,
    mesh: Arc<TriMesh>,
    mesh_rest_world: Transform,
    joint_links: &[LinkId],
    cfg: &GvbConfig,
) -> Result<(SkinnedMesh, GvbDistanceCache), String> {
    if mesh.positions.is_empty() || joint_links.is_empty() {
        return Err("bind_geodesic_voxel requires non-empty mesh and at least one bone".into());
    }

    let world_verts: Vec<Vec3> = mesh
        .positions
        .iter()
        .map(|&p| mesh_rest_world.transform_point(p))
        .collect();

    // 1. Compute bounding box + 1-voxel padding
    let mut bb_min = Vec3::splat(f64::INFINITY);
    let mut bb_max = Vec3::splat(f64::NEG_INFINITY);
    for &v in &world_verts {
        bb_min = bb_min.min(v);
        bb_max = bb_max.max(v);
    }
    let ext = (bb_max - bb_min).max(Vec3::splat(1e-4));
    let max_ext = ext.x.max(ext.y).max(ext.z);
    let res = cfg.resolution.clamp(12, 160);
    let pitch = max_ext / (res as f64);
    let diag = ext.length().max(1e-4);

    // Pad grid by 2 voxels on each side so exterior flood-fill wraps completely around the mesh
    let origin = bb_min - Vec3::splat(2.0 * pitch);
    let nx = ((ext.x / pitch).ceil() as usize + 5).clamp(5, res + 6);
    let ny = ((ext.y / pitch).ceil() as usize + 5).clamp(5, res + 6);
    let nz = ((ext.z / pitch).ceil() as usize + 5).clamp(5, res + 6);
    let total_cells = nx * ny * nz;

    let cell_idx = |ix: usize, iy: usize, iz: usize| -> usize { (iz * ny + iy) * nx + ix };
    let world_to_cell = |p: Vec3| -> (usize, usize, usize) {
        let rel = (p - origin) / pitch;
        (
            (rel.x.floor() as isize).clamp(0, (nx - 1) as isize) as usize,
            (rel.y.floor() as isize).clamp(0, (ny - 1) as isize) as usize,
            (rel.z.floor() as isize).clamp(0, (nz - 1) as isize) as usize,
        )
    };
    let cell_center = |ix: usize, iy: usize, iz: usize| -> Vec3 {
        origin + Vec3::new((ix as f64 + 0.5) * pitch, (iy as f64 + 0.5) * pitch, (iz as f64 + 0.5) * pitch)
    };

    // State: 0 = Unknown (will become Interior), 1 = Boundary, 2 = Exterior
    let mut state = vec![0u8; total_cells];

    // Rasterize every triangle conservatively into Boundary voxels (AABB + point-in-tri / plane test)
    let half_vox = Vec3::splat(0.55 * pitch);
    for &[i0, i1, i2] in &mesh.indices {
        let a = world_verts[i0 as usize];
        let b = world_verts[i1 as usize];
        let c = world_verts[i2 as usize];
        let t_min = a.min(b).min(c) - half_vox;
        let t_max = a.max(b).max(c) + half_vox;
        let (x0, y0, z0) = world_to_cell(t_min);
        let (x1, y1, z1) = world_to_cell(t_max);

        let nrm = (b - a).cross(c - a).normalize_or_zero();
        let has_nrm = nrm.length_sq() > 0.5;
        let plane_tol = 0.87 * pitch; // half voxel diagonal

        for iz in z0..=z1 {
            for iy in y0..=y1 {
                for ix in x0..=x1 {
                    let ctr = cell_center(ix, iy, iz);
                    if !has_nrm || (ctr - a).dot(nrm).abs() <= plane_tol {
                        state[cell_idx(ix, iy, iz)] = 1;
                    }
                }
            }
        }
    }

    // Also mark every vertex's containing voxel as Boundary so no vertex can ever be classified Exterior
    for &v in &world_verts {
        let (ix, iy, iz) = world_to_cell(v);
        state[cell_idx(ix, iy, iz)] = 1;
    }

    // 2. 6-connected BFS flood-fill from corner (0, 0, 0) to mark Exterior cells
    let mut queue = VecDeque::new();
    if state[0] == 0 {
        state[0] = 2;
        queue.push_back((0usize, 0usize, 0usize));
    }
    let dirs6: [(isize, isize, isize); 6] = [
        (1, 0, 0),
        (-1, 0, 0),
        (0, 1, 0),
        (0, -1, 0),
        (0, 0, 1),
        (0, 0, -1),
    ];
    while let Some((ix, iy, iz)) = queue.pop_front() {
        for &(dx, dy, dz) in &dirs6 {
            let nx_i = ix as isize + dx;
            let ny_i = iy as isize + dy;
            let nz_i = iz as isize + dz;
            if nx_i >= 0
                && ny_i >= 0
                && nz_i >= 0
                && (nx_i as usize) < nx
                && (ny_i as usize) < ny
                && (nz_i as usize) < nz
            {
                let (ux, uy, uz) = (nx_i as usize, ny_i as usize, nz_i as usize);
                let ci = cell_idx(ux, uy, uz);
                if state[ci] == 0 {
                    state[ci] = 2;
                    queue.push_back((ux, uy, uz));
                }
            }
        }
    }

    // 3. Compact non-exterior (Boundary | Interior) voxels into a dense array
    let mut grid_to_compact = vec![-1i32; total_cells];
    let mut compact_coords: Vec<(u16, u16, u16)> = Vec::new();
    let mut compact_centers: Vec<Vec3> = Vec::new();
    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let ci = cell_idx(ix, iy, iz);
                if state[ci] != 2 {
                    let vid = compact_coords.len() as i32;
                    grid_to_compact[ci] = vid;
                    compact_coords.push((ix as u16, iy as u16, iz as u16));
                    compact_centers.push(cell_center(ix, iy, iz));
                }
            }
        }
    }
    let n_vox = compact_coords.len();
    if n_vox == 0 {
        return Err("voxelization produced zero non-exterior voxels".into());
    }

    // Precompute 26-neighbor offsets and Euclidean step lengths
    let mut neighbors26: Vec<(isize, isize, isize, f64)> = Vec::with_capacity(26);
    for dz in -1..=1isize {
        for dy in -1..=1isize {
            for dx in -1..=1isize {
                if dx == 0 && dy == 0 && dz == 0 {
                    continue;
                }
                let step_len = ((dx * dx + dy * dy + dz * dz) as f64).sqrt() * pitch;
                neighbors26.push((dx, dy, dz, step_len));
            }
        }
    }

    // Map each vertex to its compact voxel index
    let vert_voxels: Vec<usize> = world_verts
        .iter()
        .map(|&v| {
            let (ix, iy, iz) = world_to_cell(v);
            let cid = grid_to_compact[cell_idx(ix, iy, iz)];
            cid.max(0) as usize
        })
        .collect();

    // 4. Per-bone 26-connected Dijkstra over non-exterior voxels
    let n_bones = joint_links.len();
    let n_verts = world_verts.len();
    let mut norm_dists = vec![0.0f64; n_bones * n_verts];
    let mut dist_buf = vec![f64::INFINITY; n_vox];
    let mut heap = BinaryHeap::new();

    for (bi, &lid) in joint_links.iter().enumerate() {
        dist_buf.fill(f64::INFINITY);
        heap.clear();

        let (head, tail) = rig.bone_segment_world(lid);
        let seg_len = (tail - head).length();
        let samples = ((seg_len / (0.4 * pitch)).ceil() as usize).clamp(2, 64);

        let mut seeded = false;
        for s in 0..=samples {
            let u = (s as f64) / (samples as f64);
            let pt = head.lerp(tail, u);
            let (ix, iy, iz) = world_to_cell(pt);
            let cid = grid_to_compact[cell_idx(ix, iy, iz)];
            if cid >= 0 {
                let v = cid as usize;
                if dist_buf[v] > 0.0 {
                    dist_buf[v] = 0.0;
                    heap.push(HeapEntry { dist: 0.0, voxel: v as u32 });
                    seeded = true;
                }
            }
        }

        // If bone lies outside the mesh, snap its midpoint to the nearest non-exterior voxel!
        if !seeded {
            let mid = (head + tail) * 0.5;
            let mut best_v = 0usize;
            let mut best_d2 = f64::INFINITY;
            for (vi, &vc) in compact_centers.iter().enumerate() {
                let d2 = (vc - mid).length_sq();
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_v = vi;
                }
            }
            let snap_d = best_d2.sqrt();
            dist_buf[best_v] = snap_d;
            heap.push(HeapEntry { dist: snap_d, voxel: best_v as u32 });
        }

        while let Some(HeapEntry { dist: d_cur, voxel: v_u32 }) = heap.pop() {
            let v = v_u32 as usize;
            if d_cur > dist_buf[v] + 1e-12 {
                continue;
            }
            let (ix, iy, iz) = compact_coords[v];
            for &(dx, dy, dz, step) in &neighbors26 {
                let nx_i = ix as isize + dx;
                let ny_i = iy as isize + dy;
                let nz_i = iz as isize + dz;
                if nx_i >= 0
                    && ny_i >= 0
                    && nz_i >= 0
                    && (nx_i as usize) < nx
                    && (ny_i as usize) < ny
                    && (nz_i as usize) < nz
                {
                    let cid = grid_to_compact[cell_idx(nx_i as usize, ny_i as usize, nz_i as usize)];
                    if cid >= 0 {
                        let nb = cid as usize;
                        let nd = d_cur + step;
                        if nd < dist_buf[nb] {
                            dist_buf[nb] = nd;
                            heap.push(HeapEntry { dist: nd, voxel: nb as u32 });
                        }
                    }
                }
            }
        }

        // Sub-voxel compensated distance per vertex
        for vi in 0..n_verts {
            let vv = vert_voxels[vi];
            let dv = dist_buf[vv];
            let d_world = if dv.is_finite() {
                dv + (world_verts[vi] - compact_centers[vv]).length()
            } else {
                // Disconnected floating shell fallback: exact point-to-segment Euclidean distance * 1.5
                1.5 * point_to_segment_dist(world_verts[vi], head, tail)
            };
            norm_dists[bi * n_verts + vi] = (d_world / diag).max(1e-4);
        }
    }

    let cache = GvbDistanceCache {
        joint_links: joint_links.to_vec(),
        normalized_distances: norm_dists,
        num_verts: n_verts,
    };

    // 5. Evaluate decoupled weight falloff & prune to glTF top-4 influences
    let (joints, weights) = evaluate_weights_from_cache(&cache, cfg.stiffness);

    let inverse_bind_transforms: Vec<Transform> = joint_links
        .iter()
        .map(|&lid| rig.links[lid.0].rest_world.inverse_rigid().compose(&mesh_rest_world))
        .collect();

    let mut skinned = SkinnedMesh {
        name: mesh.name.clone(),
        mesh,
        rest_world: mesh_rest_world,
        joint_links: joint_links.to_vec(),
        inverse_bind_transforms,
        joints,
        weights,
        cor_centers: None,
        deform_mode: cfg.deform_mode,
    };

    if cfg.compute_cor {
        let centers = crate::cor::compute_cor_centers(&skinned);
        skinned.cor_centers = Some(centers);
    }

    Ok((skinned, cache))
}

/// Evaluate top-4 normalized skinning weights from cached geodesic distances in O(V * B).
pub fn evaluate_weights_from_cache(
    cache: &GvbDistanceCache,
    stiffness: f64,
) -> (Vec<[u16; 4]>, Vec<[f32; 4]>) {
    let alpha = stiffness.clamp(0.0, 1.0);
    let n_bones = cache.joint_links.len();
    let n_verts = cache.num_verts;

    let mut joints = vec![[0u16; 4]; n_verts];
    let mut weights = vec![[0.0f32; 4]; n_verts];

    for vi in 0..n_verts {
        // Track top-4 (weight, bone_idx)
        let mut top: [(f64, u16); 4] = [(0.0, 0); 4];
        for bi in 0..n_bones {
            let d = cache.normalized_distances[bi * n_verts + vi];
            let denom = (1.0 - alpha) * d + alpha * d * d;
            let w = (1.0 / denom.max(1e-8)).powi(2);
            // Insert into sorted descending top-4
            if w > top[3].0 {
                top[3] = (w, bi as u16);
                for k in (1..4).rev() {
                    if top[k].0 > top[k - 1].0 {
                        top.swap(k, k - 1);
                    }
                }
            }
        }
        let sum: f64 = top.iter().map(|t| t.0).sum();
        if sum > 1e-12 {
            let inv = 1.0 / sum;
            for k in 0..4 {
                joints[vi][k] = top[k].1;
                weights[vi][k] = (top[k].0 * inv) as f32;
            }
            // Exact partition-of-unity correction in f32
            let fsum: f32 = weights[vi].iter().sum();
            if fsum > 0.0 {
                weights[vi][0] += 1.0 - fsum;
            }
        } else {
            joints[vi] = [0, 0, 0, 0];
            weights[vi] = [1.0, 0.0, 0.0, 0.0];
        }
    }

    (joints, weights)
}

fn point_to_segment_dist(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = b - a;
    let l2 = ab.length_sq();
    if l2 < 1e-12 {
        return (p - a).length();
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    (p - (a + ab * t)).length()
}
