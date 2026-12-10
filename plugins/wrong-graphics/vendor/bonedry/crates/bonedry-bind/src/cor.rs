use bonedry_core::{DeformMode, Quat, SkinnedMesh, Transform, Vec3};
use std::collections::{HashMap, HashSet, VecDeque};

const COR_SIGMA_SQ: f64 = 0.1 * 0.1;

/// Exact Le & Hodgins (SIGGRAPH 2016) pairwise weight similarity kernel `s(w_p, w_v)`
/// evaluated over sparse up-to-4-influence skin weight vectors.
#[inline]
pub fn weight_similarity(
    jp: &[u16; 4],
    wp: &[f32; 4],
    jv: &[u16; 4],
    wv: &[f32; 4],
) -> f64 {
    // Collect shared non-zero bone weights between p and v (at most 4 shared bones!)
    let mut shared: [(f64, f64); 4] = [(0.0, 0.0); 4];
    let mut n_shared = 0usize;
    for a in 0..4 {
        let wpa = wp[a] as f64;
        if wpa <= 1e-6 {
            continue;
        }
        let bone = jp[a];
        for b in 0..4 {
            if jv[b] == bone && wv[b] > 1e-6 {
                shared[n_shared] = (wpa, wv[b] as f64);
                n_shared += 1;
                break;
            }
        }
    }
    if n_shared < 2 {
        return 0.0;
    }

    let mut sum = 0.0f64;
    for j in 0..n_shared {
        let (wpj, wvj) = shared[j];
        for k in (j + 1)..n_shared {
            let (wpk, wvk) = shared[k];
            let diff = wpj * wvk - wpk * wvj;
            let term = wpj * wpk * wvj * wvk * (-(diff * diff) / COR_SIGMA_SQ).exp();
            // Symmetric sum over j != k counts both (j,k) and (k,j)
            sum += 2.0 * term;
        }
    }
    sum
}

/// Precompute Le & Hodgins (SIGGRAPH 2016) area-weighted optimal Centers of Rotation `p_i*`
/// once at bind time, accelerated via weight-pair seeding + triangle-adjacency BFS.
pub fn compute_cor_centers(skinned: &SkinnedMesh) -> Vec<Vec3> {
    let mesh = &skinned.mesh;
    let n_verts = mesh.positions.len();
    let n_tris = mesh.indices.len();
    if n_verts == 0 || n_tris == 0 {
        return Vec::new();
    }

    // 1. Precompute per-triangle centroid, area, and averaged top-4 weight vector
    let mut tri_centroids = Vec::with_capacity(n_tris);
    let mut tri_areas = Vec::with_capacity(n_tris);
    let mut tri_joints: Vec<[u16; 4]> = Vec::with_capacity(n_tris);
    let mut tri_weights: Vec<[f32; 4]> = Vec::with_capacity(n_tris);

    // Vertex -> incident triangles & triangle -> adjacent triangles for fast local BFS
    let mut vert_tris: Vec<Vec<usize>> = vec![Vec::new(); n_verts];

    for (ti, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        let a = mesh.positions[i0 as usize];
        let b = mesh.positions[i1 as usize];
        let c = mesh.positions[i2 as usize];
        tri_centroids.push((a + b + c) * (1.0 / 3.0));
        tri_areas.push(0.5 * (b - a).cross(c - a).length());
        vert_tris[i0 as usize].push(ti);
        vert_tris[i1 as usize].push(ti);
        vert_tris[i2 as usize].push(ti);

        // Merge & average vertex weights over triangle corners
        let mut accum: Vec<(u16, f32)> = Vec::with_capacity(12);
        for &vi in &[i0 as usize, i1 as usize, i2 as usize] {
            for k in 0..4 {
                let w = skinned.weights[vi][k];
                if w <= 1e-6 {
                    continue;
                }
                let j = skinned.joints[vi][k];
                if let Some(slot) = accum.iter_mut().find(|(bj, _)| *bj == j) {
                    slot.1 += w / 3.0;
                } else {
                    accum.push((j, w / 3.0));
                }
            }
        }
        accum.sort_by(|a, b| b.1.total_cmp(&a.1));
        let mut tj = [0u16; 4];
        let mut tw = [0.0f32; 4];
        let mut s = 0.0f32;
        for (k, &(bj, bw)) in accum.iter().take(4).enumerate() {
            tj[k] = bj;
            tw[k] = bw;
            s += bw;
        }
        if s > 1e-6 {
            for w in &mut tw {
                *w /= s;
            }
        }
        tri_joints.push(tj);
        tri_weights.push(tw);
    }

    // Build triangle adjacency list via shared edges
    let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(n_tris * 3);
    for (ti, &[a, b, c]) in mesh.indices.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let key = if u < v { (u, v) } else { (v, u) };
            edge_to_tris.entry(key).or_default().push(ti);
        }
    }
    let mut tri_adj: Vec<Vec<usize>> = vec![Vec::new(); n_tris];
    for list in edge_to_tris.values() {
        for &t1 in list {
            for &t2 in list {
                if t1 != t2 && !tri_adj[t1].contains(&t2) {
                    tri_adj[t1].push(t2);
                }
            }
        }
    }

    // 2. Per-vertex area-weighted CoR center via similarity-pruned BFS
    let mut centers = Vec::with_capacity(n_verts);
    let mut visited = HashSet::new();
    let mut queue = VecDeque::new();

    for vi in 0..n_verts {
        let jp = &skinned.joints[vi];
        let wp = &skinned.weights[vi];
        // Rigidly bound vertex (dominant weight >= 0.999) has zero blend ambiguity -> p* = v_i
        if wp[0] >= 0.999 || wp[1] <= 1e-4 {
            centers.push(mesh.positions[vi]);
            continue;
        }

        visited.clear();
        queue.clear();
        for &seed_t in &vert_tris[vi] {
            if visited.insert(seed_t) {
                queue.push_back(seed_t);
            }
        }

        let mut num = Vec3::ZERO;
        let mut den = 0.0f64;

        while let Some(ti) = queue.pop_front() {
            let sim = weight_similarity(jp, wp, &tri_joints[ti], &tri_weights[ti]);
            if sim > 1e-5 {
                let w_tri = sim * tri_areas[ti];
                num += tri_centroids[ti] * w_tri;
                den += w_tri;
                // Expand neighbors while similarity remains significant (Le & Hodgins pruning)
                if sim > 1e-4 && visited.len() < 256 {
                    for &nb in &tri_adj[ti] {
                        if visited.insert(nb) {
                            queue.push_back(nb);
                        }
                    }
                }
            }
        }

        if den > 1e-12 {
            centers.push(num / den);
        } else {
            centers.push(mesh.positions[vi]);
        }
    }

    centers
}

/// Compute per-bone skinning transforms `M_j = bone_world_j * inverse_bind_j`.
fn skin_matrices(skinned: &SkinnedMesh, bone_world_tfs: &[Transform]) -> Vec<Transform> {
    skinned
        .joint_links
        .iter()
        .zip(skinned.inverse_bind_transforms.iter())
        .map(|(&lid, ibm)| {
            let bw = bone_world_tfs.get(lid.0).copied().unwrap_or(Transform::IDENTITY);
            bw.compose(ibm)
        })
        .collect()
}

/// Standard Linear Blend Skinning (LBS) evaluator (matches glTF / GPU vertex shaders).
pub fn deform_lbs(skinned: &SkinnedMesh, bone_world_tfs: &[Transform]) -> Vec<Vec3> {
    let mats = skin_matrices(skinned, bone_world_tfs);
    let n = skinned.mesh.positions.len();
    let mut out = Vec::with_capacity(n);
    for vi in 0..n {
        let p = skinned.mesh.positions[vi];
        let mut acc = Vec3::ZERO;
        for k in 0..4 {
            let w = skinned.weights[vi][k] as f64;
            if w > 0.0 {
                let m = &mats[skinned.joints[vi][k] as usize];
                acc += m.transform_point(p) * w;
            }
        }
        out.push(acc);
    }
    out
}

/// Dual Quaternion Skinning (DQS) evaluator with shortest-arc hemisphere alignment.
pub fn deform_dqs(skinned: &SkinnedMesh, bone_world_tfs: &[Transform]) -> Vec<Vec3> {
    let mats = skin_matrices(skinned, bone_world_tfs);
    // Convert rigid transform (R, t) to unit dual quaternion (q_r, q_d = 0.5 * [t, 0] * q_r)
    let dqs: Vec<(Quat, Quat)> = mats
        .iter()
        .map(|tf| {
            let qr = tf.rot.normalize();
            let tq = Quat::from_xyzw(tf.pos.x, tf.pos.y, tf.pos.z, 0.0);
            let qd = tq.mul(qr);
            let qd = Quat::from_xyzw(0.5 * qd.x, 0.5 * qd.y, 0.5 * qd.z, 0.5 * qd.w);
            (qr, qd)
        })
        .collect();

    let n = skinned.mesh.positions.len();
    let mut out = Vec::with_capacity(n);
    for vi in 0..n {
        let p = skinned.mesh.positions[vi];
        let mut br = Quat::from_xyzw(0.0, 0.0, 0.0, 0.0);
        let mut bd = Quat::from_xyzw(0.0, 0.0, 0.0, 0.0);
        let ref_q = dqs[skinned.joints[vi][0] as usize].0;
        for k in 0..4 {
            let w = skinned.weights[vi][k] as f64;
            if w <= 0.0 {
                continue;
            }
            let (qr, qd) = dqs[skinned.joints[vi][k] as usize];
            let s = if qr.dot(ref_q) < 0.0 { -w } else { w };
            br.x += s * qr.x;
            br.y += s * qr.y;
            br.z += s * qr.z;
            br.w += s * qr.w;
            bd.x += s * qd.x;
            bd.y += s * qd.y;
            bd.z += s * qd.z;
            bd.w += s * qd.w;
        }
        let norm = br.norm().max(1e-12);
        let qr = Quat::from_xyzw(br.x / norm, br.y / norm, br.z / norm, br.w / norm);
        let qd = Quat::from_xyzw(bd.x / norm, bd.y / norm, bd.z / norm, bd.w / norm);
        // Extract translation t = 2 * q_d * q_r^*
        let tq = qd.mul(qr.conjugate());
        let t = Vec3::new(2.0 * tq.x, 2.0 * tq.y, 2.0 * tq.z);
        out.push(qr.rotate_vec3(p) + t);
    }
    out
}

/// Le & Hodgins (SIGGRAPH 2016) Optimized Centers of Rotation (CoR) skinning runtime evaluator.
/// Eliminates BOTH LBS candy-wrapper twist collapse AND DQS joint bulging.
pub fn deform_cor(skinned: &SkinnedMesh, bone_world_tfs: &[Transform]) -> Vec<Vec3> {
    let mats = skin_matrices(skinned, bone_world_tfs);
    let n = skinned.mesh.positions.len();
    let centers = skinned.cor_centers.as_deref();
    let mut out = Vec::with_capacity(n);

    for vi in 0..n {
        let p = skinned.mesh.positions[vi];
        let p_star = centers.and_then(|c| c.get(vi).copied()).unwrap_or(p);

        // 1. Hemisphere-aligned QLERP blended rotation q_p
        let ref_q = mats[skinned.joints[vi][0] as usize].rot.normalize();
        let mut q_acc = Quat::from_xyzw(0.0, 0.0, 0.0, 0.0);
        let mut p_star_lbs = Vec3::ZERO;

        for k in 0..4 {
            let w = skinned.weights[vi][k] as f64;
            if w <= 0.0 {
                continue;
            }
            let m = &mats[skinned.joints[vi][k] as usize];
            let qj = m.rot.normalize();
            let sign = if qj.dot(ref_q) < 0.0 { -1.0 } else { 1.0 };
            q_acc.x += w * sign * qj.x;
            q_acc.y += w * sign * qj.y;
            q_acc.z += w * sign * qj.z;
            q_acc.w += w * sign * qj.w;

            // LBS-displaced center of rotation
            p_star_lbs += m.transform_point(p_star) * w;
        }
        let q_p = q_acc.normalize();
        // Rigid translation around p_star: t_i = p_star_lbs - R_p * p_star
        let t_i = p_star_lbs - q_p.rotate_vec3(p_star);
        out.push(q_p.rotate_vec3(p) + t_i);
    }
    out
}

/// Dispatch deformation using `skinned.deform_mode` (`Cor`, `Dqs`, or `Lbs`).
pub fn deform_skinned_mesh(skinned: &SkinnedMesh, bone_world_tfs: &[Transform]) -> Vec<Vec3> {
    match skinned.deform_mode {
        DeformMode::Cor => deform_cor(skinned, bone_world_tfs),
        DeformMode::Dqs => deform_dqs(skinned, bone_world_tfs),
        DeformMode::Lbs => deform_lbs(skinned, bone_world_tfs),
    }
}
