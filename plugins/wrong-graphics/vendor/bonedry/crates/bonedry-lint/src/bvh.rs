use bonedry_core::{Aabb, Transform, TriMesh, Vec3};

#[derive(Debug, Clone)]
struct BvhNode {
    aabb: Aabb,
    left: usize,
    right: usize,
    tri_start: usize,
    tri_count: usize,
}

/// Pure-Rust binary AABB BVH over a triangle mesh for exact concave mesh-to-mesh distance queries.
#[derive(Debug, Clone)]
pub struct MeshBvh {
    nodes: Vec<BvhNode>,
    tri_order: Vec<usize>,
}

#[derive(Debug, Clone, Copy)]
pub struct MeshDistanceResult {
    pub distance: f64,
    pub point_a: Vec3,
    pub point_b: Vec3,
}

impl MeshBvh {
    pub fn build(mesh: &TriMesh) -> Self {
        let n = mesh.indices.len();
        if n == 0 {
            return Self { nodes: Vec::new(), tri_order: Vec::new() };
        }
        let mut tri_aabbs = Vec::with_capacity(n);
        let mut tri_centers = Vec::with_capacity(n);
        for &[i0, i1, i2] in &mesh.indices {
            let a = mesh.positions[i0 as usize];
            let b = mesh.positions[i1 as usize];
            let c = mesh.positions[i2 as usize];
            let mut bb = Aabb::from_point(a);
            bb.expand_point(b);
            bb.expand_point(c);
            tri_aabbs.push(bb);
            tri_centers.push((a + b + c) / 3.0);
        }
        let mut tri_order: Vec<usize> = (0..n).collect();
        let mut nodes = Vec::with_capacity(2 * n);
        Self::build_rec(&mut nodes, &mut tri_order, &tri_aabbs, &tri_centers, 0, n);
        Self { nodes, tri_order }
    }

    fn build_rec(
        nodes: &mut Vec<BvhNode>,
        order: &mut [usize],
        aabbs: &[Aabb],
        centers: &[Vec3],
        start: usize,
        count: usize,
    ) -> usize {
        let mut bb = Aabb::EMPTY;
        let mut c_bb = Aabb::EMPTY;
        for &ti in &order[start..start + count] {
            bb = bb.union(&aabbs[ti]);
            c_bb.expand_point(centers[ti]);
        }
        let node_idx = nodes.len();
        nodes.push(BvhNode { aabb: bb, left: 0, right: 0, tri_start: start, tri_count: count });

        if count <= 4 {
            return node_idx;
        }
        let ext = c_bb.extents();
        let axis = if ext.x >= ext.y && ext.x >= ext.z {
            0
        } else if ext.y >= ext.z {
            1
        } else {
            2
        };
        let slice = &mut order[start..start + count];
        slice.sort_by(|&a, &b| {
            let ca = match axis {
                0 => centers[a].x,
                1 => centers[a].y,
                _ => centers[a].z,
            };
            let cb = match axis {
                0 => centers[b].x,
                1 => centers[b].y,
                _ => centers[b].z,
            };
            ca.total_cmp(&cb)
        });
        let mid = count / 2;
        let left = Self::build_rec(nodes, order, aabbs, centers, start, mid);
        let right = Self::build_rec(nodes, order, aabbs, centers, start + mid, count - mid);
        nodes[node_idx].left = left;
        nodes[node_idx].right = right;
        nodes[node_idx].tri_count = 0;
        node_idx
    }
}

/// Exact closest point on triangle `(a, b, c)` to point `p` (Ericson, Real-Time Collision Detection).
fn closest_point_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }

    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a + ab * v;
    }

    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a + ac * w;
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    a + ab * v + ac * w
}

/// Exact closest points between segments `p1..q1` and `p2..q2` (Ericson).
fn closest_points_segments(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> (Vec3, Vec3) {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    let eps = 1e-14;

    let (s, t) = if a <= eps && e <= eps {
        (0.0, 0.0)
    } else if a <= eps {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(r);
        if e <= eps {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > eps {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    (p1 + d1 * s, p2 + d2 * t)
}

/// Test if segment `s0..s1` intersects triangle `(t0, t1, t2)`; returns intersection point if so.
fn segment_intersects_triangle(s0: Vec3, s1: Vec3, t0: Vec3, t1: Vec3, t2: Vec3) -> Option<Vec3> {
    let dir = s1 - s0;
    let e1 = t1 - t0;
    let e2 = t2 - t0;
    let pvec = dir.cross(e2);
    let det = e1.dot(pvec);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = s0 - t0;
    let u = tvec.dot(pvec) * inv_det;
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return None;
    }
    let qvec = tvec.cross(e1);
    let v = dir.dot(qvec) * inv_det;
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    let t = e2.dot(qvec) * inv_det;
    if (0.0..=1.0).contains(&t) {
        Some(s0 + dir * t)
    } else {
        None
    }
}

/// Exact distance (and closest/intersection points) between two 3D triangles.
fn tri_tri_distance(a: [Vec3; 3], b: [Vec3; 3]) -> (f64, Vec3, Vec3) {
    // 1. Intersection check (edges of A vs tri B, edges of B vs tri A)
    let edges_a = [(a[0], a[1]), (a[1], a[2]), (a[2], a[0])];
    let edges_b = [(b[0], b[1]), (b[1], b[2]), (b[2], b[0])];
    for &(s0, s1) in &edges_a {
        if let Some(hit) = segment_intersects_triangle(s0, s1, b[0], b[1], b[2]) {
            return (0.0, hit, hit);
        }
    }
    for &(s0, s1) in &edges_b {
        if let Some(hit) = segment_intersects_triangle(s0, s1, a[0], a[1], a[2]) {
            return (0.0, hit, hit);
        }
    }

    // 2. Disjoint minimum distance: 6 vertex-triangle + 9 edge-edge tests
    let mut best_d2 = f64::INFINITY;
    let mut best_pa = a[0];
    let mut best_pb = b[0];

    for &va in &a {
        let qb = closest_point_on_triangle(va, b[0], b[1], b[2]);
        let d2 = (va - qb).length_sq();
        if d2 < best_d2 {
            best_d2 = d2;
            best_pa = va;
            best_pb = qb;
        }
    }
    for &vb in &b {
        let qa = closest_point_on_triangle(vb, a[0], a[1], a[2]);
        let d2 = (qa - vb).length_sq();
        if d2 < best_d2 {
            best_d2 = d2;
            best_pa = qa;
            best_pb = vb;
        }
    }
    for &(a0, a1) in &edges_a {
        for &(b0, b1) in &edges_b {
            let (pa, pb) = closest_points_segments(a0, a1, b0, b1);
            let d2 = (pa - pb).length_sq();
            if d2 < best_d2 {
                best_d2 = d2;
                best_pa = pa;
                best_pb = pb;
            }
        }
    }
    (best_d2.sqrt(), best_pa, best_pb)
}

/// BVH-accelerated exact minimum distance between two transformed triangle meshes.
pub fn mesh_min_distance(
    mesh_a: &TriMesh,
    bvh_a: &MeshBvh,
    tf_a: &Transform,
    mesh_b: &TriMesh,
    bvh_b: &MeshBvh,
    tf_b: &Transform,
) -> MeshDistanceResult {
    if bvh_a.nodes.is_empty() || bvh_b.nodes.is_empty() {
        return MeshDistanceResult {
            distance: f64::INFINITY,
            point_a: Vec3::ZERO,
            point_b: Vec3::ZERO,
        };
    }
    let mut best_d2 = f64::INFINITY;
    let mut best_pa = Vec3::ZERO;
    let mut best_pb = Vec3::ZERO;

    // Recursive dual-BVH traversal with AABB lower-bound pruning
    let mut stack: Vec<(usize, usize)> = Vec::with_capacity(64);
    stack.push((0, 0));

    while let Some((ia, ib)) = stack.pop() {
        let na = &bvh_a.nodes[ia];
        let nb = &bvh_b.nodes[ib];
        let bba = na.aabb.transformed(tf_a);
        let bbb = nb.aabb.transformed(tf_b);
        if bba.distance_sq_to_aabb(&bbb) >= best_d2 {
            continue;
        }

        let a_leaf = na.tri_count > 0;
        let b_leaf = nb.tri_count > 0;
        if a_leaf && b_leaf {
            for &ta_idx in &bvh_a.tri_order[na.tri_start..na.tri_start + na.tri_count] {
                let ia3 = mesh_a.indices[ta_idx];
                let tri_a = [
                    tf_a.transform_point(mesh_a.positions[ia3[0] as usize]),
                    tf_a.transform_point(mesh_a.positions[ia3[1] as usize]),
                    tf_a.transform_point(mesh_a.positions[ia3[2] as usize]),
                ];
                for &tb_idx in &bvh_b.tri_order[nb.tri_start..nb.tri_start + nb.tri_count] {
                    let ib3 = mesh_b.indices[tb_idx];
                    let tri_b = [
                        tf_b.transform_point(mesh_b.positions[ib3[0] as usize]),
                        tf_b.transform_point(mesh_b.positions[ib3[1] as usize]),
                        tf_b.transform_point(mesh_b.positions[ib3[2] as usize]),
                    ];
                    let (d, pa, pb) = tri_tri_distance(tri_a, tri_b);
                    let d2 = d * d;
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_pa = pa;
                        best_pb = pb;
                        if best_d2 == 0.0 {
                            return MeshDistanceResult {
                                distance: 0.0,
                                point_a: best_pa,
                                point_b: best_pb,
                            };
                        }
                    }
                }
            }
        } else if a_leaf {
            stack.push((ia, nb.left));
            stack.push((ia, nb.right));
        } else if b_leaf {
            stack.push((na.left, ib));
            stack.push((na.right, ib));
        } else if na.aabb.diagonal() >= nb.aabb.diagonal() {
            stack.push((na.left, ib));
            stack.push((na.right, ib));
        } else {
            stack.push((ia, nb.left));
            stack.push((ia, nb.right));
        }
    }

    MeshDistanceResult {
        distance: best_d2.sqrt(),
        point_a: best_pa,
        point_b: best_pb,
    }
}
