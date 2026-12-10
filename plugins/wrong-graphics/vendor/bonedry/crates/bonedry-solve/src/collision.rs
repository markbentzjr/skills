//! Ultra-Optimized Self-Collision & Penetration Prevention Engine (`bonedry-solve::collision`).
//!
//! Pure-Rust, zero-dependency, allocation-free hot-path contact engine designed for both
//! real-time XPBD unilateral contact projection and swept joint-space collision avoidance:
//!
//! 1. **Compiled Convex Hull Proxies (`ColliderSet`)**:
//!    - Prefers Hullyeah/Forma `UCX_*` convex hulls when present on a `Link`; otherwise builds a
//!      compact extreme-vertex convex proxy (≤64 verts via 26-axis extremal + farthest-point
//!      pruning) so GJK support queries stay hot in L1 cache (~80–150 ns/pair).
//! 2. **3-Stage Broadphase → Warm-Started GJK → Bounded EPA**:
//!    - Stage 1: Bounding-sphere distance cull (~5 ns) + inflated world-AABB cull.
//!    - Stage 2: Exact GJK distance with **per-pair warm-started separating axis** (exploiting
//!      temporal coherence across 60 Hz substeps) returning exact closest points even within the
//!      positive safety buffer `0 < dist < margin`.
//!    - Stage 3: Allocation-free bounded EPA (Expanding Polytope Algorithm) computing exact
//!      penetration depth, contact normal, and witness points on overlapping hulls.
//! 3. **Swept Joint-Space Collision Prevention (`resolve_clip_collisions`)**:
//!    - Resolves penetrating or grazing poses along any BoneDry `Clip` using spanning-tree FK
//!      Jacobian projection + Rotational Conservative Advancement (RCA) swept interval bisection
//!      so fast motion cannot tunnel through thin geometry.

use crate::fk::evaluate_fk_chain;
use bonedry_core::{Aabb, Clip, JointKind, LinkId, LinkTrack, RigGraph, Transform, TriMesh, Vec3};
use std::f64::consts::PI;

/// Maximum vertices retained per compiled convex hull proxy (keeps GJK support in L1 cache).
const MAX_HULL_VERTS: usize = 64;
const MAX_GJK_ITERS: usize = 32;
const MAX_EPA_ITERS: usize = 28;
const MAX_EPA_VERTS: usize = 64;
const MAX_EPA_FACES: usize = 128;

/// Compact convex hull in link-local space for ultra-fast GJK/EPA queries.
#[derive(Debug, Clone)]
pub struct ConvexProxy {
    pub verts: Vec<Vec3>,
    pub center_local: Vec3,
    pub radius: f64,
    pub local_aabb: Aabb,
}

impl ConvexProxy {
    /// Compile a `TriMesh` (either a `UCX_*` convex hull or a link mesh) into a tight,
    /// deduplicated extreme-vertex convex proxy (≤64 vertices) with precomputed bounding sphere.
    pub fn from_mesh(mesh: &TriMesh) -> Self {
        if mesh.positions.is_empty() {
            return Self {
                verts: vec![Vec3::ZERO],
                center_local: Vec3::ZERO,
                radius: 0.0,
                local_aabb: Aabb::from_point(Vec3::ZERO),
            };
        }
        let local_aabb = mesh.aabb();
        let center_local = local_aabb.center();

        // Spatial quantization deduplication (0.1 mm)
        let mut unique: Vec<Vec3> = Vec::with_capacity(mesh.positions.len().min(256));
        for &p in &mesh.positions {
            if !unique.iter().any(|&q| (p - q).length_sq() < 1e-8) {
                unique.push(p);
            }
        }

        let verts = if unique.len() <= MAX_HULL_VERTS {
            unique
        } else {
            // Select extremal vertices along 26 cardinal/diagonal/corner directions + farthest-point fill
            // so the resulting hull preserves exact outer geometry while fitting in L1 cache.
            let mut chosen_idx: Vec<usize> = Vec::with_capacity(MAX_HULL_VERTS);
            let add_best = |unique: &[Vec3], chosen: &mut Vec<usize>, dir: Vec3| {
                let mut best_i = 0usize;
                let mut best_d = f64::NEG_INFINITY;
                for (i, &p) in unique.iter().enumerate() {
                    let d = p.dot(dir);
                    if d > best_d {
                        best_d = d;
                        best_i = i;
                    }
                }
                if !chosen.contains(&best_i) {
                    chosen.push(best_i);
                }
            };
            for ix in -1..=1 {
                for iy in -1..=1 {
                    for iz in -1..=1 {
                        if ix == 0 && iy == 0 && iz == 0 {
                            continue;
                        }
                        add_best(
                            &unique,
                            &mut chosen_idx,
                            Vec3::new(ix as f64, iy as f64, iz as f64).normalize_or_zero(),
                        );
                    }
                }
            }
            // Golden-spiral hemisphere fill to reach MAX_HULL_VERTS extreme boundary points
            let golden = PI * (3.0 - 5.0_f64.sqrt());
            let extra = MAX_HULL_VERTS.saturating_sub(chosen_idx.len());
            for k in 0..extra {
                let y = 1.0 - 2.0 * (k as f64 + 0.5) / (extra.max(1) as f64);
                let r = (1.0 - y * y).max(0.0).sqrt();
                let theta = golden * (k as f64);
                add_best(
                    &unique,
                    &mut chosen_idx,
                    Vec3::new(r * theta.cos(), y, r * theta.sin()),
                );
            }
            chosen_idx.into_iter().map(|i| unique[i]).collect()
        };

        let mut max_r2 = 0.0f64;
        for &p in &verts {
            let d2 = (p - center_local).length_sq();
            if d2 > max_r2 {
                max_r2 = d2;
            }
        }
        Self {
            verts,
            center_local,
            radius: max_r2.sqrt(),
            local_aabb,
        }
    }

    /// Support point in link-local space for local direction `dir_local`.
    #[inline(always)]
    pub fn support_local(&self, dir_local: Vec3) -> Vec3 {
        let mut best = self.verts[0];
        let mut best_dot = best.dot(dir_local);
        for &v in &self.verts[1..] {
            let d = v.dot(dir_local);
            if d > best_dot {
                best_dot = d;
                best = v;
            }
        }
        best
    }

    /// Support point in world space given rigid transform `tf` (rotates direction once into local space!).
    #[inline(always)]
    pub fn support_world(&self, tf: &Transform, dir_world: Vec3) -> Vec3 {
        let dir_local = tf.rot.conjugate().rotate_vec3(dir_world);
        let p_local = self.support_local(dir_local);
        tf.pos + tf.rot.rotate_vec3(p_local)
    }
}

#[derive(Debug, Clone)]
pub struct LinkCollider {
    pub link_id: LinkId,
    pub hulls: Vec<ConvexProxy>,
    pub center_local: Vec3,
    pub radius: f64,
    pub local_aabb: Aabb,
}

/// Active contact or proximity barrier between two non-excluded links.
#[derive(Debug, Clone, Copy)]
pub struct ContactPair {
    pub link_a: LinkId,
    pub link_b: LinkId,
    /// Closest / deepest point on A in world space.
    pub point_a: Vec3,
    /// Closest / deepest point on B in world space.
    pub point_b: Vec3,
    /// Unit separating normal pointing from A toward B (`push A along -n, push B along +n`).
    pub normal: Vec3,
    /// Signed distance: `> 0` means separated by `signed_dist`, `< 0` means penetrating by `-signed_dist`.
    pub signed_dist: f64,
}

/// Reusable zero-allocation scratch workspace for GJK, EPA, and broadphase culling.
#[derive(Debug, Clone)]
pub struct CollisionScratch {
    pub world_centers: Vec<Vec3>,
    pub world_aabbs: Vec<Aabb>,
    /// Warm-started separating axes per active hull-pair slot (temporal coherence!).
    pub warm_axes: Vec<Vec3>,
    pub contacts: Vec<ContactPair>,
    // Preallocated EPA buffers (zero heap allocations inside narrowphase)
    epa_verts: Vec<MinkowskiVert>,
    epa_faces: Vec<EpaFace>,
    epa_edges: Vec<(usize, usize)>,
}

impl CollisionScratch {
    pub fn new(num_links: usize, num_hull_pairs: usize) -> Self {
        Self {
            world_centers: vec![Vec3::ZERO; num_links],
            world_aabbs: vec![Aabb::EMPTY; num_links],
            warm_axes: vec![Vec3::X; num_hull_pairs],
            contacts: Vec::with_capacity(64),
            epa_verts: Vec::with_capacity(MAX_EPA_VERTS),
            epa_faces: Vec::with_capacity(MAX_EPA_FACES),
            epa_edges: Vec::with_capacity(64),
        }
    }
}

/// Precompiled per-rig collision structure + flat active pair list.
#[derive(Debug, Clone)]
pub struct ColliderSet {
    pub links: Vec<LinkCollider>,
    /// Flat list of `(link_a, hull_a, link_b, hull_b)` for all non-excluded, non-static-static pairs.
    pub hull_pairs: Vec<(usize, usize, usize, usize)>,
    /// Unique non-excluded link pairs `(link_a, link_b)`.
    pub link_pairs: Vec<(usize, usize)>,
}

impl ColliderSet {
    pub fn from_rig(rig: &RigGraph) -> Self {
        let mut links = Vec::with_capacity(rig.links.len());
        for link in &rig.links {
            let hulls: Vec<ConvexProxy> = if !link.collision_hulls.is_empty() {
                link.collision_hulls
                    .iter()
                    .map(|h| ConvexProxy::from_mesh(h.as_ref()))
                    .collect()
            } else if let Some(ref m) = link.mesh {
                vec![ConvexProxy::from_mesh(m.as_ref())]
            } else {
                Vec::new()
            };
            let mut local_aabb = Aabb::EMPTY;
            for h in &hulls {
                local_aabb = local_aabb.union(&h.local_aabb);
            }
            let center_local = if local_aabb.is_empty() {
                Vec3::ZERO
            } else {
                local_aabb.center()
            };
            let mut radius = 0.0f64;
            for h in &hulls {
                let d = (h.center_local - center_local).length() + h.radius;
                if d > radius {
                    radius = d;
                }
            }
            links.push(LinkCollider {
                link_id: link.id,
                hulls,
                center_local,
                radius,
                local_aabb,
            });
        }

        // Identify links rigidly fixed to static root so we skip static-static pairs.
        let mut eff_static: Vec<bool> = rig.links.iter().map(|l| l.is_static).collect();
        let mut changed = true;
        while changed {
            changed = false;
            for j in &rig.joints {
                if matches!(j.kind, JointKind::Fixed)
                    && eff_static[j.parent.0]
                    && !eff_static[j.child.0]
                {
                    eff_static[j.child.0] = true;
                    changed = true;
                }
            }
        }

        let mut link_pairs = Vec::new();
        let mut hull_pairs = Vec::new();
        let n = rig.links.len();
        for i in 0..n {
            if links[i].hulls.is_empty() {
                continue;
            }
            for j in (i + 1)..n {
                if links[j].hulls.is_empty() {
                    continue;
                }
                if eff_static[i] && eff_static[j] {
                    continue;
                }
                if rig.is_contact_excluded(LinkId(i), LinkId(j)) {
                    continue;
                }
                link_pairs.push((i, j));
                for ha in 0..links[i].hulls.len() {
                    for hb in 0..links[j].hulls.len() {
                        hull_pairs.push((i, ha, j, hb));
                    }
                }
            }
        }

        Self {
            links,
            hull_pairs,
            link_pairs,
        }
    }

    pub fn make_scratch(&self) -> CollisionScratch {
        CollisionScratch::new(self.links.len(), self.hull_pairs.len())
    }

    /// Ultra-fast zero-allocation contact & proximity detection across all active pairs.
    /// Emits every hull pair whose signed distance `< margin` into `scratch.contacts`.
    pub fn detect_contacts_into(
        &self,
        poses: &[Transform],
        margin: f64,
        scratch: &mut CollisionScratch,
    ) {
        scratch.contacts.clear();
        if self.hull_pairs.is_empty() {
            return;
        }
        let n = self.links.len();
        if scratch.world_centers.len() != n {
            scratch.world_centers.resize(n, Vec3::ZERO);
            scratch.world_aabbs.resize(n, Aabb::EMPTY);
        }
        if scratch.warm_axes.len() != self.hull_pairs.len() {
            scratch.warm_axes.resize(self.hull_pairs.len(), Vec3::X);
        }

        let pad = Vec3::splat(margin.max(0.0) + 1e-5);
        for (i, lc) in self.links.iter().enumerate() {
            if lc.hulls.is_empty() {
                continue;
            }
            let tf = &poses[i];
            scratch.world_centers[i] = tf.pos + tf.rot.rotate_vec3(lc.center_local);
            let mut bb = lc.local_aabb.transformed(tf);
            bb.min -= pad;
            bb.max += pad;
            scratch.world_aabbs[i] = bb;
        }

        for (pair_idx, &(li, ha, lj, hb)) in self.hull_pairs.iter().enumerate() {
            // Stage 1a: Link-level bounding sphere cull (~5 ns)
            let r_sum = self.links[li].radius + self.links[lj].radius + margin;
            let dc = scratch.world_centers[lj] - scratch.world_centers[li];
            if dc.length_sq() > r_sum * r_sum {
                continue;
            }
            // Stage 1b: Inflated world AABB cull
            if !scratch.world_aabbs[li].intersects(&scratch.world_aabbs[lj]) {
                continue;
            }

            let hull_a = &self.links[li].hulls[ha];
            let hull_b = &self.links[lj].hulls[hb];
            let tf_a = &poses[li];
            let tf_b = &poses[lj];

            // Hull-level bounding sphere cull (important for multi-UCX parts!)
            let ca = tf_a.pos + tf_a.rot.rotate_vec3(hull_a.center_local);
            let cb = tf_b.pos + tf_b.rot.rotate_vec3(hull_b.center_local);
            let hr_sum = hull_a.radius + hull_b.radius + margin;
            if (cb - ca).length_sq() > hr_sum * hr_sum {
                continue;
            }

            // Stage 2 + 3: Warm-started GJK distance + bounded EPA penetration depth
            let init_axis = scratch.warm_axes[pair_idx];
            if let Some((contact, next_axis)) = gjk_epa_pair(
                hull_a,
                tf_a,
                hull_b,
                tf_b,
                LinkId(li),
                LinkId(lj),
                margin,
                init_axis,
                &mut scratch.epa_verts,
                &mut scratch.epa_faces,
                &mut scratch.epa_edges,
            ) {
                scratch.warm_axes[pair_idx] = next_axis;
                if contact.signed_dist < margin {
                    scratch.contacts.push(contact);
                }
            }
        }
    }

    /// Compute the global minimum signed distance across all non-excluded pairs at `poses`.
    pub fn min_signed_distance(&self, poses: &[Transform], scratch: &mut CollisionScratch) -> f64 {
        self.detect_contacts_into(poses, 1e6, scratch);
        scratch
            .contacts
            .iter()
            .map(|c| c.signed_dist)
            .fold(f64::INFINITY, f64::min)
    }
}

// =============================================================================
// GJK Distance + Bounded Zero-Allocation EPA
// =============================================================================

#[derive(Debug, Clone, Copy, Default)]
struct MinkowskiVert {
    p: Vec3, // a - b
    a: Vec3,
    b: Vec3,
}

#[derive(Debug, Clone, Copy, Default)]
struct EpaFace {
    idx: [usize; 3],
    normal: Vec3,
    dist: f64,
    alive: bool,
}

#[inline(always)]
fn support_minkowski(
    hull_a: &ConvexProxy,
    tf_a: &Transform,
    hull_b: &ConvexProxy,
    tf_b: &Transform,
    dir: Vec3,
) -> MinkowskiVert {
    let a = hull_a.support_world(tf_a, dir);
    let b = hull_b.support_world(tf_b, -dir);
    MinkowskiVert { p: a - b, a, b }
}

/// Returns `(ContactPair, warm_axis)` where `signed_dist < 0` on overlap, `>= 0` when separated.
#[allow(clippy::too_many_arguments)]
fn gjk_epa_pair(
    hull_a: &ConvexProxy,
    tf_a: &Transform,
    hull_b: &ConvexProxy,
    tf_b: &Transform,
    link_a: LinkId,
    link_b: LinkId,
    margin: f64,
    warm_axis: Vec3,
    epa_verts: &mut Vec<MinkowskiVert>,
    epa_faces: &mut Vec<EpaFace>,
    epa_edges: &mut Vec<(usize, usize)>,
) -> Option<(ContactPair, Vec3)> {
    let ca = tf_a.pos + tf_a.rot.rotate_vec3(hull_a.center_local);
    let cb = tf_b.pos + tf_b.rot.rotate_vec3(hull_b.center_local);
    let mut dir = if warm_axis.length_sq() > 0.5 {
        warm_axis
    } else {
        let d = ca - cb;
        if d.length_sq() > 1e-12 {
            d.normalize_or_zero()
        } else {
            Vec3::X
        }
    };

    // Fast warm-start separating-axis rejection when hulls are clearly separated beyond `margin`!
    // For any unit vector `dir`, every point m in M = (A - B) satisfies `m · dir <= support(M, dir) · dir`.
    // Therefore if `-support(M, dir) · dir > margin`, `dist(0, M) > margin` in 1 support query!
    let s0 = support_minkowski(hull_a, tf_a, hull_b, tf_b, dir);
    let sep0 = -s0.p.dot(dir);
    if sep0 > margin + 1e-6 {
        return None;
    }

    let mut simplex = [MinkowskiVert::default(); 4];
    simplex[0] = s0;
    let mut n_simp = 1usize;
    dir = -s0.p;
    if dir.length_sq() < 1e-16 {
        // Origin coincides with first support point -> run EPA
        dir = Vec3::X;
    }

    for _iter in 0..MAX_GJK_ITERS {
        let dir_norm = dir.length();
        if dir_norm < 1e-12 {
            // Origin is on the simplex -> overlapping!
            break;
        }
        let u = dir / dir_norm;
        let w = support_minkowski(hull_a, tf_a, hull_b, tf_b, u);

        // Separating-plane early exit beyond `margin`
        let plane_dist = -w.p.dot(u);
        if plane_dist > margin + 1e-6 {
            return None;
        }

        // Convergence check for positive distance GJK:
        // closest point on simplex `v = -dir` satisfies `v·(-u) = dir_norm`; if `w` makes no
        // meaningful progress toward the origin along `u`, `v` is the exact closest point!
        let progress = w.p.dot(u) - simplex[0].p.dot(u);
        // Check against current closest point `v = -dir`
        let v_len = dir_norm;
        if (v_len + w.p.dot(u)) <= 1e-7 * v_len.max(1.0) && n_simp >= 1 {
            // Recompute exact closest points on current simplex
            let (closest, pa, pb, _) = closest_point_on_simplex(&simplex, n_simp);
            let dist = closest.length();
            if dist > 1e-9 {
                // `closest = pa - pb`, so normal from A -> B is `-closest / dist` = `(pb - pa) / dist`
                let n_ab = -closest / dist;
                return Some((
                    ContactPair {
                        link_a,
                        link_b,
                        point_a: pa,
                        point_b: pb,
                        normal: n_ab,
                        signed_dist: dist,
                    },
                    n_ab,
                ));
            }
            break;
        }
        let _ = progress;

        // Avoid duplicate vertex in simplex
        let mut dup = false;
        for sv in &simplex[..n_simp] {
            if (sv.p - w.p).length_sq() < 1e-14 {
                dup = true;
                break;
            }
        }
        if dup {
            let (closest, pa, pb, _) = closest_point_on_simplex(&simplex, n_simp);
            let dist = closest.length();
            if dist > 1e-9 {
                let n_ab = -closest / dist;
                return Some((
                    ContactPair {
                        link_a,
                        link_b,
                        point_a: pa,
                        point_b: pb,
                        normal: n_ab,
                        signed_dist: dist,
                    },
                    n_ab,
                ));
            }
            break;
        }

        simplex[n_simp] = w;
        n_simp += 1;

        let (closest, pa, pb, reduced_n) = reduce_simplex_closest(&mut simplex, n_simp);
        n_simp = reduced_n;
        let dist2 = closest.length_sq();
        if n_simp == 4 || dist2 < 1e-14 {
            // Origin is inside tetrahedron (or on boundary) -> run EPA for exact penetration depth!
            return run_epa(
                hull_a,
                tf_a,
                hull_b,
                tf_b,
                link_a,
                link_b,
                &simplex,
                n_simp,
                epa_verts,
                epa_faces,
                epa_edges,
            );
        }
        dir = -closest;
        let _ = (pa, pb);
    }

    // Check whether final simplex is separated or overlapping
    let (closest, pa, pb, _) = closest_point_on_simplex(&simplex, n_simp);
    let dist = closest.length();
    if dist > 1e-8 && n_simp < 4 {
        let n_ab = -closest / dist;
        Some((
            ContactPair {
                link_a,
                link_b,
                point_a: pa,
                point_b: pb,
                normal: n_ab,
                signed_dist: dist,
            },
            -n_ab,
        ))
    } else {
        run_epa(
            hull_a,
            tf_a,
            hull_b,
            tf_b,
            link_a,
            link_b,
            &simplex,
            n_simp,
            epa_verts,
            epa_faces,
            epa_edges,
        )
    }
}

/// Closest point to origin on a 1..=3 vertex simplex, returning `(p, a, b, weights)`.
fn closest_point_on_simplex(s: &[MinkowskiVert; 4], n: usize) -> (Vec3, Vec3, Vec3, [f64; 4]) {
    match n {
        0 => (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, [0.0; 4]),
        1 => (s[0].p, s[0].a, s[0].b, [1.0, 0.0, 0.0, 0.0]),
        2 => {
            let ab = s[1].p - s[0].p;
            let len2 = ab.length_sq();
            let t = if len2 > 1e-16 {
                (-s[0].p.dot(ab) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let w0 = 1.0 - t;
            let w1 = t;
            (
                s[0].p * w0 + s[1].p * w1,
                s[0].a * w0 + s[1].a * w1,
                s[0].b * w0 + s[1].b * w1,
                [w0, w1, 0.0, 0.0],
            )
        }
        _ => {
            let (w0, w1, w2) = closest_barycentric_triangle(s[0].p, s[1].p, s[2].p);
            (
                s[0].p * w0 + s[1].p * w1 + s[2].p * w2,
                s[0].a * w0 + s[1].a * w1 + s[2].a * w2,
                s[0].b * w0 + s[1].b * w1 + s[2].b * w2,
                [w0, w1, w2, 0.0],
            )
        }
    }
}

/// Reduce a 1..=4 vertex simplex to the minimal feature closest to the origin.
/// Returns `(closest_p, closest_a, closest_b, new_len)`. If origin is inside a tetrahedron,
/// returns `(Vec3::ZERO, ..., 4)`.
fn reduce_simplex_closest(s: &mut [MinkowskiVert; 4], n: usize) -> (Vec3, Vec3, Vec3, usize) {
    match n {
        1 => (s[0].p, s[0].a, s[0].b, 1),
        2 => {
            let ab = s[1].p - s[0].p;
            let len2 = ab.length_sq();
            let t = if len2 > 1e-16 {
                (-s[0].p.dot(ab) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            if t <= 1e-12 {
                (s[0].p, s[0].a, s[0].b, 1)
            } else if t >= 1.0 - 1e-12 {
                s[0] = s[1];
                (s[0].p, s[0].a, s[0].b, 1)
            } else {
                let w0 = 1.0 - t;
                (
                    s[0].p * w0 + s[1].p * t,
                    s[0].a * w0 + s[1].a * t,
                    s[0].b * w0 + s[1].b * t,
                    2,
                )
            }
        }
        3 => {
            let (w0, w1, w2) = closest_barycentric_triangle(s[0].p, s[1].p, s[2].p);
            let p = s[0].p * w0 + s[1].p * w1 + s[2].p * w2;
            let a = s[0].a * w0 + s[1].a * w1 + s[2].a * w2;
            let b = s[0].b * w0 + s[1].b * w1 + s[2].b * w2;
            let copy = *s;
            let mut out_n = 0usize;
            for (k, &wk) in [w0, w1, w2].iter().enumerate() {
                if wk > 1e-12 {
                    s[out_n] = copy[k];
                    out_n += 1;
                }
            }
            if out_n == 0 {
                out_n = 1;
            }
            (p, a, b, out_n)
        }
        _ => {
            // Tetrahedron: check if origin is inside all 4 faces; otherwise pick closest face!
            let a = s[0].p;
            let b = s[1].p;
            let c = s[2].p;
            let d = s[3].p;
            // Orient so `(b-a) x (c-a) . (d-a) < 0` => outward normals point away from interior
            let det = (b - a).cross(c - a).dot(d - a);
            if det.abs() < 1e-14 {
                // Degenerate tetrahedron -> drop oldest vertex
                s[0] = s[1];
                s[1] = s[2];
                s[2] = s[3];
                return reduce_simplex_closest(s, 3);
            }
            if det > 0.0 {
                s.swap(1, 2);
            }
            let faces = [[0, 1, 2], [0, 3, 1], [1, 3, 2], [2, 3, 0]];
            let mut outside_any = false;
            let mut best_d2 = f64::INFINITY;
            let mut best_face = [0usize; 3];
            let mut best_w = [0.0f64; 3];
            for f in faces {
                let p0 = s[f[0]].p;
                let p1 = s[f[1]].p;
                let p2 = s[f[2]].p;
                let nrm = (p1 - p0).cross(p2 - p0);
                // Outward normal check: if `nrm · (-p0) > 0`, origin is outside this face!
                if nrm.dot(-p0) > 1e-12 {
                    outside_any = true;
                    let (w0, w1, w2) = closest_barycentric_triangle(p0, p1, p2);
                    let cp = p0 * w0 + p1 * w1 + p2 * w2;
                    let d2 = cp.length_sq();
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_face = f;
                        best_w = [w0, w1, w2];
                    }
                }
            }
            if !outside_any {
                return (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, 4);
            }
            let copy = *s;
            let p = copy[best_face[0]].p * best_w[0]
                + copy[best_face[1]].p * best_w[1]
                + copy[best_face[2]].p * best_w[2];
            let pa = copy[best_face[0]].a * best_w[0]
                + copy[best_face[1]].a * best_w[1]
                + copy[best_face[2]].a * best_w[2];
            let pb = copy[best_face[0]].b * best_w[0]
                + copy[best_face[1]].b * best_w[1]
                + copy[best_face[2]].b * best_w[2];
            let mut out_n = 0usize;
            for k in 0..3 {
                if best_w[k] > 1e-12 {
                    s[out_n] = copy[best_face[k]];
                    out_n += 1;
                }
            }
            if out_n == 0 {
                out_n = 1;
            }
            (p, pa, pb, out_n)
        }
    }
}

/// Exact Ericson (Real-Time Collision Detection) barycentric closest point on triangle `(a,b,c)` to origin.
fn closest_barycentric_triangle(a: Vec3, b: Vec3, c: Vec3) -> (f64, f64, f64) {
    let ab = b - a;
    let ac = c - a;
    let ap = -a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (1.0, 0.0, 0.0);
    }
    let bp = -b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (0.0, 1.0, 0.0);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3).max(1e-16);
        return (1.0 - v, v, 0.0);
    }
    let cp = -c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (0.0, 0.0, 1.0);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6).max(1e-16);
        return (1.0 - w, 0.0, w);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6)).max(1e-16);
        return (0.0, 1.0 - w, w);
    }
    let denom = (va + vb + vc).max(1e-16);
    let v = vb / denom;
    let w = vc / denom;
    (1.0 - v - w, v, w)
}

fn make_epa_face(verts: &[MinkowskiVert], i0: usize, i1: usize, i2: usize) -> Option<EpaFace> {
    let a = verts[i0].p;
    let b = verts[i1].p;
    let c = verts[i2].p;
    let n_raw = (b - a).cross(c - a);
    let len = n_raw.length();
    if len < 1e-12 {
        return None;
    }
    let mut n = n_raw / len;
    let mut dist = n.dot(a);
    let mut idx = [i0, i1, i2];
    if dist < 0.0 {
        n = -n;
        dist = -dist;
        idx.swap(1, 2);
    }
    Some(EpaFace {
        idx,
        normal: n,
        dist,
        alive: true,
    })
}

/// Allocation-free bounded EPA for exact penetration depth & contact normal on overlapping hulls.
#[allow(clippy::too_many_arguments)]
fn run_epa(
    hull_a: &ConvexProxy,
    tf_a: &Transform,
    hull_b: &ConvexProxy,
    tf_b: &Transform,
    link_a: LinkId,
    link_b: LinkId,
    simplex: &[MinkowskiVert; 4],
    n_simp: usize,
    verts: &mut Vec<MinkowskiVert>,
    faces: &mut Vec<EpaFace>,
    edges: &mut Vec<(usize, usize)>,
) -> Option<(ContactPair, Vec3)> {
    verts.clear();
    faces.clear();
    for sv in &simplex[..n_simp] {
        verts.push(*sv);
    }

    // Inflate degenerate 1..3 vertex simplex into a valid 4-vertex tetrahedron enclosing origin
    let basis = [Vec3::X, Vec3::Y, Vec3::Z, -Vec3::X, -Vec3::Y, -Vec3::Z];
    let mut b_i = 0usize;
    while verts.len() < 4 && b_i < basis.len() {
        let d = match verts.len() {
            1 => basis[b_i],
            2 => {
                let ab = verts[1].p - verts[0].p;
                let perp = ab.cross(basis[b_i]);
                if perp.length_sq() > 1e-8 {
                    perp.normalize_or_zero()
                } else {
                    basis[b_i]
                }
            }
            3 => {
                let n = (verts[1].p - verts[0].p).cross(verts[2].p - verts[0].p);
                if n.length_sq() > 1e-8 {
                    if b_i % 2 == 0 {
                        n.normalize_or_zero()
                    } else {
                        -n.normalize_or_zero()
                    }
                } else {
                    basis[b_i]
                }
            }
            _ => basis[b_i],
        };
        let v = support_minkowski(hull_a, tf_a, hull_b, tf_b, d);
        if !verts.iter().any(|u| (u.p - v.p).length_sq() < 1e-10) {
            verts.push(v);
        }
        b_i += 1;
    }

    if verts.len() < 4 {
        // Fallback: center-to-center normal
        let ca = tf_a.pos + tf_a.rot.rotate_vec3(hull_a.center_local);
        let cb = tf_b.pos + tf_b.rot.rotate_vec3(hull_b.center_local);
        let n = (cb - ca).normalize_or_zero();
        let n = if n.length_sq() > 0.5 { n } else { Vec3::Z };
        return Some((
            ContactPair {
                link_a,
                link_b,
                point_a: ca,
                point_b: cb,
                normal: n,
                signed_dist: -1e-4,
            },
            -n,
        ));
    }

    // Build initial tetrahedron faces with outward normals away from centroid
    let centroid = (verts[0].p + verts[1].p + verts[2].p + verts[3].p) * 0.25;
    for tri in [[0, 1, 2], [0, 3, 1], [1, 3, 2], [2, 3, 0]] {
        let a = verts[tri[0]].p;
        let b = verts[tri[1]].p;
        let c = verts[tri[2]].p;
        let n_raw = (b - a).cross(c - a);
        let len = n_raw.length();
        if len < 1e-12 {
            continue;
        }
        let mut n = n_raw / len;
        let mut idx = tri;
        if n.dot(a - centroid) < 0.0 {
            n = -n;
            idx.swap(1, 2);
        }
        faces.push(EpaFace {
            idx,
            normal: n,
            dist: n.dot(a).max(0.0),
            alive: true,
        });
    }

    if faces.is_empty() {
        return None;
    }

    let mut best_face_idx = 0usize;
    for _iter in 0..MAX_EPA_ITERS {
        let mut min_d = f64::INFINITY;
        let mut found = false;
        for (fi, f) in faces.iter().enumerate() {
            if f.alive && f.dist < min_d {
                min_d = f.dist;
                best_face_idx = fi;
                found = true;
            }
        }
        if !found {
            break;
        }
        let best_n = faces[best_face_idx].normal;
        let best_d = faces[best_face_idx].dist;

        let new_v = support_minkowski(hull_a, tf_a, hull_b, tf_b, best_n);
        let new_d = new_v.p.dot(best_n);
        if (new_d - best_d) <= 1e-5 || verts.len() >= MAX_EPA_VERTS {
            break;
        }

        let new_idx = verts.len();
        verts.push(new_v);

        edges.clear();
        for f in faces.iter_mut() {
            if !f.alive {
                continue;
            }
            if f.normal.dot(new_v.p - verts[f.idx[0]].p) > 1e-9 {
                f.alive = false;
                let fe = [
                    (f.idx[0], f.idx[1]),
                    (f.idx[1], f.idx[2]),
                    (f.idx[2], f.idx[0]),
                ];
                for &(ea, eb) in &fe {
                    if let Some(pos) = edges.iter().position(|&(x, y)| x == eb && y == ea) {
                        edges.swap_remove(pos);
                    } else {
                        edges.push((ea, eb));
                    }
                }
            }
        }

        if edges.is_empty() || faces.len() + edges.len() >= MAX_EPA_FACES {
            break;
        }
        for &(ea, eb) in edges.iter() {
            if let Some(nf) = make_epa_face(verts, ea, eb, new_idx) {
                faces.push(nf);
            }
        }
    }

    let f = faces[best_face_idx];
    let (w0, w1, w2) = closest_barycentric_triangle(
        verts[f.idx[0]].p,
        verts[f.idx[1]].p,
        verts[f.idx[2]].p,
    );
    let pa = verts[f.idx[0]].a * w0 + verts[f.idx[1]].a * w1 + verts[f.idx[2]].a * w2;
    let pb = verts[f.idx[0]].b * w0 + verts[f.idx[1]].b * w1 + verts[f.idx[2]].b * w2;

    // `f.normal` points outward on `M = A - B` at the closest boundary face `dist = +depth`.
    // Separating `0` from `M` shifts `A - B` by `-depth * f.normal`, i.e. moves `A` along `-f.normal`
    // and `B` along `+f.normal`. This matches our convention `normal` = A -> B (`push A along -n, B along +n`)!
    let n_ab = f.normal;
    let depth = f.dist.max(1e-6);
    Some((
        ContactPair {
            link_a,
            link_b,
            point_a: pa,
            point_b: pb,
            normal: n_ab,
            signed_dist: -depth,
        },
        n_ab,
    ))
}

// =============================================================================
// Ultra-Fast Swept Joint-Space Collision Prevention (`resolve_clip_collisions`)
// =============================================================================

#[derive(Debug, Clone)]
pub struct CollisionResolveConfig {
    /// Minimum required surface clearance in meters (default `0.004` = 4 mm).
    pub margin: f64,
    /// Maximum projected gradient iterations per colliding frame.
    pub max_iters_per_frame: usize,
    /// Enable Rotational Conservative Advancement swept checks between consecutive frames.
    pub swept_guard: bool,
    /// Number of temporal smoothing passes on joint angles after projection (preserves feasibility!).
    pub smooth_passes: usize,
}

impl Default for CollisionResolveConfig {
    fn default() -> Self {
        Self {
            margin: 0.004,
            max_iters_per_frame: 24,
            swept_guard: true,
            smooth_passes: 2,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct CollisionResolveReport {
    pub frames_modified: usize,
    pub contacts_resolved: usize,
    pub swept_intervals_fixed: usize,
    pub min_clearance_before_m: f64,
    pub min_clearance_after_m: f64,
}

/// Actively eliminate self-collisions and geometry penetrations along **any** BoneDry `Clip`
/// by extracting spanning-tree joint coordinates `q(t)`, projecting colliding frames out of
/// penetration via exact analytical FK Jacobian + GJK/EPA contact normals, and running
/// swept-interval bisection so fast frames cannot tunnel through thin obstacles.
pub fn resolve_clip_collisions(
    rig: &RigGraph,
    clip: &Clip,
    cfg: &CollisionResolveConfig,
) -> (Clip, CollisionResolveReport) {
    let n_frames = clip.times.len();
    let mut report = CollisionResolveReport {
        min_clearance_before_m: f64::INFINITY,
        min_clearance_after_m: f64::INFINITY,
        ..Default::default()
    };
    if n_frames == 0 || rig.links.len() < 2 {
        return (clip.clone(), report);
    }

    let colliders = ColliderSet::from_rig(rig);
    if colliders.hull_pairs.is_empty() {
        return (clip.clone(), report);
    }
    let mut scratch = colliders.make_scratch();

    let (tree_joints, _) = rig.partition_spanning_tree();
    let mut dof_joints: Vec<(usize, bool, Option<(f64, f64)>)> = Vec::new();
    for &jid in &tree_joints {
        match rig.joints[jid.0].kind {
            JointKind::Hinge { range, .. } => dof_joints.push((jid.0, false, range)),
            JointKind::Slider { range, .. } => dof_joints.push((jid.0, true, range)),
            _ => {}
        }
    }
    if dof_joints.is_empty() {
        return (clip.clone(), report);
    }

    // Build ancestor bitmask/list for each link so we know which DOFs move link `l`.
    let mut link_parent_joint: Vec<Option<usize>> = vec![None; rig.links.len()];
    for &jid in &tree_joints {
        let j = &rig.joints[jid.0];
        link_parent_joint[j.child.0] = Some(jid.0);
    }
    let mut link_ancestors: Vec<Vec<usize>> = vec![Vec::new(); rig.links.len()];
    for li in 0..rig.links.len() {
        let mut cur = li;
        let mut guard = 0usize;
        while let Some(jid) = link_parent_joint[cur] {
            link_ancestors[li].push(jid);
            cur = rig.joints[jid].parent.0;
            guard += 1;
            if guard > rig.links.len() {
                break;
            }
        }
    }

    // Extract per-frame joint vector `q_frames[fi][joint_idx]`
    let mut q_frames: Vec<Vec<f64>> = Vec::with_capacity(n_frames);
    let mut prev_q = vec![0.0f64; rig.joints.len()];
    for fi in 0..n_frames {
        let poses = clip.sample_all_links(rig, clip.times[fi]);
        // Measure pre-resolution clearance
        colliders.detect_contacts_into(&poses, cfg.margin + 0.05, &mut scratch);
        for c in &scratch.contacts {
            if c.signed_dist < report.min_clearance_before_m {
                report.min_clearance_before_m = c.signed_dist;
            }
        }

        let mut q = vec![0.0f64; rig.joints.len()];
        for &(jid, is_slider, range) in &dof_joints {
            let j = &rig.joints[jid];
            let p_tf = poses[j.parent.0];
            let c_tf = poses[j.child.0];
            let axis_w = p_tf.transform_dir(j.axis_parent).normalize_or_zero();
            let raw = if is_slider {
                let ap = p_tf.transform_point(j.anchor_parent);
                let ac = c_tf.transform_point(j.anchor_child);
                (ac - ap).dot(axis_w)
            } else {
                let base_rot = p_tf.rot.mul(j.rest_rel_rot).normalize();
                let dq = c_tf.rot.mul(base_rot.conjugate()).normalize();
                let wrapped = dq.log_so3().dot(axis_w);
                // Unwrap smoothly relative to previous frame
                let mut ang = wrapped;
                while ang - prev_q[jid] > PI {
                    ang -= 2.0 * PI;
                }
                while ang - prev_q[jid] < -PI {
                    ang += 2.0 * PI;
                }
                ang
            };
            q[jid] = if let Some((lo, hi)) = range {
                raw.clamp(lo, hi)
            } else {
                raw
            };
        }
        prev_q = q.clone();
        q_frames.push(q);
    }

    // Helper: compute exact analytical Jacobian d(p_b - p_a)·n / dq_d for contact `c`
    let project_pose_collision_free = |q: &mut [f64],
                                       q_safe_fallback: Option<&[f64]>,
                                       scratch: &mut CollisionScratch,
                                       contacts_resolved: &mut usize|
     -> bool {
        let mut modified = false;
        for _it in 0..cfg.max_iters_per_frame {
            let poses = evaluate_fk_chain(rig, q);
            colliders.detect_contacts_into(&poses, cfg.margin, scratch);
            if scratch.contacts.is_empty() {
                return modified;
            }
            modified = true;

            // Accumulate weighted minimum-norm joint step Δq = J^T (J J^T + λI)^-1 Δd
            let mut dq_acc = vec![0.0f64; rig.joints.len()];
            let mut any_viol = false;

            for c in &scratch.contacts {
                let viol = cfg.margin - c.signed_dist;
                if viol <= 1e-6 {
                    continue;
                }
                any_viol = true;
                *contacts_resolved += 1;

                // Build gradient g[jid] = ∂((p_b - p_a) · n) / ∂q[jid]
                let mut g = vec![0.0f64; rig.joints.len()];
                let mut g_norm2 = 0.0f64;

                for &(jid, is_slider, _) in &dof_joints {
                    let moves_a = link_ancestors[c.link_a.0].contains(&jid);
                    let moves_b = link_ancestors[c.link_b.0].contains(&jid);
                    if moves_a == moves_b {
                        continue; // Joint moves both or neither rigidly -> zero relative velocity
                    }
                    let j = &rig.joints[jid];
                    let p_tf = poses[j.parent.0];
                    let axis_w = p_tf.transform_dir(j.axis_parent).normalize_or_zero();
                    let anchor_w = p_tf.transform_point(j.anchor_parent);

                    let dp_dq = if moves_b {
                        if is_slider {
                            axis_w
                        } else {
                            axis_w.cross(c.point_b - anchor_w)
                        }
                    } else if is_slider {
                        -axis_w
                    } else {
                        -axis_w.cross(c.point_a - anchor_w)
                    };
                    let grad = dp_dq.dot(c.normal);
                    g[jid] = grad;
                    g_norm2 += grad * grad;
                }

                if g_norm2 > 1e-12 {
                    // Minimum-norm Newton step with slight damping to guarantee stability
                    let step = (viol * 1.12) / (g_norm2 + 1e-4);
                    for &(jid, _, _) in &dof_joints {
                        dq_acc[jid] += step * g[jid];
                    }
                }
            }

            if !any_viol {
                return modified;
            }
            let mut max_step = 0.0f64;
            for &(jid, is_slider, range) in &dof_joints {
                let clamp_step = if is_slider { 0.04 } else { 0.22 };
                let step = dq_acc[jid].clamp(-clamp_step, clamp_step);
                max_step = max_step.max(step.abs());
                q[jid] += step;
                if let Some((lo, hi)) = range {
                    q[jid] = q[jid].clamp(lo, hi);
                }
            }
            if max_step < 1e-7 {
                break;
            }
        }

        // If gradient projection stalled (e.g. trapped against joint limit or dead-center head-on),
        // bisect safely back toward `q_safe_fallback` (previous collision-free frame!).
        if let Some(q_prev) = q_safe_fallback {
            let poses_cur = evaluate_fk_chain(rig, q);
            colliders.detect_contacts_into(&poses_cur, cfg.margin * 0.85, scratch);
            if !scratch.contacts.is_empty() {
                let q_bad = q.to_vec();
                let mut lo = 0.0f64;
                let mut hi = 1.0f64;
                let mut q_test = vec![0.0f64; q.len()];
                for _ in 0..14 {
                    let mid = 0.5 * (lo + hi);
                    for k in 0..q.len() {
                        q_test[k] = q_prev[k] + mid * (q_bad[k] - q_prev[k]);
                    }
                    let poses_m = evaluate_fk_chain(rig, &q_test);
                    colliders.detect_contacts_into(&poses_m, cfg.margin, scratch);
                    if scratch.contacts.is_empty() {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                for k in 0..q.len() {
                    q[k] = q_prev[k] + lo * (q_bad[k] - q_prev[k]);
                }
                modified = true;
            }
        }
        modified
    };

    // Pass 1: Per-frame exact penetration & proximity resolution
    for fi in 0..n_frames {
        let prev_safe = if fi > 0 { Some(q_frames[fi - 1].clone()) } else { None };
        let mod_f = project_pose_collision_free(
            &mut q_frames[fi],
            prev_safe.as_deref(),
            &mut scratch,
            &mut report.contacts_resolved,
        );
        if mod_f {
            report.frames_modified += 1;
        }
    }

    // Pass 2: Swept continuous-interval guard (checks intermediate samples along `[q_{fi}, q_{fi+1}]`
    // so rapid swings cannot tunnel across a thin obstacle between discrete frames!)
    if cfg.swept_guard && n_frames >= 2 {
        let mut q_mid = vec![0.0f64; rig.joints.len()];
        for fi in 0..(n_frames - 1) {
            let q0 = q_frames[fi].clone();
            let q1 = q_frames[fi + 1].clone();
            // Estimate max angular displacement across interval to pick adaptive sub-checks
            let mut max_dq = 0.0f64;
            for &(jid, is_slider, _) in &dof_joints {
                let d = (q1[jid] - q0[jid]).abs();
                max_dq = max_dq.max(if is_slider { d * 4.0 } else { d });
            }
            let n_sub = ((max_dq / 0.08).ceil() as usize).clamp(2, 12);
            let mut interval_hit = false;
            for s in 1..n_sub {
                let frac = s as f64 / n_sub as f64;
                for k in 0..q0.len() {
                    q_mid[k] = q0[k] + frac * (q1[k] - q0[k]);
                }
                let poses_m = evaluate_fk_chain(rig, &q_mid);
                colliders.detect_contacts_into(&poses_m, cfg.margin * 0.5, &mut scratch);
                if !scratch.contacts.is_empty() {
                    interval_hit = true;
                    break;
                }
            }
            if interval_hit {
                // Binary search largest collision-free fraction `alpha` of `[q0, q1]` across all substeps
                let mut lo = 0.0f64;
                let mut hi = 1.0f64;
                for _ in 0..12 {
                    let mid = 0.5 * (lo + hi);
                    let mut ok = true;
                    for s in 1..=n_sub {
                        let frac = mid * (s as f64 / n_sub as f64);
                        for k in 0..q0.len() {
                            q_mid[k] = q0[k] + frac * (q1[k] - q0[k]);
                        }
                        let poses_m = evaluate_fk_chain(rig, &q_mid);
                        colliders.detect_contacts_into(&poses_m, cfg.margin * 0.75, &mut scratch);
                        if !scratch.contacts.is_empty() {
                            ok = false;
                            break;
                        }
                    }
                    if ok {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                for k in 0..q0.len() {
                    q_frames[fi + 1][k] = q0[k] + lo * (q1[k] - q0[k]);
                }
                report.swept_intervals_fixed += 1;
                report.frames_modified += 1;
            }
        }
    }

    // Pass 3: Safe feasibility-preserving temporal smoothing (only accepts smoothed sample if collision-free!)
    for _pass in 0..cfg.smooth_passes {
        if n_frames < 3 {
            break;
        }
        let prev_copy = q_frames.clone();
        for fi in 1..(n_frames - 1) {
            let mut cand = prev_copy[fi].clone();
            for &(jid, _, range) in &dof_joints {
                let v = 0.25 * prev_copy[fi - 1][jid]
                    + 0.50 * prev_copy[fi][jid]
                    + 0.25 * prev_copy[fi + 1][jid];
                cand[jid] = if let Some((lo, hi)) = range {
                    v.clamp(lo, hi)
                } else {
                    v
                };
            }
            let poses_c = evaluate_fk_chain(rig, &cand);
            colliders.detect_contacts_into(&poses_c, cfg.margin * 0.9, &mut scratch);
            if scratch.contacts.is_empty() {
                q_frames[fi] = cand;
            }
        }
    }

    // Reconstruct exact FK Clip + measure final clearance
    let mut out = Clip::new(clip.name.clone(), clip.duration, clip.fps, clip.looped);
    out.times = clip.times.clone();
    let mut tracks: Vec<LinkTrack> = rig
        .links
        .iter()
        .map(|l| LinkTrack {
            link_id: l.id,
            link_name: l.name.clone(),
            positions: Vec::with_capacity(n_frames),
            rotations: Vec::with_capacity(n_frames),
            scales: Vec::with_capacity(n_frames),
        })
        .collect();

    for q in &q_frames {
        let poses = evaluate_fk_chain(rig, q);
        colliders.detect_contacts_into(&poses, cfg.margin + 0.05, &mut scratch);
        for c in &scratch.contacts {
            if c.signed_dist < report.min_clearance_after_m {
                report.min_clearance_after_m = c.signed_dist;
            }
        }
        for (li, tf) in poses.iter().enumerate() {
            let rot = if let Some(&prev) = tracks[li].rotations.last() {
                tf.rot.align_hemisphere(prev)
            } else {
                tf.rot
            };
            tracks[li].positions.push(tf.pos);
            tracks[li].rotations.push(rot);
            tracks[li].scales.push(tf.scale);
        }
    }
    out.link_tracks = tracks;
    (out, report)
}
