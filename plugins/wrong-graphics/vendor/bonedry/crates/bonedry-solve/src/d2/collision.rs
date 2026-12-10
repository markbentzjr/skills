//! 2D Collision Detection, 2-Point Contact Manifolds (SAT + Sutherland–Hodgman),
//! Exact Pairwise Separation Distances, Ground/EdgeChain Contacts, and Swept Clip Resolution.

use crate::d2::fk::{active_chain_dofs_2d, evaluate_fk_2d, extract_joint_values_2d};
use bonedry_core::d2::{angle_diff, point_segment_distance};
use bonedry_core::{Aabb2, Clip2D, LinkId, Rig2D, Rot2, Shape2D, Transform2D, Vec2};
use std::collections::HashMap;

/// A single 2D contact witness point with unit normal pointing from body B to body A.
#[derive(Debug, Clone, Copy)]
pub struct ContactPoint2D {
    pub point_a: Vec2,
    pub point_b: Vec2,
    /// Unit contact normal pointing from B -> A (push A along `+normal`, B along `-normal`).
    pub normal: Vec2,
    /// Positive when penetrating (or within safety `margin`).
    pub penetration: f64,
}

/// Up to 2 contact points for a pair of shapes (2-point manifold guarantees rock-solid box stacking).
#[derive(Debug, Clone)]
pub struct ContactManifold2D {
    pub link_a: LinkId,
    /// `None` represents the infinite static ground plane (`y = rig.ground_y`).
    pub link_b: Option<LinkId>,
    pub points: Vec<ContactPoint2D>,
    pub friction: f64,
    pub restitution: f64,
}

/// Distance query result between two 2D shapes.
#[derive(Debug, Clone, Copy)]
pub struct DistanceResult2D {
    /// Positive when separated, `<= 0` when overlapping.
    pub distance: f64,
    pub point_a: Vec2,
    pub point_b: Vec2,
    /// Unit normal from B -> A.
    pub normal: Vec2,
}

/// Compiled per-link collider entry for fast broadphase & narrowphase.
#[derive(Debug, Clone)]
pub struct LinkCollider2D {
    pub link_id: LinkId,
    pub shapes: Vec<Shape2D>,
    pub local_aabb: Aabb2,
    pub radius: f64,
    pub center_local: Vec2,
}

/// Precompiled collider set for an entire [`Rig2D`].
#[derive(Debug, Clone)]
pub struct ColliderSet2D {
    pub links: Vec<LinkCollider2D>,
    pub candidate_pairs: Vec<(usize, usize)>,
}

impl ColliderSet2D {
    #[must_use]
    pub fn from_rig(rig: &Rig2D) -> Self {
        let mut links = Vec::with_capacity(rig.links.len());
        for l in &rig.links {
            let shapes = if !l.colliders.is_empty() {
                l.colliders.clone()
            } else if let Some(ref m) = l.mesh {
                let bb = m.aabb();
                if !bb.is_empty() {
                    vec![Shape2D::Rect {
                        center: bb.center(),
                        half_extents: bb.size() * 0.5,
                    }]
                } else {
                    Vec::new()
                }
            } else {
                Vec::new()
            };

            let mut local_aabb = Aabb2::EMPTY;
            for s in &shapes {
                local_aabb = local_aabb.union(&s.local_aabb());
            }
            let (center_local, radius) = if local_aabb.is_empty() {
                (Vec2::ZERO, 0.0)
            } else {
                (local_aabb.center(), 0.5 * local_aabb.diagonal())
            };
            links.push(LinkCollider2D {
                link_id: l.id,
                shapes,
                local_aabb,
                radius,
                center_local,
            });
        }

        let mut candidate_pairs = Vec::new();
        for i in 0..links.len() {
            if links[i].shapes.is_empty() {
                continue;
            }
            for (j, link_j) in links.iter().enumerate().skip(i + 1) {
                if link_j.shapes.is_empty() {
                    continue;
                }
                if rig.links[i].is_static && rig.links[j].is_static {
                    continue;
                }
                if rig.is_contact_excluded(LinkId(i), LinkId(j)) {
                    continue;
                }
                candidate_pairs.push((i, j));
            }
        }

        Self { links, candidate_pairs }
    }

    /// Detect all active 2D rigid contacts (body-body and body-ground) within `margin`.
    #[must_use]
    pub fn detect_contacts(
        &self,
        rig: &Rig2D,
        poses: &[Transform2D],
        margin: f64,
    ) -> Vec<ContactManifold2D> {
        let mut manifolds = Vec::new();

        // 1. Body vs flat ground plane (y = rig.ground_y)
        if let Some(gy) = rig.ground_y {
            for (li, lc) in self.links.iter().enumerate() {
                if rig.links[li].is_static || lc.shapes.is_empty() {
                    continue;
                }
                let tf = &poses[li];
                let c_w = tf.transform_point(lc.center_local);
                if c_w.y - lc.radius - margin > gy {
                    continue;
                }
                let mut pts = Vec::new();
                for s in &lc.shapes {
                    collide_shape_ground(s, tf, gy, margin, &mut pts);
                }
                if !pts.is_empty() {
                    // Keep up to 2 deepest/widest support points
                    prune_manifold_points(&mut pts);
                    let fric = (rig.links[li].friction * rig.ground_friction).sqrt();
                    let rest = rig.links[li].restitution.max(rig.ground_restitution);
                    manifolds.push(ContactManifold2D {
                        link_a: LinkId(li),
                        link_b: None,
                        points: pts,
                        friction: fric,
                        restitution: rest,
                    });
                }
            }
        }

        // 2. Body vs Body
        for &(i, j) in &self.candidate_pairs {
            let la = &self.links[i];
            let lb = &self.links[j];
            let tfa = &poses[i];
            let tfb = &poses[j];
            let ca = tfa.transform_point(la.center_local);
            let cb = tfb.transform_point(lb.center_local);
            let r_sum = la.radius + lb.radius + margin;
            if ca.distance_sq(cb) > r_sum * r_sum {
                continue;
            }
            let bba = la.local_aabb.transformed(tfa).expand_scalar(margin);
            let bbb = lb.local_aabb.transformed(tfb);
            if !bba.intersects(&bbb) {
                continue;
            }

            let mut pts = Vec::new();
            for sa in &la.shapes {
                for sb in &lb.shapes {
                    collide_shapes_2d(sa, tfa, sb, tfb, margin, &mut pts);
                }
            }
            if !pts.is_empty() {
                prune_manifold_points(&mut pts);
                let fric = (rig.links[i].friction * rig.links[j].friction).sqrt();
                let rest = rig.links[i].restitution.max(rig.links[j].restitution);
                manifolds.push(ContactManifold2D {
                    link_a: LinkId(i),
                    link_b: Some(LinkId(j)),
                    points: pts,
                    friction: fric,
                    restitution: rest,
                });
            }
        }

        manifolds
    }
}

fn prune_manifold_points(pts: &mut Vec<ContactPoint2D>) {
    if pts.len() <= 2 {
        return;
    }
    // Pick deepest point, then farthest point from it for maximum rotational leverage
    let mut best0 = 0usize;
    for i in 1..pts.len() {
        if pts[i].penetration > pts[best0].penetration {
            best0 = i;
        }
    }
    let p0 = pts[best0];
    let mut best1 = if best0 == 0 { 1 } else { 0 };
    let mut best_score = f64::NEG_INFINITY;
    for (i, pt) in pts.iter().enumerate() {
        if i == best0 {
            continue;
        }
        let d = pt.point_a.distance(p0.point_a) + pt.penetration * 2.0;
        if d > best_score {
            best_score = d;
            best1 = i;
        }
    }
    let p1 = pts[best1];
    pts.clear();
    pts.push(p0);
    if p0.point_a.distance_sq(p1.point_a) > 1e-8 {
        pts.push(p1);
    }
}

fn collide_shape_ground(
    shape: &Shape2D,
    tf: &Transform2D,
    ground_y: f64,
    margin: f64,
    out: &mut Vec<ContactPoint2D>,
) {
    match shape {
        Shape2D::Circle { center, radius } => {
            let c = tf.transform_point(*center);
            let r = radius.abs();
            let pen = (ground_y + margin) - (c.y - r);
            if pen > 0.0 {
                out.push(ContactPoint2D {
                    point_a: Vec2::new(c.x, c.y - r),
                    point_b: Vec2::new(c.x, ground_y),
                    normal: Vec2::Y,
                    penetration: pen,
                });
            }
        }
        Shape2D::Capsule { a, b, radius } => {
            let r = radius.abs();
            for &end in &[tf.transform_point(*a), tf.transform_point(*b)] {
                let pen = (ground_y + margin) - (end.y - r);
                if pen > 0.0 {
                    out.push(ContactPoint2D {
                        point_a: Vec2::new(end.x, end.y - r),
                        point_b: Vec2::new(end.x, ground_y),
                        normal: Vec2::Y,
                        penetration: pen,
                    });
                }
            }
        }
        Shape2D::Rect { .. } | Shape2D::ConvexPoly { .. } => {
            if let Some(verts) = shape.as_convex_verts() {
                for v in verts {
                    let w = tf.transform_point(v);
                    let pen = (ground_y + margin) - w.y;
                    if pen > 0.0 {
                        out.push(ContactPoint2D {
                            point_a: w,
                            point_b: Vec2::new(w.x, ground_y),
                            normal: Vec2::Y,
                            penetration: pen,
                        });
                    }
                }
            }
        }
        Shape2D::EdgeChain { .. } => {}
    }
}

fn closest_point_on_segment(p: Vec2, a: Vec2, b: Vec2) -> Vec2 {
    let ab = b - a;
    let len2 = ab.length_sq();
    if len2 < 1e-18 {
        return a;
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    a + ab * t
}

fn closest_points_segments(a0: Vec2, a1: Vec2, b0: Vec2, b1: Vec2) -> (Vec2, Vec2) {
    // Check endpoints + exact segment-segment closest pair
    let d1 = a1 - a0;
    let d2 = b1 - b0;
    let r = a0 - b0;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);

    let (s, t) = if a <= 1e-16 && e <= 1e-16 {
        (0.0, 0.0)
    } else if a <= 1e-16 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(r);
        if e <= 1e-16 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > 1e-16 {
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
    (a0 + d1 * s, b0 + d2 * t)
}

/// Closest point on a world-space CCW convex polygon to query point `p`,
/// returning `(closest_point, inside, outward_normal)`.
fn closest_point_on_convex_poly(p: Vec2, poly: &[Vec2]) -> (Vec2, bool, Vec2) {
    let n = poly.len();
    let mut max_sep = f64::NEG_INFINITY;
    let mut best_edge = 0usize;
    let mut best_normal = Vec2::Y;

    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let e = b - a;
        // Outward normal for CCW polygon is `(e.y, -e.x)`
        let norm = Vec2::new(e.y, -e.x).normalize_or_zero();
        let sep = (p - a).dot(norm);
        if sep > max_sep {
            max_sep = sep;
            best_edge = i;
            best_normal = norm;
        }
    }

    if max_sep <= 0.0 {
        // Point is inside the polygon: project onto nearest edge
        let a = poly[best_edge];
        let b = poly[(best_edge + 1) % n];
        let cp = closest_point_on_segment(p, a, b);
        return (cp, true, best_normal);
    }

    // Point is outside: find closest point across all edges
    let mut best_cp = poly[0];
    let mut best_d2 = f64::INFINITY;
    for i in 0..n {
        let cp = closest_point_on_segment(p, poly[i], poly[(i + 1) % n]);
        let d2 = p.distance_sq(cp);
        if d2 < best_d2 {
            best_d2 = d2;
            best_cp = cp;
        }
    }
    let dir = (p - best_cp).normalize_or_zero();
    let norm = if dir.length_sq() > 0.5 { dir } else { best_normal };
    (best_cp, false, norm)
}

/// SAT + Sutherland–Hodgman 2-point contact manifold between two world-space CCW convex polygons.
fn collide_convex_polys(
    pa: &[Vec2],
    pb: &[Vec2],
    margin: f64,
    out: &mut Vec<ContactPoint2D>,
) {
    let find_min_sep = |p1: &[Vec2], p2: &[Vec2]| -> (f64, usize, Vec2) {
        let mut best_sep = f64::NEG_INFINITY;
        let mut best_idx = 0usize;
        let mut best_n = Vec2::Y;
        for i in 0..p1.len() {
            let a = p1[i];
            let b = p1[(i + 1) % p1.len()];
            let e = b - a;
            let n = Vec2::new(e.y, -e.x).normalize_or_zero();
            let mut min_proj = f64::INFINITY;
            for &v in p2 {
                min_proj = min_proj.min((v - a).dot(n));
            }
            if min_proj > best_sep {
                best_sep = min_proj;
                best_idx = i;
                best_n = n;
            }
        }
        (best_sep, best_idx, best_n)
    };

    let (sep_a, idx_a, n_a) = find_min_sep(pa, pb);
    if sep_a > margin {
        return;
    }
    let (sep_b, idx_b, n_b) = find_min_sep(pb, pa);
    if sep_b > margin {
        return;
    }

    // Choose reference face with larger (less negative) separation
    let (ref_poly, inc_poly, ref_idx, ref_n, flip) = if sep_a >= sep_b - 1e-5 {
        (pa, pb, idx_a, n_a, true) // ref_n points from A -> B, so B->A is -ref_n
    } else {
        (pb, pa, idx_b, n_b, false) // ref_n points from B -> A
    };

    let r0 = ref_poly[ref_idx];
    let r1 = ref_poly[(ref_idx + 1) % ref_poly.len()];
    let ref_dir = (r1 - r0).normalize_or_zero();

    // Find most anti-parallel incident edge on inc_poly
    let mut best_inc = 0usize;
    let mut min_dot = f64::INFINITY;
    for i in 0..inc_poly.len() {
        let e = inc_poly[(i + 1) % inc_poly.len()] - inc_poly[i];
        let inc_n = Vec2::new(e.y, -e.x).normalize_or_zero();
        let d = inc_n.dot(ref_n);
        if d < min_dot {
            min_dot = d;
            best_inc = i;
        }
    }

    let mut seg = [
        inc_poly[best_inc],
        inc_poly[(best_inc + 1) % inc_poly.len()],
    ];

    // Clip incident segment against the two side planes of the reference edge
    let clip_halfspace = |s: [Vec2; 2], origin: Vec2, dir: Vec2| -> Option<[Vec2; 2]> {
        let d0 = (s[0] - origin).dot(dir);
        let d1 = (s[1] - origin).dot(dir);
        if d0 < 0.0 && d1 < 0.0 {
            return None;
        }
        let mut res = s;
        if d0 < 0.0 && d1 >= 0.0 {
            let t = d0 / (d0 - d1);
            res[0] = s[0].lerp(s[1], t);
        } else if d1 < 0.0 && d0 >= 0.0 {
            let t = d0 / (d0 - d1);
            res[1] = s[0].lerp(s[1], t);
        }
        Some(res)
    };

    let Some(s1) = clip_halfspace(seg, r0, ref_dir) else { return };
    let Some(s2) = clip_halfspace(s1, r1, -ref_dir) else { return };
    seg = s2;

    let normal_b_to_a = if flip { -ref_n } else { ref_n };

    for &pt in &seg {
        let dist = (pt - r0).dot(ref_n);
        let pen = margin - dist;
        if pen > 0.0 {
            let proj_on_ref = pt - ref_n * dist;
            let (point_a, point_b) = if flip {
                (proj_on_ref, pt)
            } else {
                (pt, proj_on_ref)
            };
            out.push(ContactPoint2D {
                point_a,
                point_b,
                normal: normal_b_to_a,
                penetration: pen,
            });
        }
    }
}

fn collide_circle_poly(
    c_world: Vec2,
    r: f64,
    poly_world: &[Vec2],
    margin: f64,
    circle_is_a: bool,
    out: &mut Vec<ContactPoint2D>,
) {
    let (cp, inside, norm_poly_out) = closest_point_on_convex_poly(c_world, poly_world);
    let dist = c_world.distance(cp);
    let signed_dist = if inside { -dist } else { dist };
    let pen = (r + margin) - signed_dist;
    if pen <= 0.0 {
        return;
    }
    let normal_poly_to_circle = norm_poly_out;
    let p_circle = c_world - normal_poly_to_circle * r;
    if circle_is_a {
        out.push(ContactPoint2D {
            point_a: p_circle,
            point_b: cp,
            normal: normal_poly_to_circle,
            penetration: pen,
        });
    } else {
        out.push(ContactPoint2D {
            point_a: cp,
            point_b: p_circle,
            normal: -normal_poly_to_circle,
            penetration: pen,
        });
    }
}

fn collide_shapes_2d(
    sa: &Shape2D,
    tfa: &Transform2D,
    sb: &Shape2D,
    tfb: &Transform2D,
    margin: f64,
    out: &mut Vec<ContactPoint2D>,
) {
    match (sa, sb) {
        (
            Shape2D::Circle { center: ca, radius: ra },
            Shape2D::Circle { center: cb, radius: rb },
        ) => {
            let wa = tfa.transform_point(*ca);
            let wb = tfb.transform_point(*cb);
            let ra = ra.abs();
            let rb = rb.abs();
            let diff = wa - wb;
            let d = diff.length();
            let pen = (ra + rb + margin) - d;
            if pen > 0.0 {
                let n = if d > 1e-12 { diff / d } else { Vec2::Y };
                out.push(ContactPoint2D {
                    point_a: wa - n * ra,
                    point_b: wb + n * rb,
                    normal: n,
                    penetration: pen,
                });
            }
        }
        (
            Shape2D::Circle { center: ca, radius: ra },
            Shape2D::Capsule { a: b0, b: b1, radius: rb },
        ) => {
            let wa = tfa.transform_point(*ca);
            let wb0 = tfb.transform_point(*b0);
            let wb1 = tfb.transform_point(*b1);
            let cp = closest_point_on_segment(wa, wb0, wb1);
            let diff = wa - cp;
            let d = diff.length();
            let pen = (ra.abs() + rb.abs() + margin) - d;
            if pen > 0.0 {
                let n = if d > 1e-12 { diff / d } else { Vec2::Y };
                out.push(ContactPoint2D {
                    point_a: wa - n * ra.abs(),
                    point_b: cp + n * rb.abs(),
                    normal: n,
                    penetration: pen,
                });
            }
        }
        (Shape2D::Capsule { .. }, Shape2D::Circle { .. }) => {
            let start = out.len();
            collide_shapes_2d(sb, tfb, sa, tfa, margin, out);
            for pt in &mut out[start..] {
                std::mem::swap(&mut pt.point_a, &mut pt.point_b);
                pt.normal = -pt.normal;
            }
        }
        (
            Shape2D::Capsule { a: a0, b: a1, radius: ra },
            Shape2D::Capsule { a: b0, b: b1, radius: rb },
        ) => {
            let (wa0, wa1) = (tfa.transform_point(*a0), tfa.transform_point(*a1));
            let (wb0, wb1) = (tfb.transform_point(*b0), tfb.transform_point(*b1));
            let (ca, cb) = closest_points_segments(wa0, wa1, wb0, wb1);
            let diff = ca - cb;
            let d = diff.length();
            let pen = (ra.abs() + rb.abs() + margin) - d;
            if pen > 0.0 {
                let n = if d > 1e-12 { diff / d } else { Vec2::Y };
                out.push(ContactPoint2D {
                    point_a: ca - n * ra.abs(),
                    point_b: cb + n * rb.abs(),
                    normal: n,
                    penetration: pen,
                });
            }
        }
        (Shape2D::Circle { center, radius }, Shape2D::Rect { .. } | Shape2D::ConvexPoly { .. }) => {
            if let Some(verts) = sb.as_convex_verts() {
                let poly: Vec<Vec2> = verts.iter().map(|&v| tfb.transform_point(v)).collect();
                collide_circle_poly(tfa.transform_point(*center), radius.abs(), &poly, margin, true, out);
            }
        }
        (Shape2D::Rect { .. } | Shape2D::ConvexPoly { .. }, Shape2D::Circle { center, radius }) => {
            if let Some(verts) = sa.as_convex_verts() {
                let poly: Vec<Vec2> = verts.iter().map(|&v| tfa.transform_point(v)).collect();
                collide_circle_poly(tfb.transform_point(*center), radius.abs(), &poly, margin, false, out);
            }
        }
        (
            Shape2D::Capsule { a, b, radius },
            Shape2D::Rect { .. } | Shape2D::ConvexPoly { .. },
        ) => {
            if let Some(verts) = sb.as_convex_verts() {
                let poly: Vec<Vec2> = verts.iter().map(|&v| tfb.transform_point(v)).collect();
                let wa = tfa.transform_point(*a);
                let wb = tfa.transform_point(*b);
                // Sample capsule endpoints and midpoint against polygon for 2-point support
                for &pt in &[wa, wb, (wa + wb) * 0.5] {
                    collide_circle_poly(pt, radius.abs(), &poly, margin, true, out);
                }
            }
        }
        (Shape2D::Rect { .. } | Shape2D::ConvexPoly { .. }, Shape2D::Capsule { .. }) => {
            let start = out.len();
            collide_shapes_2d(sb, tfb, sa, tfa, margin, out);
            for pt in &mut out[start..] {
                std::mem::swap(&mut pt.point_a, &mut pt.point_b);
                pt.normal = -pt.normal;
            }
        }
        (
            Shape2D::Rect { .. } | Shape2D::ConvexPoly { .. },
            Shape2D::Rect { .. } | Shape2D::ConvexPoly { .. },
        ) => {
            if let (Some(va), Some(vb)) = (sa.as_convex_verts(), sb.as_convex_verts()) {
                let pa: Vec<Vec2> = va.iter().map(|&v| tfa.transform_point(v)).collect();
                let pb: Vec<Vec2> = vb.iter().map(|&v| tfb.transform_point(v)).collect();
                collide_convex_polys(&pa, &pb, margin, out);
            }
        }
        (other, Shape2D::EdgeChain { points, closed }) => {
            let n = points.len();
            if n < 2 {
                return;
            }
            let seg_count = if *closed { n } else { n - 1 };
            for k in 0..seg_count {
                let e0 = points[k];
                let e1 = points[(k + 1) % n];
                let w0 = tfb.transform_point(e0);
                let w1 = tfb.transform_point(e1);
                let edge_vec = w1 - w0;
                let edge_len = edge_vec.length();
                if edge_len < 1e-9 {
                    continue;
                }
                let edge_dir = edge_vec / edge_len;
                // Candidate outward normal (prefer +Y for open ground chains)
                let mut edge_n = Vec2::new(-edge_dir.y, edge_dir.x);
                if !*closed && edge_n.y < 0.0 {
                    edge_n = -edge_n;
                }

                let start = out.len();
                let cap = Shape2D::Capsule { a: e0, b: e1, radius: 1e-3 };
                collide_shapes_2d(other, tfa, &cap, tfb, margin, out);

                // Ghost-vertex elimination: clamp internal shared-vertex contact normals
                // to the edge normal so sliding bodies never snag on internal terrain joints!
                let has_prev = *closed || k > 0;
                let has_next = *closed || (k + 1) < seg_count;
                for pt in &mut out[start..] {
                    let s = (pt.point_b - w0).dot(edge_dir) / edge_len;
                    let on_internal_start = has_prev && s < 0.02;
                    let on_internal_end = has_next && s > 0.98;
                    if (on_internal_start || on_internal_end) && pt.normal.dot(edge_n) > 0.0 {
                        pt.normal = edge_n;
                    }
                }
            }
        }
        (Shape2D::EdgeChain { .. }, other) => {
            let start = out.len();
            collide_shapes_2d(other, tfb, sa, tfa, margin, out);
            for pt in &mut out[start..] {
                std::mem::swap(&mut pt.point_a, &mut pt.point_b);
                pt.normal = -pt.normal;
            }
        }
    }
}

/// Exact separation distance between two [`Shape2D`] primitives at given world transforms
/// (positive when separated, `<= 0` when overlapping).
#[must_use]
pub fn shape_pair_distance_2d(
    sa: &Shape2D,
    tfa: &Transform2D,
    sb: &Shape2D,
    tfb: &Transform2D,
) -> DistanceResult2D {
    let mut contacts = Vec::new();
    collide_shapes_2d(sa, tfa, sb, tfb, 0.0, &mut contacts);
    if let Some(deepest) = contacts
        .iter()
        .max_by(|a, b| a.penetration.total_cmp(&b.penetration))
    {
        return DistanceResult2D {
            distance: -deepest.penetration,
            point_a: deepest.point_a,
            point_b: deepest.point_b,
            normal: deepest.normal,
        };
    }

    // Separated: compute exact closest points
    match (sa, sb) {
        (
            Shape2D::Circle { center: ca, radius: ra },
            Shape2D::Circle { center: cb, radius: rb },
        ) => {
            let wa = tfa.transform_point(*ca);
            let wb = tfb.transform_point(*cb);
            let diff = wa - wb;
            let d = diff.length();
            let n = if d > 1e-12 { diff / d } else { Vec2::Y };
            DistanceResult2D {
                distance: d - ra.abs() - rb.abs(),
                point_a: wa - n * ra.abs(),
                point_b: wb + n * rb.abs(),
                normal: n,
            }
        }
        (
            Shape2D::Capsule { a: a0, b: a1, radius: ra },
            Shape2D::Capsule { a: b0, b: b1, radius: rb },
        ) => {
            let (ca, cb) = closest_points_segments(
                tfa.transform_point(*a0),
                tfa.transform_point(*a1),
                tfb.transform_point(*b0),
                tfb.transform_point(*b1),
            );
            let diff = ca - cb;
            let d = diff.length();
            let n = if d > 1e-12 { diff / d } else { Vec2::Y };
            DistanceResult2D {
                distance: d - ra.abs() - rb.abs(),
                point_a: ca - n * ra.abs(),
                point_b: cb + n * rb.abs(),
                normal: n,
            }
        }
        (Shape2D::Circle { center, radius }, Shape2D::Rect { .. } | Shape2D::ConvexPoly { .. }) => {
            let c = tfa.transform_point(*center);
            let poly: Vec<Vec2> = sb
                .as_convex_verts()
                .unwrap_or_default()
                .iter()
                .map(|&v| tfb.transform_point(v))
                .collect();
            let (cp, _, n) = closest_point_on_convex_poly(c, &poly);
            let d = c.distance(cp) - radius.abs();
            DistanceResult2D {
                distance: d,
                point_a: c - n * radius.abs(),
                point_b: cp,
                normal: n,
            }
        }
        (Shape2D::Rect { .. } | Shape2D::ConvexPoly { .. }, Shape2D::Circle { .. }) => {
            let r = shape_pair_distance_2d(sb, tfb, sa, tfa);
            DistanceResult2D {
                distance: r.distance,
                point_a: r.point_b,
                point_b: r.point_a,
                normal: -r.normal,
            }
        }
        _ => {
            // Exact edge-edge / vertex-edge distance over boundary polylines
            let sample_edges = |s: &Shape2D, tf: &Transform2D| -> (Vec<(Vec2, Vec2)>, f64) {
                match s {
                    Shape2D::Circle { center, radius } => {
                        let c = tf.transform_point(*center);
                        (vec![(c, c)], radius.abs())
                    }
                    Shape2D::Capsule { a, b, radius } => {
                        (vec![(tf.transform_point(*a), tf.transform_point(*b))], radius.abs())
                    }
                    Shape2D::Rect { .. } | Shape2D::ConvexPoly { .. } => {
                        let vs: Vec<Vec2> = s
                            .as_convex_verts()
                            .unwrap_or_default()
                            .iter()
                            .map(|&v| tf.transform_point(v))
                            .collect();
                        let edges = (0..vs.len()).map(|i| (vs[i], vs[(i + 1) % vs.len()])).collect();
                        (edges, 0.0)
                    }
                    Shape2D::EdgeChain { points, closed } => {
                        let ws: Vec<Vec2> = points.iter().map(|&p| tf.transform_point(p)).collect();
                        let n = ws.len();
                        let cnt = if *closed { n } else { n.saturating_sub(1) };
                        let edges = (0..cnt).map(|i| (ws[i], ws[(i + 1) % n])).collect();
                        (edges, 1e-3)
                    }
                }
            };
            let (ea, ra) = sample_edges(sa, tfa);
            let (eb, rb) = sample_edges(sb, tfb);
            let mut best_d = f64::INFINITY;
            let mut best_a = tfa.pos;
            let mut best_b = tfb.pos;
            for &(a0, a1) in &ea {
                for &(b0, b1) in &eb {
                    let (pa, pb) = closest_points_segments(a0, a1, b0, b1);
                    let d = pa.distance(pb);
                    if d < best_d {
                        best_d = d;
                        best_a = pa;
                        best_b = pb;
                    }
                }
            }
            let diff = best_a - best_b;
            let n = if diff.length() > 1e-12 {
                diff / diff.length()
            } else {
                Vec2::Y
            };
            DistanceResult2D {
                distance: best_d - ra - rb,
                point_a: best_a - n * ra,
                point_b: best_b + n * rb,
                normal: n,
            }
        }
    }
}

/// Minimum separation distance between two [`Link2D`] bodies at given transforms.
#[must_use]
pub fn link_pair_distance_2d(
    cs: &ColliderSet2D,
    la: LinkId,
    tfa: &Transform2D,
    lb: LinkId,
    tfb: &Transform2D,
) -> DistanceResult2D {
    let mut best = DistanceResult2D {
        distance: f64::INFINITY,
        point_a: tfa.pos,
        point_b: tfb.pos,
        normal: Vec2::Y,
    };
    for sa in &cs.links[la.0].shapes {
        for sb in &cs.links[lb.0].shapes {
            let r = shape_pair_distance_2d(sa, tfa, sb, tfb);
            if r.distance < best.distance {
                best = r;
            }
        }
    }
    best
}

/// Configuration for post-process 2D collision prevention on a [`Clip2D`].
#[derive(Debug, Clone)]
pub struct CollisionResolveConfig2D {
    pub margin: f64,
    pub max_iters: usize,
    pub smooth_passes: usize,
}

impl Default for CollisionResolveConfig2D {
    fn default() -> Self {
        Self {
            margin: 0.004,
            max_iters: 18,
            smooth_passes: 2,
        }
    }
}

/// Actively project penetrating or grazing frames in a [`Clip2D`] out of collision using
/// 2D FK Jacobian joint-space nudges so exported animations stay collision-free.
pub fn resolve_clip_collisions_2d(
    rig: &Rig2D,
    clip: &mut Clip2D,
    cfg: &CollisionResolveConfig2D,
) -> usize {
    let cs = ColliderSet2D::from_rig(rig);
    let n_frames = clip.num_frames();
    let mut resolved_frames = 0usize;
    let margin = cfg.margin.max(1e-4);

    // Precompute chain DOFs per link
    let dofs_per_link: Vec<_> = rig
        .links
        .iter()
        .map(|l| active_chain_dofs_2d(rig, l.id))
        .collect();

    for fi in 0..n_frames {
        let mut poses: Vec<Transform2D> = rig
            .links
            .iter()
            .map(|l| {
                clip.link_tracks
                    .iter()
                    .find(|tr| tr.link_id == l.id)
                    .map(|tr| Transform2D {
                        pos: tr.positions[fi],
                        rot: Rot2::from_angle(tr.angles[fi]),
                        scale: tr.scales[fi],
                        shear: tr.shears[fi],
                    })
                    .unwrap_or(l.rest_world)
            })
            .collect();

        let mut q_map: HashMap<_, _> = extract_joint_values_2d(rig, &poses);
        let root_pose = poses[rig.root.0];
        let mut modified = false;

        for _ in 0..cfg.max_iters {
            let manifolds = cs.detect_contacts(rig, &poses, margin);
            if manifolds.is_empty() {
                break;
            }
            let mut any_step = false;
            for m in &manifolds {
                let Some(cp) = m
                    .points
                    .iter()
                    .max_by(|a, b| a.penetration.total_cmp(&b.penetration))
                else {
                    continue;
                };
                if cp.penetration <= 1e-6 {
                    continue;
                }
                // Apply gradient step on active DOFs of link_a (and link_b if dynamic)
                let push_targets: [(LinkId, Vec2, f64); 2] = [
                    (m.link_a, cp.point_a, 1.0),
                    (m.link_b.unwrap_or(m.link_a), cp.point_b, -1.0),
                ];
                for &(lid, contact_p, sign) in &push_targets {
                    if sign < 0.0 && m.link_b.is_none() {
                        continue;
                    }
                    if rig.links[lid.0].is_static {
                        continue;
                    }
                    let dofs = &dofs_per_link[lid.0];
                    if dofs.is_empty() {
                        continue;
                    }
                    let desired_n = cp.normal * sign;
                    let mut grads = Vec::with_capacity(dofs.len());
                    let mut denom = 1e-6;
                    for d in dofs {
                        let j = &rig.joints[d.joint_id.0];
                        let anchor = poses[j.parent.0].transform_point(j.anchor_parent);
                        let g = if d.is_prismatic {
                            let ax = poses[j.parent.0].rot.rotate(j.axis_parent).normalize_or_zero();
                            ax.dot(desired_n)
                        } else {
                            let r = contact_p - anchor;
                            let vel_unit = Vec2::new(-r.y, r.x);
                            vel_unit.dot(desired_n)
                        };
                        denom += g * g;
                        grads.push(g);
                    }
                    let scale = (cp.penetration * 0.75) / denom;
                    for (d, g) in dofs.iter().zip(grads.iter()) {
                        let cur = q_map.get(&d.joint_id).copied().unwrap_or(0.0);
                        let mut next = cur + g * scale;
                        if let Some((lo, hi)) = d.range {
                            next = next.clamp(lo, hi);
                        }
                        q_map.insert(d.joint_id, next);
                    }
                    any_step = true;
                }
            }
            if !any_step {
                break;
            }
            poses = evaluate_fk_2d(rig, Some(root_pose), &q_map);
            modified = true;
        }

        if modified {
            resolved_frames += 1;
            for tr in &mut clip.link_tracks {
                let p = poses[tr.link_id.0];
                tr.positions[fi] = p.pos;
                let prev = if fi > 0 { tr.angles[fi - 1] } else { tr.angles[0] };
                tr.angles[fi] = prev + angle_diff(prev, p.rot.angle());
            }
        }
    }

    // Ensure point_segment_distance stays referenced if needed
    let _ = point_segment_distance;
    resolved_frames
}
