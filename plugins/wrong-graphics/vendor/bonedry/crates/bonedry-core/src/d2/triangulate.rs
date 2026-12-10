use crate::d2::math::Vec2;

/// Signed area of a simple 2D polygon (`> 0` for counter-clockwise winding).
#[must_use]
pub fn polygon_signed_area(pts: &[Vec2]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        sum += a.cross(b);
    }
    0.5 * sum
}

/// Ensure a simple polygon has counter-clockwise winding and no adjacent duplicate vertices.
#[must_use]
pub fn clean_polygon_ccw(pts: &[Vec2]) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = Vec::with_capacity(pts.len());
    for &p in pts {
        if out.last().is_none_or(|&prev| prev.distance_sq(p) > 1e-14) {
            out.push(p);
        }
    }
    while out.len() > 2 && out[0].distance_sq(out[out.len() - 1]) <= 1e-14 {
        out.pop();
    }
    if polygon_signed_area(&out) < 0.0 {
        out.reverse();
    }
    out
}

/// Ray-casting point-in-polygon test.
#[must_use]
pub fn point_in_polygon(p: Vec2, poly: &[Vec2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let pi = poly[i];
        let pj = poly[j];
        let intersect = ((pi.y > p.y) != (pj.y > p.y))
            && (p.x < (pj.x - pi.x) * (p.y - pi.y) / (pj.y - pi.y + 1e-30) + pi.x);
        if intersect {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Distance from point `p` to segment `(a, b)`.
#[must_use]
pub fn point_segment_distance(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let ab = b - a;
    let len2 = ab.length_sq();
    if len2 < 1e-18 {
        return p.distance(a);
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

fn point_in_triangle_strict(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let c1 = (b - a).cross(p - a);
    let c2 = (c - b).cross(p - b);
    let c3 = (a - c).cross(p - c);
    c1 >= -1e-12 && c2 >= -1e-12 && c3 >= -1e-12
}

/// Pure-Rust ear-clipping triangulation for any simple CCW 2D polygon.
#[must_use]
pub fn triangulate_ear_clip(ccw_pts: &[Vec2]) -> Vec<[u32; 3]> {
    let n = ccw_pts.len();
    if n < 3 {
        return Vec::new();
    }
    if n == 3 {
        return vec![[0, 1, 2]];
    }

    let mut idx: Vec<usize> = (0..n).collect();
    let mut tris = Vec::with_capacity(n - 2);
    let mut guard = n * n + 16;

    while idx.len() > 3 && guard > 0 {
        guard -= 1;
        let m = idx.len();
        let mut clipped = false;

        for k in 0..m {
            let i_prev = idx[(k + m - 1) % m];
            let i_curr = idx[k];
            let i_next = idx[(k + 1) % m];
            let a = ccw_pts[i_prev];
            let b = ccw_pts[i_curr];
            let c = ccw_pts[i_next];

            // Must be a strictly convex ear
            if (b - a).cross(c - a) <= 1e-12 {
                continue;
            }

            let mut contains_other = false;
            for &other in &idx {
                if other == i_prev || other == i_curr || other == i_next {
                    continue;
                }
                if point_in_triangle_strict(ccw_pts[other], a, b, c) {
                    contains_other = true;
                    break;
                }
            }
            if !contains_other {
                tris.push([i_prev as u32, i_curr as u32, i_next as u32]);
                idx.remove(k);
                clipped = true;
                break;
            }
        }

        if !clipped {
            // Degenerate/collinear fallback: remove flattest vertex
            let mut best_k = 0usize;
            let mut best_area = f64::INFINITY;
            for k in 0..m {
                let a = ccw_pts[idx[(k + m - 1) % m]];
                let b = ccw_pts[idx[k]];
                let c = ccw_pts[idx[(k + 1) % m]];
                let area = (b - a).cross(c - a).abs();
                if area < best_area {
                    best_area = area;
                    best_k = k;
                }
            }
            let i_prev = idx[(best_k + m - 1) % m];
            let i_curr = idx[best_k];
            let i_next = idx[(best_k + 1) % m];
            if (ccw_pts[i_curr] - ccw_pts[i_prev]).cross(ccw_pts[i_next] - ccw_pts[i_prev]) > 1e-14
            {
                tris.push([i_prev as u32, i_curr as u32, i_next as u32]);
            }
            idx.remove(best_k);
        }
    }

    if idx.len() == 3 {
        let a = ccw_pts[idx[0]];
        let b = ccw_pts[idx[1]];
        let c = ccw_pts[idx[2]];
        if (b - a).cross(c - a) >= 0.0 {
            tris.push([idx[0] as u32, idx[1] as u32, idx[2] as u32]);
        } else {
            tris.push([idx[0] as u32, idx[2] as u32, idx[1] as u32]);
        }
    }

    tris
}

/// Check if point `p` lies strictly inside the circumcircle of CCW triangle `(a, b, c)`.
fn in_circumcircle(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let ax = a.x - p.x;
    let ay = a.y - p.y;
    let bx = b.x - p.x;
    let by = b.y - p.y;
    let cx = c.x - p.x;
    let cy = c.y - p.y;
    let det = (ax * ax + ay * ay) * (bx * cy - cx * by)
        - (bx * bx + by * by) * (ax * cy - cx * ay)
        + (cx * cx + cy * cy) * (ax * by - bx * ay);
    det > 1e-12
}

/// Bowyer–Watson Delaunay triangulation of a 2D point set, filtered to triangles whose
/// centroids lie inside `boundary_ccw` and whose edges respect the boundary.
/// Falls back cleanly to ear-clipping if the polygon is very thin or degenerate.
#[must_use]
pub fn triangulate_polygon_refined(outline: &[Vec2], max_edge: f64) -> (Vec<Vec2>, Vec<[u32; 3]>) {
    let boundary = clean_polygon_ccw(outline);
    if boundary.len() < 3 {
        return (boundary, Vec::new());
    }
    let max_edge = max_edge.max(1e-4);

    // 1. Subdivide boundary edges longer than `max_edge`
    let mut poly: Vec<Vec2> = Vec::with_capacity(boundary.len() * 2);
    for i in 0..boundary.len() {
        let a = boundary[i];
        let b = boundary[(i + 1) % boundary.len()];
        let len = a.distance(b);
        let segs = ((len / max_edge).ceil() as usize).max(1);
        for s in 0..segs {
            let t = (s as f64) / (segs as f64);
            poly.push(a.lerp(b, t));
        }
    }

    // 2. Sample interior Steiner grid points with clearance from boundary edges
    let mut min_p = Vec2::splat(f64::INFINITY);
    let mut max_p = Vec2::splat(f64::NEG_INFINITY);
    for &p in &poly {
        min_p = min_p.min(p);
        max_p = max_p.max(p);
    }

    let mut verts = poly.clone();
    let clearance = 0.45 * max_edge;
    let step_y = max_edge * 0.866_025_4;
    let mut row = 0usize;
    let mut y = min_p.y + step_y * 0.5;
    while y < max_p.y {
        let x_off = if row % 2 == 1 { 0.5 * max_edge } else { 0.0 };
        let mut x = min_p.x + x_off + max_edge * 0.5;
        while x < max_p.x {
            let p = Vec2::new(x, y);
            if point_in_polygon(p, &poly) {
                let mut ok = true;
                for i in 0..poly.len() {
                    if point_segment_distance(p, poly[i], poly[(i + 1) % poly.len()]) < clearance {
                        ok = false;
                        break;
                    }
                }
                if ok && verts.len() < 4096 {
                    verts.push(p);
                }
            }
            x += max_edge;
        }
        y += step_y;
        row += 1;
    }

    // If no interior Steiner points were added, exact ear-clipping on the subdivided boundary is ideal.
    if verts.len() == poly.len() {
        let tris = triangulate_ear_clip(&poly);
        return (poly, tris);
    }

    // 3. Bowyer-Watson Delaunay triangulation with super-triangle
    let ext = (max_p - min_p).max(Vec2::splat(1e-3));
    let span = ext.x.max(ext.y) * 10.0;
    let center = (min_p + max_p) * 0.5;
    let st_base = verts.len();
    let mut bw_pts = verts.clone();
    bw_pts.push(Vec2::new(center.x - 2.0 * span, center.y - span));
    bw_pts.push(Vec2::new(center.x + 2.0 * span, center.y - span));
    bw_pts.push(Vec2::new(center.x, center.y + 2.0 * span));

    let mut tris: Vec<[usize; 3]> = vec![[st_base, st_base + 1, st_base + 2]];

    for pi in 0..verts.len() {
        let p = bw_pts[pi];
        let mut bad: Vec<usize> = Vec::new();
        for (ti, &[a, b, c]) in tris.iter().enumerate() {
            if in_circumcircle(p, bw_pts[a], bw_pts[b], bw_pts[c]) {
                bad.push(ti);
            }
        }
        if bad.is_empty() {
            continue;
        }
        let mut edges: Vec<(usize, usize)> = Vec::with_capacity(bad.len() * 3);
        for &ti in &bad {
            let [a, b, c] = tris[ti];
            for (u, v) in [(a, b), (b, c), (c, a)] {
                if let Some(pos) = edges.iter().position(|&(eu, ev)| eu == v && ev == u) {
                    edges.swap_remove(pos);
                } else {
                    edges.push((u, v));
                }
            }
        }
        for &ti in bad.iter().rev() {
            tris.swap_remove(ti);
        }
        for (u, v) in edges {
            let mut tri = [u, v, pi];
            if (bw_pts[tri[1]] - bw_pts[tri[0]]).cross(bw_pts[tri[2]] - bw_pts[tri[0]]) < 0.0 {
                tri.swap(1, 2);
            }
            tris.push(tri);
        }
    }

    // 4. Filter out super-triangle vertices and triangles outside the polygon
    let mut kept: Vec<[u32; 3]> = Vec::with_capacity(tris.len());
    for [a, b, c] in tris {
        if a >= st_base || b >= st_base || c >= st_base {
            continue;
        }
        let pa = verts[a];
        let pb = verts[b];
        let pc = verts[c];
        if (pb - pa).cross(pc - pa) <= 1e-12 {
            continue;
        }
        let centroid = (pa + pb + pc) / 3.0;
        let m0 = (pa + pb) * 0.5;
        let m1 = (pb + pc) * 0.5;
        let m2 = (pc + pa) * 0.5;
        // Keep triangle if centroid is inside and edge midpoints aren't outside across concavities
        let mid_ok = |m: Vec2| {
            point_in_polygon(m, &poly)
                || (0..poly.len())
                    .any(|i| point_segment_distance(m, poly[i], poly[(i + 1) % poly.len()]) < 1e-5)
        };
        if point_in_polygon(centroid, &poly) && mid_ok(m0) && mid_ok(m1) && mid_ok(m2) {
            kept.push([a as u32, b as u32, c as u32]);
        }
    }

    // Verify coverage against polygon area; fall back to exact ear-clipping if Delaunay dropped corners
    let target_area = polygon_signed_area(&poly).abs();
    let mesh_area: f64 = kept
        .iter()
        .map(|&[a, b, c]| {
            0.5 * (verts[b as usize] - verts[a as usize])
                .cross(verts[c as usize] - verts[a as usize])
                .abs()
        })
        .sum();

    if kept.is_empty() || (mesh_area - target_area).abs() > 0.05 * target_area.max(1e-6) {
        let fallback = triangulate_ear_clip(&poly);
        return (poly, fallback);
    }

    (verts, kept)
}
