use bonedry_core::d2::{clean_polygon_ccw, triangulate_ear_clip};
use bonedry_core::{Shape2D, Vec2};

/// Test whether a CCW polygon is strictly convex.
#[must_use]
pub fn is_convex_ccw(pts: &[Vec2]) -> bool {
    let n = pts.len();
    if n < 3 {
        return false;
    }
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        let c = pts[(i + 2) % n];
        if (b - a).cross(c - b) < -1e-10 {
            return false;
        }
    }
    true
}

/// Pure-Rust Hertel–Mehlhorn convex decomposition of an arbitrary simple 2D polygon
/// into minimal strictly-convex [`Shape2D::ConvexPoly`] collision hulls.
#[must_use]
pub fn decompose_convex_2d(outline: &[Vec2]) -> Vec<Shape2D> {
    let ccw = clean_polygon_ccw(outline);
    if ccw.len() < 3 {
        return Vec::new();
    }
    if is_convex_ccw(&ccw) {
        return vec![Shape2D::ConvexPoly { verts: ccw }];
    }

    let tris = triangulate_ear_clip(&ccw);
    let mut polys: Vec<Vec<usize>> = tris
        .into_iter()
        .map(|[a, b, c]| vec![a as usize, b as usize, c as usize])
        .collect();

    // Greedily merge adjacent polygons sharing an edge `(u, v)` / `(v, u)` if merged polygon stays convex.
    let mut merged_any = true;
    while merged_any {
        merged_any = false;
        'outer: for i in 0..polys.len() {
            for j in (i + 1)..polys.len() {
                let pi = &polys[i];
                let pj = &polys[j];
                for ei in 0..pi.len() {
                    let u = pi[ei];
                    let v = pi[(ei + 1) % pi.len()];
                    for ej in 0..pj.len() {
                        if pj[ej] == v && pj[(ej + 1) % pj.len()] == u {
                            // Build candidate merged index loop
                            let mut cand = Vec::with_capacity(pi.len() + pj.len() - 2);
                            for k in 0..pi.len() {
                                let idx = pi[(ei + 1 + k) % pi.len()];
                                cand.push(idx);
                            }
                            for k in 1..(pj.len() - 1) {
                                let idx = pj[(ej + 1 + k) % pj.len()];
                                cand.push(idx);
                            }
                            let cand_pts: Vec<Vec2> = cand.iter().map(|&idx| ccw[idx]).collect();
                            if is_convex_ccw(&cand_pts) && cand_pts.len() <= 16 {
                                polys[i] = cand;
                                polys.swap_remove(j);
                                merged_any = true;
                                break 'outer;
                            }
                        }
                    }
                }
            }
        }
    }

    polys
        .into_iter()
        .filter(|p| p.len() >= 3)
        .map(|p| Shape2D::ConvexPoly {
            verts: p.into_iter().map(|i| ccw[i]).collect(),
        })
        .collect()
}
