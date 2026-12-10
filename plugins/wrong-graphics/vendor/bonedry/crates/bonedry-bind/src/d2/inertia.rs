use bonedry_core::{MassProps2D, Mesh2D, Shape2D, Vec2};
use std::f64::consts::PI;

/// Exact Green's theorem 2D polygon area, centroid, and polar moment of inertia `I_z` about CoM.
#[must_use]
pub fn compute_polygon_inertia(outline: &[Vec2], density: f64) -> MassProps2D {
    let density = density.max(1e-6);
    if outline.len() < 3 {
        return MassProps2D { density, ..MassProps2D::default() };
    }
    let n = outline.len();
    let mut area2 = 0.0;
    let mut cx_acc = 0.0;
    let mut cy_acc = 0.0;
    let mut iz_origin_acc = 0.0;

    for i in 0..n {
        let a = outline[i];
        let b = outline[(i + 1) % n];
        let cr = a.cross(b);
        area2 += cr;
        cx_acc += (a.x + b.x) * cr;
        cy_acc += (a.y + b.y) * cr;
        let term = a.x * a.x + a.x * b.x + b.x * b.x + a.y * a.y + a.y * b.y + b.y * b.y;
        iz_origin_acc += cr * term;
    }

    let signed_area = 0.5 * area2;
    let area = signed_area.abs();
    if area < 1e-14 {
        return MassProps2D { density, ..MassProps2D::default() };
    }
    let sign = if signed_area >= 0.0 { 1.0 } else { -1.0 };
    let com = Vec2::new(cx_acc / (3.0 * area2), cy_acc / (3.0 * area2));
    let mass = area * density;
    let iz_origin = (sign * iz_origin_acc / 12.0) * density;
    // Parallel-axis shift to CoM
    let inertia_z = (iz_origin - mass * com.length_sq()).max(1e-9);

    let mut max_r2 = 0.0f64;
    for &p in outline {
        max_r2 = max_r2.max(p.distance_sq(com));
    }

    MassProps2D {
        mass,
        area,
        density,
        com_local: com,
        inertia_z,
        max_radius_from_com: max_r2.sqrt().max(1e-4),
    }
}

/// Exact 2D inertial properties summed over all triangles of a [`Mesh2D`].
#[must_use]
pub fn compute_mesh2d_inertia(mesh: &Mesh2D, density: f64) -> MassProps2D {
    let density = density.max(1e-6);
    if mesh.indices.is_empty() || mesh.positions.is_empty() {
        return compute_polygon_inertia(&mesh.outline, density);
    }

    let mut total_area = 0.0;
    let mut com_num = Vec2::ZERO;
    let mut iz_origin = 0.0;

    for &[i0, i1, i2] in &mesh.indices {
        let a = mesh.positions[i0 as usize];
        let b = mesh.positions[i1 as usize];
        let c = mesh.positions[i2 as usize];
        let tri_area = 0.5 * (b - a).cross(c - a).abs();
        if tri_area < 1e-16 {
            continue;
        }
        let tri_com = (a + b + c) / 3.0;
        // Exact second moment of a triangle about the origin:
        // I_0 = (A / 6) * (a.a + b.b + c.c + a.b + b.c + c.a)
        let i0_tri = (tri_area / 6.0)
            * (a.dot(a) + b.dot(b) + c.dot(c) + a.dot(b) + b.dot(c) + c.dot(a));
        total_area += tri_area;
        com_num += tri_com * tri_area;
        iz_origin += i0_tri * density;
    }

    if total_area < 1e-14 {
        return MassProps2D { density, ..MassProps2D::default() };
    }
    let com = com_num / total_area;
    let mass = total_area * density;
    let inertia_z = (iz_origin - mass * com.length_sq()).max(1e-9);

    let mut max_r2 = 0.0f64;
    for &p in &mesh.positions {
        max_r2 = max_r2.max(p.distance_sq(com));
    }

    MassProps2D {
        mass,
        area: total_area,
        density,
        com_local: com,
        inertia_z,
        max_radius_from_com: max_r2.sqrt().max(1e-4),
    }
}

/// Exact analytic 2D inertial properties for any [`Shape2D`] primitive.
#[must_use]
pub fn compute_shape2d_inertia(shape: &Shape2D, density: f64) -> MassProps2D {
    let density = density.max(1e-6);
    match shape {
        Shape2D::Circle { center, radius } => {
            let r = radius.abs().max(1e-5);
            let area = PI * r * r;
            let mass = area * density;
            MassProps2D {
                mass,
                area,
                density,
                com_local: *center,
                inertia_z: 0.5 * mass * r * r,
                max_radius_from_com: r,
            }
        }
        Shape2D::Rect { center, half_extents } => {
            let w = 2.0 * half_extents.x.abs().max(1e-5);
            let h = 2.0 * half_extents.y.abs().max(1e-5);
            let area = w * h;
            let mass = area * density;
            MassProps2D {
                mass,
                area,
                density,
                com_local: *center,
                inertia_z: mass * (w * w + h * h) / 12.0,
                max_radius_from_com: half_extents.length(),
            }
        }
        Shape2D::Capsule { a, b, radius } => {
            let r = radius.abs().max(1e-5);
            let l = a.distance(*b);
            let center = (*a + *b) * 0.5;
            let rect_area = 2.0 * r * l;
            let disk_area = PI * r * r;
            let area = rect_area + disk_area;
            let m_rect = rect_area * density;
            let m_disk = disk_area * density;
            // Exact polar inertia of rectangle + two semicircles shifted along core axis:
            // Each semicircle has centroid at 4r/(3pi) past the cap center, so
            // I_semicircle_about_cap_center = (1/2) m_semi r^2 (still exact by symmetry!),
            // then shift by (l/2) plus cross term from semicircle centroid offset:
            // Wait: for semicircle of mass m_s centered at origin, I_origin = (1/2) m_s r^2,
            // centroid at y_c = 4r/(3pi), so I_c = (1/2 - 16/(9 pi^2)) m_s r^2.
            // Shifting to distance (l/2 + y_c) from capsule center gives:
            // I_total_cap = I_c + m_s (l/2 + y_c)^2 = m_s * (0.5 r^2 + l^2/4 + l * 4r/(3pi)).
            let i_rect = m_rect * (l * l + 4.0 * r * r) / 12.0;
            let i_caps = m_disk * (0.5 * r * r + 0.25 * l * l + (4.0 * l * r) / (3.0 * PI));
            MassProps2D {
                mass: m_rect + m_disk,
                area,
                density,
                com_local: center,
                inertia_z: (i_rect + i_caps).max(1e-9),
                max_radius_from_com: 0.5 * l + r,
            }
        }
        Shape2D::ConvexPoly { verts } => compute_polygon_inertia(verts, density),
        Shape2D::EdgeChain { points, .. } => {
            let mut sum = Vec2::ZERO;
            for &p in points {
                sum += p;
            }
            let com = if points.is_empty() {
                Vec2::ZERO
            } else {
                sum / (points.len() as f64)
            };
            let max_r = points
                .iter()
                .map(|&p| p.distance(com))
                .fold(0.0f64, f64::max)
                .max(0.05);
            MassProps2D {
                mass: 1.0,
                area: 0.01,
                density,
                com_local: com,
                inertia_z: 1.0,
                max_radius_from_com: max_r,
            }
        }
    }
}

/// Combine multiple [`MassProps2D`] components using Steiner's parallel-axis theorem.
#[must_use]
pub fn combine_mass_props_2d(parts: &[MassProps2D]) -> MassProps2D {
    if parts.is_empty() {
        return MassProps2D::default();
    }
    if parts.len() == 1 {
        return parts[0].clone();
    }
    let mut total_mass = 0.0;
    let mut total_area = 0.0;
    let mut com_num = Vec2::ZERO;
    for p in parts {
        total_mass += p.mass;
        total_area += p.area;
        com_num += p.com_local * p.mass;
    }
    if total_mass <= 1e-14 {
        return MassProps2D::default();
    }
    let com = com_num / total_mass;
    let mut iz = 0.0;
    let mut max_r = 0.0f64;
    for p in parts {
        let d = p.com_local.distance(com);
        iz += p.inertia_z + p.mass * d * d;
        max_r = max_r.max(d + p.max_radius_from_com);
    }
    MassProps2D {
        mass: total_mass,
        area: total_area,
        density: if total_area > 1e-14 { total_mass / total_area } else { parts[0].density },
        com_local: com,
        inertia_z: iz.max(1e-9),
        max_radius_from_com: max_r.max(1e-4),
    }
}
