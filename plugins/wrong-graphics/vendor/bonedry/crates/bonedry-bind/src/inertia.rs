use bonedry_core::{MassProperties, Mat3, Quat, TriMesh, Vec3};

/// Canonical unit tetrahedron covariance matrix:
/// diag = 1/60, off-diag = 1/120.
const CANON_COV: Mat3 = Mat3::from_cols(
    Vec3::new(1.0 / 60.0, 1.0 / 120.0, 1.0 / 120.0),
    Vec3::new(1.0 / 120.0, 1.0 / 60.0, 1.0 / 120.0),
    Vec3::new(1.0 / 120.0, 1.0 / 120.0, 1.0 / 60.0),
);

/// Blow & Binstock (2004) exact single-pass O(F) mass, CoM, 3x3 inertia tensor,
/// and 3x3 cyclic Jacobi principal-axis diagonalization for a watertight polyhedron.
pub fn compute_polyhedral_inertia(mesh: &TriMesh, density: f64) -> MassProperties {
    let density = density.max(1e-6);
    let watertight = mesh.is_watertight();

    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return MassProperties {
            density,
            watertight: false,
            ..MassProperties::default()
        };
    }

    // Always shift by vertex mean to prevent catastrophic cancellation on off-origin parts.
    let p_ref = mesh.vertex_mean();

    let mut volume = 0.0f64;
    let mut m1 = Vec3::ZERO;
    let mut cov = Mat3::ZERO;

    for &[i0, i1, i2] in &mesh.indices {
        let w1 = mesh.positions[i0 as usize] - p_ref;
        let w2 = mesh.positions[i1 as usize] - p_ref;
        let w3 = mesh.positions[i2 as usize] - p_ref;

        let a = Mat3::from_cols(w1, w2, w3);
        let d = w1.dot(w2.cross(w3));
        let vi = d / 6.0;
        let x_bar = (w1 + w2 + w3) * 0.25;

        volume += vi;
        m1 += x_bar * vi;

        let tri_cov = a.mul_mat3(&CANON_COV).mul_mat3(&a.transpose()).scale(d);
        cov = cov.add(&tri_cov);
    }

    let mut winding_inverted = false;
    if volume < 0.0 {
        winding_inverted = true;
        volume = -volume;
        m1 = -m1;
        cov = cov.scale(-1.0);
    }

    let bb = mesh.aabb();
    let r_bbox = (0.5 * bb.diagonal()).max(1e-4);

    if volume < 1e-15 {
        // Fallback for degenerate / flat sheet meshes using bounding-box proxy.
        let ext = bb.extents().max(Vec3::splat(1e-4));
        let fallback_vol = ext.x * ext.y * ext.z;
        let mass = density * fallback_vol;
        let ix = (mass / 12.0) * (ext.y * ext.y + ext.z * ext.z);
        let iy = (mass / 12.0) * (ext.x * ext.x + ext.z * ext.z);
        let iz = (mass / 12.0) * (ext.x * ext.x + ext.y * ext.y);
        let diag = Vec3::new(ix, iy, iz);
        return MassProperties {
            mass,
            volume: fallback_vol,
            density,
            com_local: bb.center(),
            inertia_com: Mat3::from_diagonal(diag),
            diag_inertia: diag,
            principal_quat: Quat::IDENTITY,
            max_radius_from_com: r_bbox,
            watertight: false,
            winding_inverted,
        };
    }

    let c_rel = m1 / volume;
    let com_local = p_ref + c_rel;
    let mass = density * volume;

    // Parallel-axis shift to Center of Mass: C_com = rho * C - m * (c_rel * c_rel^T)
    let c_com = cov
        .scale(density)
        .sub(&Mat3::outer_product(c_rel, c_rel).scale(mass));

    // Exact 3x3 inertia tensor about CoM: I = tr(C_com) * I3 - C_com
    let tr = c_com.trace();
    let inertia_com = Mat3::from_diagonal(Vec3::splat(tr)).sub(&c_com);

    // 3x3 cyclic Jacobi eigendecomposition: I = R * diag(evals) * R^T, det(R) = +1
    let (raw_evals, r_mat) = inertia_com.jacobi_eigen_symmetric(12);
    let eps_i = 1e-6 * mass * r_bbox * r_bbox;
    let diag_inertia = Vec3::new(
        raw_evals.x.max(eps_i),
        raw_evals.y.max(eps_i),
        raw_evals.z.max(eps_i),
    );
    let principal_quat = Quat::from_mat3(&r_mat);

    let mut max_r2 = 0.0f64;
    for &p in &mesh.positions {
        max_r2 = max_r2.max((p - com_local).length_sq());
    }

    MassProperties {
        mass,
        volume,
        density,
        com_local,
        inertia_com,
        diag_inertia,
        principal_quat,
        max_radius_from_com: max_r2.sqrt().max(1e-5),
        watertight,
        winding_inverted,
    }
}
