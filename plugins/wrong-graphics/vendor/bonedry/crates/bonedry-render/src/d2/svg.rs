//! Crisp Scalable Vector Graphics (`.svg` contact sheet & `.anim.svg` animated browser preview).

use crate::d2::raster2d::{
    collect_hits_at_time_2d, compute_framing_aabb_2d, sample_cloth_verts_2d, OrthoCamera2D,
};
use bonedry_bind::deform_skinned_mesh_2d;
use bonedry_core::{Clip2D, LintReport, Rig2D, Vec2};
use std::fmt::Write;

fn rgba_to_svg_hex(c: [f32; 4]) -> (String, f32) {
    let r = (c[0].clamp(0.0, 1.0) * 255.0).round() as u8;
    let g = (c[1].clamp(0.0, 1.0) * 255.0).round() as u8;
    let b = (c[2].clamp(0.0, 1.0) * 255.0).round() as u8;
    (format!("#{r:02x}{g:02x}{b:02x}"), c[3].clamp(0.0, 1.0))
}

fn outline_vertex_indices(sm: &bonedry_core::SkinnedMesh2D) -> Vec<usize> {
    sm.mesh
        .outline
        .iter()
        .map(|&op| {
            let mut best = 0usize;
            let mut best_d2 = f64::INFINITY;
            for (vi, &vp) in sm.mesh.positions.iter().enumerate() {
                let d2 = (vp - op).length_sq();
                if d2 < best_d2 {
                    best_d2 = d2;
                    best = vi;
                }
            }
            best
        })
        .collect()
}

fn write_local_ornaments(out: &mut String, link: &bonedry_core::Link2D, scale: f64) {
    let lname = link.name.to_ascii_lowercase();
    if lname.contains("wheel") {
        let r = match link.colliders.first() {
            Some(bonedry_core::Shape2D::Circle { radius, .. }) => *radius,
            _ => link
                .mesh
                .as_ref()
                .map(|m| m.outline.iter().map(|p| p.length()).fold(0.0f64, f64::max))
                .unwrap_or(0.0),
        };
        if r > 1e-4 {
            let rr = r * 0.62 * scale;
            let _ = writeln!(
                out,
                r##"      <circle cx="0" cy="0" r="{rr:.2}" fill="none" stroke="#dce2ec" stroke-width="1.4"/>"##
            );
            let _ = writeln!(
                out,
                r##"      <line x1="{:.2}" y1="0" x2="{:.2}" y2="0" stroke="#dce2ec" stroke-width="1.4"/>"##,
                -rr, rr
            );
            let _ = writeln!(
                out,
                r##"      <line x1="0" y1="{:.2}" x2="0" y2="{:.2}" stroke="#dce2ec" stroke-width="1.4"/>"##,
                -rr, rr
            );
        }
    } else if lname == "head" {
        if let Some(bonedry_core::Shape2D::Circle { radius, .. }) = link.colliders.first() {
            let ex = radius * 0.42 * scale;
            let ey = -radius * 0.18 * scale;
            let er = (radius * 0.16 * scale).max(1.8);
            let _ = writeln!(
                out,
                r##"      <circle cx="{ex:.2}" cy="{ey:.2}" r="{er:.2}" fill="#1a1f28"/>"##
            );
        }
    }
}

/// Render an 8-frame (4x2) crisp vector `.svg` contact sheet of a [`Rig2D`] & optional [`Clip2D`].
#[must_use]
pub fn render_svg_contact_sheet_2d(
    rig: &Rig2D,
    clip: Option<&Clip2D>,
    lint: Option<&LintReport>,
) -> String {
    let cols = 4usize;
    let rows = 2usize;
    let tw = 320usize;
    let th = 240usize;
    let total_w = cols * tw;
    let total_h = rows * th;
    let n_tiles = cols * rows;

    let bb = compute_framing_aabb_2d(rig, clip);
    let cam = OrthoCamera2D::fit_aabb(&bb, tw, th, 0.14);
    let duration = clip.map(|c| c.duration).unwrap_or(0.0);
    let half_bin = if n_tiles > 1 && duration > 0.0 {
        0.5 * duration / ((n_tiles - 1) as f64)
    } else {
        0.0
    };

    let mut out = String::with_capacity(8192);
    let _ = writeln!(
        out,
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {total_w} {total_h}" width="{total_w}" height="{total_h}">"##
    );
    let _ = writeln!(
        out,
        r##"<rect width="{total_w}" height="{total_h}" fill="#f4f6fa"/>"##
    );

    for ti in 0..n_tiles {
        let t = if let Some(c) = clip {
            c.duration * (ti as f64) / ((n_tiles - 1) as f64)
        } else {
            0.0
        };
        let ox = (ti % cols) * tw;
        let oy = (ti / cols) * th;
        let poses = match clip {
            Some(c) => c.sample_all_links(rig, t),
            None => rig.links.iter().map(|l| l.rest_world).collect(),
        };
        let draw_order = match clip {
            Some(c) => c.draw_order_at(rig, t),
            None => rig.draw_order_links(),
        };
        let (red_links, hit_points) = collect_hits_at_time_2d(lint, t, half_bin, false);

        let _ = writeln!(out, r##"<g transform="translate({ox},{oy})">"##);
        let _ = writeln!(
            out,
            r##"<rect x="0" y="0" width="{tw}" height="{th}" fill="#f7f9fc" stroke="#cfd6e2" stroke-width="1"/>"##
        );

        if let Some(gy) = rig.ground_y {
            let p0 = cam.project(Vec2::new(bb.min.x - 1.0, gy));
            let p1 = cam.project(Vec2::new(bb.max.x + 1.0, gy));
            let _ = writeln!(
                out,
                r##"<line x1="0" y1="{:.2}" x2="{tw}" y2="{:.2}" stroke="#7b879a" stroke-width="1.5"/>"##,
                p0.1, p1.1
            );
        }

        // Back-layer 2D cloth garments (z_order < 0) rendered behind body links
        let cloth_verts = sample_cloth_verts_2d(rig, clip, t);
        for (ci, cloth) in rig.cloths.iter().enumerate() {
            if cloth.z_order >= 0 {
                continue;
            }
            let verts = &cloth_verts[ci];
            let (fill_hex, fill_a) = rgba_to_svg_hex(cloth.color);
            let pts_str: String = cloth
                .outline_indices
                .iter()
                .map(|&vi| {
                    let (sx, sy) = cam.project(verts[vi]);
                    format!("{sx:.2},{sy:.2}")
                })
                .collect::<Vec<_>>()
                .join(" ");
            let stroke_attr = if let Some((sc, sw)) = cloth.stroke {
                let (sh, _) = rgba_to_svg_hex(sc);
                let px_w = (sw * cam.scale_px_per_m).clamp(0.8, 3.0);
                format!(r##"stroke="{sh}" stroke-width="{px_w:.2}""##)
            } else {
                r##"stroke="none""##.to_string()
            };
            let _ = writeln!(
                out,
                r##"<polygon points="{pts_str}" fill="{fill_hex}" fill-opacity="{fill_a:.2}" {stroke_attr}/>"##
            );
        }

        for &lid in &draw_order {
            let link = &rig.links[lid.0];
            let tf = &poses[lid.0];
            if let Some(ref mesh) = link.mesh {
                let (fill_hex, fill_a) = if red_links.contains(&lid) {
                    ("#ee302a".to_string(), 1.0)
                } else {
                    rgba_to_svg_hex(mesh.style.fill)
                };
                let pts_str: String = mesh
                    .outline
                    .iter()
                    .map(|&p| {
                        let (sx, sy) = cam.project(tf.transform_point(p));
                        format!("{sx:.2},{sy:.2}")
                    })
                    .collect::<Vec<_>>()
                    .join(" ");
                let stroke_attr = if let Some((sc, sw)) = mesh.style.stroke {
                    let (sh, _) = rgba_to_svg_hex(sc);
                    let px_w = (sw * cam.scale_px_per_m).clamp(0.8, 3.0);
                    format!(r##"stroke="{sh}" stroke-width="{px_w:.2}""##)
                } else {
                    r##"stroke="none""##.to_string()
                };
                let _ = writeln!(
                    out,
                    r##"<polygon points="{pts_str}" fill="{fill_hex}" fill-opacity="{fill_a:.2}" {stroke_attr}/>"##
                );
            }
        }

        for sm in &rig.skinned_meshes {
            let verts = deform_skinned_mesh_2d(sm, &poses);
            let (fill_hex, fill_a) = rgba_to_svg_hex(sm.mesh.style.fill);
            for &[i0, i1, i2] in &sm.mesh.indices {
                let p0 = cam.project(verts[i0 as usize]);
                let p1 = cam.project(verts[i1 as usize]);
                let p2 = cam.project(verts[i2 as usize]);
                let _ = writeln!(
                    out,
                    r##"<polygon points="{:.2},{:.2} {:.2},{:.2} {:.2},{:.2}" fill="{fill_hex}" fill-opacity="{fill_a:.2}"/>"##,
                    p0.0, p0.1, p1.0, p1.1, p2.0, p2.1
                );
            }
            if let Some((sc, sw)) = sm.mesh.style.stroke {
                let oidx = outline_vertex_indices(sm);
                if oidx.len() >= 3 {
                    let (sh, _) = rgba_to_svg_hex(sc);
                    let px_w = (sw * cam.scale_px_per_m).clamp(0.8, 3.0);
                    let pts_str: String = oidx
                        .iter()
                        .map(|&vi| {
                            let (sx, sy) = cam.project(verts[vi]);
                            format!("{sx:.2},{sy:.2}")
                        })
                        .collect::<Vec<_>>()
                        .join(" ");
                    let _ = writeln!(
                        out,
                        r##"<polygon points="{pts_str}" fill="none" stroke="{sh}" stroke-width="{px_w:.2}"/>"##
                    );
                }
            }
        }
        // Front-layer 2D cloth garments (z_order >= 0) rendered in front of body links
        for (ci, cloth) in rig.cloths.iter().enumerate() {
            if cloth.z_order < 0 {
                continue;
            }
            let verts = &cloth_verts[ci];
            let (fill_hex, fill_a) = rgba_to_svg_hex(cloth.color);
            let pts_str: String = cloth
                .outline_indices
                .iter()
                .map(|&vi| {
                    let (sx, sy) = cam.project(verts[vi]);
                    format!("{sx:.2},{sy:.2}")
                })
                .collect::<Vec<_>>()
                .join(" ");
            let stroke_attr = if let Some((sc, sw)) = cloth.stroke {
                let (sh, _) = rgba_to_svg_hex(sc);
                let px_w = (sw * cam.scale_px_per_m).clamp(0.8, 3.0);
                format!(r##"stroke="{sh}" stroke-width="{px_w:.2}""##)
            } else {
                r##"stroke="none""##.to_string()
            };
            let _ = writeln!(
                out,
                r##"<polygon points="{pts_str}" fill="{fill_hex}" fill-opacity="{fill_a:.2}" {stroke_attr}/>"##
            );
        }

        // Joint pins & collision X markers
        for j in &rig.joints {
            let p = cam.project(poses[j.parent.0].transform_point(j.anchor_parent));
            let _ = writeln!(
                out,
                r##"<circle cx="{:.2}" cy="{:.2}" r="2.2" fill="#fad648" stroke="#1c222c" stroke-width="0.9"/>"##,
                p.0, p.1
            );
        }
        for &hp in &hit_points {
            let p = cam.project(hp);
            let _ = writeln!(
                out,
                r##"<circle cx="{:.2}" cy="{:.2}" r="5.5" fill="none" stroke="#f82622" stroke-width="2.0"/>"##,
                p.0, p.1
            );
        }
        let _ = writeln!(out, "</g>");
    }

    let _ = writeln!(out, "</svg>");
    out
}

/// Render a standalone browser-playable animated vector `.anim.svg` using SMIL `<animateTransform>`.
#[must_use]
pub fn render_animated_svg_2d(rig: &Rig2D, clip: Option<&Clip2D>) -> String {
    let w = 640usize;
    let h = 480usize;
    let bb = compute_framing_aabb_2d(rig, clip);
    let cam = OrthoCamera2D::fit_aabb(&bb, w, h, 0.14);
    let dur = clip.map(|c| c.duration).unwrap_or(1.0).max(0.1);
    let repeat = if clip.map(|c| c.looped).unwrap_or(true) {
        "indefinite"
    } else {
        "1"
    };

    let mut out = String::with_capacity(8192);
    let _ = writeln!(
        out,
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}">"##
    );
    let _ = writeln!(out, r##"<rect width="{w}" height="{h}" fill="#f5f7fb"/>"##);

    if let Some(gy) = rig.ground_y {
        let p = cam.project(Vec2::new(0.0, gy));
        let _ = writeln!(
            out,
            r##"<line x1="0" y1="{:.2}" x2="{w}" y2="{:.2}" stroke="#7b879a" stroke-width="2"/>"##,
            p.1, p.1
        );
    }

    let order = rig.draw_order_links();
    let sample_n = clip.map(|c| c.num_frames().min(61)).unwrap_or(1).max(1);

    let emit_cloth_anim_svg = |out: &mut String, cloth: &bonedry_core::ClothGarment2D| {
        let (fill_hex, fill_a) = rgba_to_svg_hex(cloth.color);
        let stroke_attr = if let Some((sc, sw)) = cloth.stroke {
            let (sh, _) = rgba_to_svg_hex(sc);
            let px_w = (sw * cam.scale_px_per_m).clamp(0.8, 3.0);
            format!(r##"stroke="{sh}" stroke-width="{px_w:.2}""##)
        } else {
            r##"stroke="none""##.to_string()
        };
        if let Some(c) = clip {
            let mut vals = Vec::with_capacity(sample_n);
            for k in 0..sample_n {
                let t = c.duration * (k as f64) / ((sample_n - 1).max(1) as f64);
                let verts = c
                    .sample_cloth_positions(&cloth.name, t)
                    .unwrap_or_else(|| cloth.rest_positions.clone());
                let pts_str: String = cloth
                    .outline_indices
                    .iter()
                    .map(|&vi| {
                        let (sx, sy) = cam.project(verts[vi]);
                        format!("{sx:.2},{sy:.2}")
                    })
                    .collect::<Vec<_>>()
                    .join(" ");
                vals.push(pts_str);
            }
            let init_pts = vals.first().map(String::as_str).unwrap_or("");
            let _ = writeln!(
                out,
                r##"<polygon id="cloth_{}" points="{init_pts}" fill="{fill_hex}" fill-opacity="{fill_a:.2}" {stroke_attr}><animate attributeName="points" values="{}" dur="{dur:.3}s" repeatCount="{repeat}"/></polygon>"##,
                cloth.name,
                vals.join(";")
            );
        } else {
            let pts_str: String = cloth
                .outline_indices
                .iter()
                .map(|&vi| {
                    let (sx, sy) = cam.project(cloth.rest_positions[vi]);
                    format!("{sx:.2},{sy:.2}")
                })
                .collect::<Vec<_>>()
                .join(" ");
            let _ = writeln!(
                out,
                r##"<polygon id="cloth_{}" points="{pts_str}" fill="{fill_hex}" fill-opacity="{fill_a:.2}" {stroke_attr}/>"##,
                cloth.name
            );
        }
    };

    // Emit back-layer 2D cloth garments (z_order < 0) behind character links
    for cloth in &rig.cloths {
        if cloth.z_order < 0 {
            emit_cloth_anim_svg(&mut out, cloth);
        }
    }

    for &lid in &order {
        let link = &rig.links[lid.0];
        let Some(ref mesh) = link.mesh else { continue };
        let (fill_hex, fill_a) = rgba_to_svg_hex(mesh.style.fill);
        let scale = cam.scale_px_per_m;
        // Local outline in SVG Y-down pixel coordinates centered at local (0, 0)
        let local_pts: String = mesh
            .outline
            .iter()
            .map(|&p| format!("{:.2},{:.2}", p.x * scale, -p.y * scale))
            .collect::<Vec<_>>()
            .join(" ");

        let stroke_attr = if let Some((sc, sw)) = mesh.style.stroke {
            let (sh, _) = rgba_to_svg_hex(sc);
            let px_w = (sw * scale).clamp(0.8, 3.0);
            format!(r##"stroke="{sh}" stroke-width="{px_w:.2}""##)
        } else {
            r##"stroke="none""##.to_string()
        };

        if let Some(c) = clip {
            let mut trans_vals = Vec::with_capacity(sample_n);
            let mut rot_vals = Vec::with_capacity(sample_n);
            let mut scale_vals = Vec::with_capacity(sample_n);
            for k in 0..sample_n {
                let t = c.duration * (k as f64) / ((sample_n - 1).max(1) as f64);
                let tf = c.sample_link_pose(lid, t).unwrap_or(link.rest_world);
                let (sx, sy) = cam.project(tf.pos);
                trans_vals.push(format!("{sx:.2} {sy:.2}"));
                // SVG rotation is CW in degrees, opposite BoneDry CCW radians
                rot_vals.push(format!("{:.2}", -tf.rot.angle().to_degrees()));
                scale_vals.push(format!("{:.3} {:.3}", tf.scale.x, tf.scale.y));
            }
            let _ = writeln!(out, r##"<g id="{}">"##, link.name);
            let _ = writeln!(
                out,
                r##"  <animateTransform attributeName="transform" type="translate" values="{}" dur="{dur:.3}s" repeatCount="{repeat}"/>"##,
                trans_vals.join(";")
            );
            let _ = writeln!(out, "  <g>");
            let _ = writeln!(
                out,
                r##"    <animateTransform attributeName="transform" type="rotate" values="{}" dur="{dur:.3}s" repeatCount="{repeat}"/>"##,
                rot_vals.join(";")
            );
            let _ = writeln!(out, "    <g>");
            let _ = writeln!(
                out,
                r##"      <animateTransform attributeName="transform" type="scale" values="{}" dur="{dur:.3}s" repeatCount="{repeat}"/>"##,
                scale_vals.join(";")
            );
            let _ = writeln!(
                out,
                r##"      <polygon points="{local_pts}" fill="{fill_hex}" fill-opacity="{fill_a:.2}" {stroke_attr}/>"##
            );
            write_local_ornaments(&mut out, link, scale);
            let _ = writeln!(out, "    </g></g></g>");
        } else {
            let tf = link.rest_world;
            let (sx, sy) = cam.project(tf.pos);
            let deg = -tf.rot.angle().to_degrees();
            let _ = writeln!(
                out,
                r##"<g id="{}" transform="translate({sx:.2},{sy:.2}) rotate({deg:.2}) scale({:.3},{:.3})">"##,
                link.name, tf.scale.x, tf.scale.y
            );
            let _ = writeln!(
                out,
                r##"      <polygon points="{local_pts}" fill="{fill_hex}" fill-opacity="{fill_a:.2}" {stroke_attr}/>"##
            );
            write_local_ornaments(&mut out, link, scale);
            let _ = writeln!(out, "</g>");
        }
    }

    // Deformable SkinnedMesh2D animated per-frame via SMIL <animate attributeName="points"/>
    for sm in &rig.skinned_meshes {
        let (fill_hex, fill_a) = rgba_to_svg_hex(sm.mesh.style.fill);
        let oidx = outline_vertex_indices(sm);
        if let Some(c) = clip {
            let mut frames_verts: Vec<Vec<(f64, f64)>> = Vec::with_capacity(sample_n);
            for k in 0..sample_n {
                let t = c.duration * (k as f64) / ((sample_n - 1).max(1) as f64);
                let poses = c.sample_all_links(rig, t);
                let dv = deform_skinned_mesh_2d(sm, &poses);
                frames_verts.push(dv.into_iter().map(|p| cam.project(p)).collect());
            }
            let _ = writeln!(out, r##"<g id="skinned_{}">"##, sm.name);
            for &[i0, i1, i2] in &sm.mesh.indices {
                let tri_vals: Vec<String> = frames_verts
                    .iter()
                    .map(|fv| {
                        let p0 = fv[i0 as usize];
                        let p1 = fv[i1 as usize];
                        let p2 = fv[i2 as usize];
                        format!("{:.2},{:.2} {:.2},{:.2} {:.2},{:.2}", p0.0, p0.1, p1.0, p1.1, p2.0, p2.1)
                    })
                    .collect();
                let init_pts = tri_vals.first().map(String::as_str).unwrap_or("");
                let _ = writeln!(
                    out,
                    r##"  <polygon points="{init_pts}" fill="{fill_hex}" fill-opacity="{fill_a:.2}"><animate attributeName="points" values="{}" dur="{dur:.3}s" repeatCount="{repeat}"/></polygon>"##,
                    tri_vals.join(";")
                );
            }
            if let Some((sc, sw)) = sm.mesh.style.stroke {
                if oidx.len() >= 3 {
                    let (sh, _) = rgba_to_svg_hex(sc);
                    let px_w = (sw * cam.scale_px_per_m).clamp(0.8, 3.0);
                    let out_vals: Vec<String> = frames_verts
                        .iter()
                        .map(|fv| {
                            oidx.iter()
                                .map(|&vi| format!("{:.2},{:.2}", fv[vi].0, fv[vi].1))
                                .collect::<Vec<_>>()
                                .join(" ")
                        })
                        .collect();
                    let init_pts = out_vals.first().map(String::as_str).unwrap_or("");
                    let _ = writeln!(
                        out,
                        r##"  <polygon points="{init_pts}" fill="none" stroke="{sh}" stroke-width="{px_w:.2}"><animate attributeName="points" values="{}" dur="{dur:.3}s" repeatCount="{repeat}"/></polygon>"##,
                        out_vals.join(";")
                    );
                }
            }
            let _ = writeln!(out, "</g>");
        } else {
            let poses: Vec<_> = rig.links.iter().map(|l| l.rest_world).collect();
            let dv = deform_skinned_mesh_2d(sm, &poses);
            let _ = writeln!(out, r##"<g id="skinned_{}">"##, sm.name);
            for &[i0, i1, i2] in &sm.mesh.indices {
                let p0 = cam.project(dv[i0 as usize]);
                let p1 = cam.project(dv[i1 as usize]);
                let p2 = cam.project(dv[i2 as usize]);
                let _ = writeln!(
                    out,
                    r##"  <polygon points="{:.2},{:.2} {:.2},{:.2} {:.2},{:.2}" fill="{fill_hex}" fill-opacity="{fill_a:.2}"/>"##,
                    p0.0, p0.1, p1.0, p1.1, p2.0, p2.1
                );
            }
            let _ = writeln!(out, "</g>");
        }
    }

    // Emit front-layer 2D cloth garments (z_order >= 0) in front of character links
    for cloth in &rig.cloths {
        if cloth.z_order >= 0 {
            emit_cloth_anim_svg(&mut out, cloth);
        }
    }

    let _ = writeln!(out, "</svg>");
    out
}
