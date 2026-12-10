//! Pure-Rust lightweight SVG vector importer for BoneDry 2D.
//!
//! Parses `<rect>`, `<circle>`, `<ellipse>`, `<polygon>`, `<polyline>`, and `<path d="...">`
//! elements (with `M/m`, `L/l`, `H/h`, `V/v`, `C/c`, `S/s`, `Q/q`, `T/t`, `A/a`, `Z/z`,
//! `fill`, `stroke`, `style`, `<g>` style/transform inheritance, `id`, and multi-subpath paths),
//! flipping SVG Y-down into BoneDry 2D Y-up meters.

use crate::d2::math::Vec2;
use crate::d2::shape::Mesh2D;
use std::f64::consts::PI;

/// Options controlling SVG -> BoneDry 2D coordinate scaling.
#[derive(Debug, Clone)]
pub struct SvgImportOptions {
    /// Pixels per meter (`100.0` means `100 px = 1.0 m`).
    pub ppu: f64,
    /// Number of curve subdivisions per cubic/quadratic Bézier segment.
    pub curve_steps: usize,
    /// Optional interior refinement edge length (meters) for deformable meshes.
    pub refine_edge: Option<f64>,
}

impl Default for SvgImportOptions {
    fn default() -> Self {
        Self {
            ppu: 100.0,
            curve_steps: 10,
            refine_edge: None,
        }
    }
}

/// An imported SVG shape with its local `Mesh2D` and world rest center in BoneDry Y-up meters.
#[derive(Debug, Clone)]
pub struct SvgPart {
    pub name: String,
    pub mesh: Mesh2D,
    pub center_world: Vec2,
    pub z_order: i32,
}

fn parse_attr<'a>(tag: &'a str, key: &str) -> Option<&'a str> {
    let bytes = tag.as_bytes();
    let kbytes = key.as_bytes();
    let mut i = 0;
    while i + kbytes.len() + 2 < bytes.len() {
        let prev_ok = i == 0 || bytes[i - 1].is_ascii_whitespace();
        if prev_ok && &bytes[i..i + kbytes.len()] == kbytes {
            let mut j = i + kbytes.len();
            while j < bytes.len() && bytes[j].is_ascii_whitespace() {
                j += 1;
            }
            if j < bytes.len() && bytes[j] == b'=' {
                j += 1;
                while j < bytes.len() && bytes[j].is_ascii_whitespace() {
                    j += 1;
                }
                if j < bytes.len() && (bytes[j] == b'"' || bytes[j] == b'\'') {
                    let quote = bytes[j];
                    let start = j + 1;
                    let mut end = start;
                    while end < bytes.len() && bytes[end] != quote {
                        end += 1;
                    }
                    return Some(&tag[start..end]);
                }
            }
        }
        i += 1;
    }
    None
}

fn parse_color_hex(s: &str) -> Option<[f32; 4]> {
    let s = s.trim();
    if s.eq_ignore_ascii_case("none") || s.eq_ignore_ascii_case("transparent") {
        return None;
    }
    if let Some(hex) = s.strip_prefix('#') {
        if hex.len() == 6 {
            let r = u8::from_str_radix(&hex[0..2], 16).ok()?;
            let g = u8::from_str_radix(&hex[2..4], 16).ok()?;
            let b = u8::from_str_radix(&hex[4..6], 16).ok()?;
            return Some([r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0, 1.0]);
        }
        if hex.len() == 3 {
            let r = u8::from_str_radix(&hex[0..1], 16).ok()? * 17;
            let g = u8::from_str_radix(&hex[1..2], 16).ok()? * 17;
            let b = u8::from_str_radix(&hex[2..3], 16).ok()? * 17;
            return Some([r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0, 1.0]);
        }
    }
    match s.to_ascii_lowercase().as_str() {
        "red" => Some([0.88, 0.24, 0.22, 1.0]),
        "green" => Some([0.22, 0.72, 0.36, 1.0]),
        "blue" => Some([0.22, 0.52, 0.88, 1.0]),
        "orange" => Some([0.92, 0.54, 0.16, 1.0]),
        "yellow" => Some([0.95, 0.82, 0.20, 1.0]),
        "white" => Some([0.96, 0.96, 0.96, 1.0]),
        "black" => Some([0.12, 0.12, 0.14, 1.0]),
        "gray" | "grey" => Some([0.55, 0.58, 0.62, 1.0]),
        _ => None,
    }
}

fn parse_f64_list(s: &str) -> Vec<f64> {
    let mut nums = Vec::new();
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        while i < bytes.len() && !(bytes[i].is_ascii_digit() || bytes[i] == b'-' || bytes[i] == b'+' || bytes[i] == b'.') {
            i += 1;
        }
        if i >= bytes.len() {
            break;
        }
        let start = i;
        if bytes[i] == b'-' || bytes[i] == b'+' {
            i += 1;
        }
        let mut saw_dot = false;
        while i < bytes.len() {
            let b = bytes[i];
            if b.is_ascii_digit() {
                i += 1;
            } else if b == b'.' && !saw_dot {
                saw_dot = true;
                i += 1;
            } else if (b == b'e' || b == b'E') && i > start {
                i += 1;
                if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
                    i += 1;
                }
            } else {
                break;
            }
        }
        if let Ok(v) = s[start..i].parse::<f64>() {
            nums.push(v);
        }
    }
    nums
}

/// 2D affine matrix `[a, b, c, d, e, f]` matching SVG `matrix(a b c d e f)`.
#[derive(Debug, Clone, Copy)]
struct SvgMat([f64; 6]);

impl SvgMat {
    const IDENTITY: Self = Self([1.0, 0.0, 0.0, 1.0, 0.0, 0.0]);

    fn mul(self, rhs: Self) -> Self {
        let [a1, b1, c1, d1, e1, f1] = self.0;
        let [a2, b2, c2, d2, e2, f2] = rhs.0;
        Self([
            a1 * a2 + c1 * b2,
            b1 * a2 + d1 * b2,
            a1 * c2 + c1 * d2,
            b1 * c2 + d1 * d2,
            a1 * e2 + c1 * f2 + e1,
            b1 * e2 + d1 * f2 + f1,
        ])
    }

    fn apply(self, p: Vec2) -> Vec2 {
        let [a, b, c, d, e, f] = self.0;
        Vec2::new(a * p.x + c * p.y + e, b * p.x + d * p.y + f)
    }
}

fn parse_svg_transform(s: &str) -> SvgMat {
    let mut acc = SvgMat::IDENTITY;
    let mut rest = s;
    while let Some(open) = rest.find('(') {
        let name = rest[..open].trim().trim_start_matches(',').trim();
        let after = &rest[open + 1..];
        let Some(close) = after.find(')') else {
            break;
        };
        let args = parse_f64_list(&after[..close]);
        let m = match name {
            "translate" if !args.is_empty() => {
                let tx = args[0];
                let ty = args.get(1).copied().unwrap_or(0.0);
                SvgMat([1.0, 0.0, 0.0, 1.0, tx, ty])
            }
            "scale" if !args.is_empty() => {
                let sx = args[0];
                let sy = args.get(1).copied().unwrap_or(sx);
                SvgMat([sx, 0.0, 0.0, sy, 0.0, 0.0])
            }
            "rotate" if !args.is_empty() => {
                let rad = args[0].to_radians();
                let (s, c) = rad.sin_cos();
                let r = SvgMat([c, s, -s, c, 0.0, 0.0]);
                if args.len() >= 3 {
                    let cx = args[1];
                    let cy = args[2];
                    SvgMat([1.0, 0.0, 0.0, 1.0, cx, cy])
                        .mul(r)
                        .mul(SvgMat([1.0, 0.0, 0.0, 1.0, -cx, -cy]))
                } else {
                    r
                }
            }
            "matrix" if args.len() >= 6 => {
                SvgMat([args[0], args[1], args[2], args[3], args[4], args[5]])
            }
            _ => SvgMat::IDENTITY,
        };
        acc = acc.mul(m);
        rest = &after[close + 1..];
    }
    acc
}

fn parse_style_prop<'a>(style: &'a str, key: &str) -> Option<&'a str> {
    for decl in style.split(';') {
        let mut parts = decl.splitn(2, ':');
        let k = parts.next()?.trim();
        let v = parts.next()?.trim();
        if k.eq_ignore_ascii_case(key) && !v.is_empty() {
            return Some(v);
        }
    }
    None
}

fn resolve_style_attr<'a>(tag: &'a str, key: &str) -> Option<&'a str> {
    if let Some(v) = parse_attr(tag, key) {
        return Some(v);
    }
    parse_attr(tag, "style").and_then(|s| parse_style_prop(s, key))
}

#[derive(Debug, Clone, Copy)]
struct GroupState {
    mat: SvgMat,
    fill: Option<[f32; 4]>,
    stroke: Option<([f32; 4], f64)>,
}

/// Sample an SVG elliptical arc per W3C SVG 1.1 Implementation Notes F.6.5.
#[allow(clippy::too_many_arguments)]
fn sample_svg_arc(
    p0: Vec2,
    p1: Vec2,
    rx_in: f64,
    ry_in: f64,
    x_rot_deg: f64,
    large_arc: bool,
    sweep: bool,
    min_steps: usize,
    out: &mut Vec<Vec2>,
) {
    if (p1 - p0).length_sq() < 1e-12 || rx_in.abs() < 1e-9 || ry_in.abs() < 1e-9 {
        out.push(p1);
        return;
    }
    let mut rx = rx_in.abs();
    let mut ry = ry_in.abs();
    let phi = x_rot_deg.to_radians();
    let (sin_p, cos_p) = phi.sin_cos();

    let dx2 = 0.5 * (p0.x - p1.x);
    let dy2 = 0.5 * (p0.y - p1.y);
    let x1p = cos_p * dx2 + sin_p * dy2;
    let y1p = -sin_p * dx2 + cos_p * dy2;

    // Ensure radii are large enough
    let lambda = (x1p * x1p) / (rx * rx) + (y1p * y1p) / (ry * ry);
    if lambda > 1.0 {
        let s = lambda.sqrt();
        rx *= s;
        ry *= s;
    }

    let rx2 = rx * rx;
    let ry2 = ry * ry;
    let x1p2 = x1p * x1p;
    let y1p2 = y1p * y1p;
    let num = (rx2 * ry2 - rx2 * y1p2 - ry2 * x1p2).max(0.0);
    let den = (rx2 * y1p2 + ry2 * x1p2).max(1e-18);
    let sign = if large_arc == sweep { -1.0 } else { 1.0 };
    let coef = sign * (num / den).sqrt();
    let cxp = coef * (rx * y1p / ry);
    let cyp = coef * (-ry * x1p / rx);

    let cx = cos_p * cxp - sin_p * cyp + 0.5 * (p0.x + p1.x);
    let cy = sin_p * cxp + cos_p * cyp + 0.5 * (p0.y + p1.y);

    let vec_angle = |ux: f64, uy: f64, vx: f64, vy: f64| -> f64 {
        let dot = ux * vx + uy * vy;
        let det = ux * vy - uy * vx;
        det.atan2(dot)
    };

    let ux = (x1p - cxp) / rx;
    let uy = (y1p - cyp) / ry;
    let vx = (-x1p - cxp) / rx;
    let vy = (-y1p - cyp) / ry;

    let theta1 = vec_angle(1.0, 0.0, ux, uy);
    let mut dtheta = vec_angle(ux, uy, vx, vy);
    if !sweep && dtheta > 0.0 {
        dtheta -= 2.0 * PI;
    } else if sweep && dtheta < 0.0 {
        dtheta += 2.0 * PI;
    }

    let segs = min_steps
        .max((dtheta.abs() / (PI / 8.0)).ceil() as usize)
        .clamp(2, 64);
    for s in 1..=segs {
        let a = theta1 + dtheta * (s as f64) / (segs as f64);
        let (sa, ca) = a.sin_cos();
        let ex = rx * ca;
        let ey = ry * sa;
        out.push(Vec2::new(
            cos_p * ex - sin_p * ey + cx,
            sin_p * ex + cos_p * ey + cy,
        ));
    }
}

fn parse_path_d(d: &str, curve_steps: usize) -> Vec<Vec<Vec2>> {
    let mut subpaths: Vec<Vec<Vec2>> = Vec::new();
    let mut pts: Vec<Vec2> = Vec::new();
    let bytes = d.as_bytes();
    let mut i = 0usize;
    let mut cmd = b'M';
    let mut prev_cmd = 0u8;
    let mut cur = Vec2::ZERO;
    let mut start_pt = Vec2::ZERO;
    let mut last_ctrl: Option<Vec2> = None;
    let steps = curve_steps.max(3);

    let skip_sep = |i: &mut usize| {
        while *i < bytes.len() && (bytes[*i].is_ascii_whitespace() || bytes[*i] == b',') {
            *i += 1;
        }
    };
    let read_num = |i: &mut usize| -> Option<f64> {
        skip_sep(i);
        if *i >= bytes.len() {
            return None;
        }
        let st = *i;
        if bytes[*i] == b'+' || bytes[*i] == b'-' {
            *i += 1;
        }
        let mut saw_dot = false;
        while *i < bytes.len() {
            let b = bytes[*i];
            if b.is_ascii_digit() {
                *i += 1;
            } else if b == b'.' && !saw_dot {
                saw_dot = true;
                *i += 1;
            } else if (b == b'e' || b == b'E') && *i > st {
                *i += 1;
                if *i < bytes.len() && (bytes[*i] == b'+' || bytes[*i] == b'-') {
                    *i += 1;
                }
            } else {
                break;
            }
        }
        if *i == st {
            None
        } else {
            d[st..*i].parse::<f64>().ok()
        }
    };
    let read_flag = |i: &mut usize| -> Option<bool> {
        skip_sep(i);
        if *i >= bytes.len() {
            return None;
        }
        match bytes[*i] {
            b'0' => {
                *i += 1;
                Some(false)
            }
            b'1' => {
                *i += 1;
                Some(true)
            }
            _ => None,
        }
    };

    while i < bytes.len() {
        skip_sep(&mut i);
        if i >= bytes.len() {
            break;
        }
        if bytes[i].is_ascii_alphabetic() {
            cmd = bytes[i];
            i += 1;
            if cmd == b'Z' || cmd == b'z' {
                cur = start_pt;
                last_ctrl = None;
                prev_cmd = cmd;
                continue;
            }
        }
        match cmd {
            b'M' | b'm' => {
                let (Some(x), Some(y)) = (read_num(&mut i), read_num(&mut i)) else { break };
                if pts.len() >= 3 {
                    subpaths.push(std::mem::take(&mut pts));
                } else {
                    pts.clear();
                }
                cur = if cmd == b'm' { cur + Vec2::new(x, y) } else { Vec2::new(x, y) };
                start_pt = cur;
                pts.push(cur);
                last_ctrl = None;
                prev_cmd = cmd;
                cmd = if cmd == b'm' { b'l' } else { b'L' };
            }
            b'L' | b'l' => {
                let (Some(x), Some(y)) = (read_num(&mut i), read_num(&mut i)) else { break };
                cur = if cmd == b'l' { cur + Vec2::new(x, y) } else { Vec2::new(x, y) };
                pts.push(cur);
                last_ctrl = None;
                prev_cmd = cmd;
            }
            b'H' | b'h' => {
                let Some(x) = read_num(&mut i) else { break };
                cur.x = if cmd == b'h' { cur.x + x } else { x };
                pts.push(cur);
                last_ctrl = None;
                prev_cmd = cmd;
            }
            b'V' | b'v' => {
                let Some(y) = read_num(&mut i) else { break };
                cur.y = if cmd == b'v' { cur.y + y } else { y };
                pts.push(cur);
                last_ctrl = None;
                prev_cmd = cmd;
            }
            b'C' | b'c' => {
                let (Some(x1), Some(y1), Some(x2), Some(y2), Some(x3), Some(y3)) = (
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                ) else {
                    break;
                };
                let p0 = cur;
                let (p1, p2, p3) = if cmd == b'c' {
                    (p0 + Vec2::new(x1, y1), p0 + Vec2::new(x2, y2), p0 + Vec2::new(x3, y3))
                } else {
                    (Vec2::new(x1, y1), Vec2::new(x2, y2), Vec2::new(x3, y3))
                };
                for s in 1..=steps {
                    let t = (s as f64) / (steps as f64);
                    let u = 1.0 - t;
                    let pt = p0 * (u * u * u)
                        + p1 * (3.0 * u * u * t)
                        + p2 * (3.0 * u * t * t)
                        + p3 * (t * t * t);
                    pts.push(pt);
                }
                last_ctrl = Some(p2);
                cur = p3;
                prev_cmd = cmd;
            }
            b'S' | b's' => {
                let (Some(x2), Some(y2), Some(x3), Some(y3)) = (
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                ) else {
                    break;
                };
                let p0 = cur;
                let p1 = if matches!(prev_cmd, b'C' | b'c' | b'S' | b's') {
                    last_ctrl.map(|c| p0 * 2.0 - c).unwrap_or(p0)
                } else {
                    p0
                };
                let (p2, p3) = if cmd == b's' {
                    (p0 + Vec2::new(x2, y2), p0 + Vec2::new(x3, y3))
                } else {
                    (Vec2::new(x2, y2), Vec2::new(x3, y3))
                };
                for s in 1..=steps {
                    let t = (s as f64) / (steps as f64);
                    let u = 1.0 - t;
                    let pt = p0 * (u * u * u)
                        + p1 * (3.0 * u * u * t)
                        + p2 * (3.0 * u * t * t)
                        + p3 * (t * t * t);
                    pts.push(pt);
                }
                last_ctrl = Some(p2);
                cur = p3;
                prev_cmd = cmd;
            }
            b'Q' | b'q' => {
                let (Some(x1), Some(y1), Some(x2), Some(y2)) = (
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                ) else {
                    break;
                };
                let p0 = cur;
                let (p1, p2) = if cmd == b'q' {
                    (p0 + Vec2::new(x1, y1), p0 + Vec2::new(x2, y2))
                } else {
                    (Vec2::new(x1, y1), Vec2::new(x2, y2))
                };
                for s in 1..=steps {
                    let t = (s as f64) / (steps as f64);
                    let u = 1.0 - t;
                    let pt = p0 * (u * u) + p1 * (2.0 * u * t) + p2 * (t * t);
                    pts.push(pt);
                }
                last_ctrl = Some(p1);
                cur = p2;
                prev_cmd = cmd;
            }
            b'T' | b't' => {
                let (Some(x2), Some(y2)) = (read_num(&mut i), read_num(&mut i)) else {
                    break;
                };
                let p0 = cur;
                let p1 = if matches!(prev_cmd, b'Q' | b'q' | b'T' | b't') {
                    last_ctrl.map(|c| p0 * 2.0 - c).unwrap_or(p0)
                } else {
                    p0
                };
                let p2 = if cmd == b't' {
                    p0 + Vec2::new(x2, y2)
                } else {
                    Vec2::new(x2, y2)
                };
                for s in 1..=steps {
                    let t = (s as f64) / (steps as f64);
                    let u = 1.0 - t;
                    let pt = p0 * (u * u) + p1 * (2.0 * u * t) + p2 * (t * t);
                    pts.push(pt);
                }
                last_ctrl = Some(p1);
                cur = p2;
                prev_cmd = cmd;
            }
            b'A' | b'a' => {
                let (Some(rx), Some(ry), Some(rot), Some(large_arc), Some(sweep), Some(x), Some(y)) = (
                    read_num(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                    read_flag(&mut i),
                    read_flag(&mut i),
                    read_num(&mut i),
                    read_num(&mut i),
                ) else {
                    break;
                };
                let p1 = if cmd == b'a' {
                    cur + Vec2::new(x, y)
                } else {
                    Vec2::new(x, y)
                };
                sample_svg_arc(cur, p1, rx, ry, rot, large_arc, sweep, steps, &mut pts);
                last_ctrl = None;
                cur = p1;
                prev_cmd = cmd;
            }
            _ => {
                // Skip unknown command token safely
                if read_num(&mut i).is_none() {
                    i += 1;
                }
            }
        }
    }
    if pts.len() >= 3 {
        subpaths.push(pts);
    }
    subpaths
}

/// Parse an SVG document into named BoneDry 2D `SvgPart`s in canonical Y-up meters.
///
/// # Errors
/// Returns an error if the SVG contains no valid vector shapes.
pub fn parse_svg_str(svg: &str, opts: &SvgImportOptions) -> Result<Vec<SvgPart>, String> {
    let ppu = opts.ppu.max(1e-3);
    let inv_ppu = 1.0 / ppu;

    let mut view_h = 0.0f64;
    let mut view_ox = 0.0f64;
    let mut view_oy = 0.0f64;
    let mut has_viewbox = false;

    let mut group_stack: Vec<GroupState> = vec![GroupState {
        mat: SvgMat::IDENTITY,
        fill: None,
        stroke: None,
    }];
    let mut parts: Vec<SvgPart> = Vec::new();
    let mut auto_idx = 0usize;

    let mut rest = svg;
    while let Some(lt) = rest.find('<') {
        rest = &rest[lt + 1..];
        let Some(gt) = rest.find('>') else {
            break;
        };
        let raw_tag = rest[..gt].trim();
        rest = &rest[gt + 1..];

        if raw_tag.starts_with("!--") || raw_tag.starts_with('?') || raw_tag.starts_with('!') {
            continue;
        }
        if raw_tag.starts_with("/g") {
            if group_stack.len() > 1 {
                group_stack.pop();
            }
            continue;
        }
        let self_closing = raw_tag.ends_with('/');
        let tag_body = raw_tag.trim_end_matches('/').trim();
        let tag_name = tag_body.split_whitespace().next().unwrap_or("");

        if tag_name == "svg" {
            if let Some(vb) = parse_attr(tag_body, "viewBox") {
                let nums = parse_f64_list(vb);
                if nums.len() >= 4 {
                    view_ox = nums[0];
                    view_oy = nums[1];
                    view_h = nums[3];
                    has_viewbox = true;
                }
            } else if let Some(h_attr) = parse_attr(tag_body, "height") {
                let nums = parse_f64_list(h_attr);
                if let Some(&h) = nums.first() {
                    view_h = h;
                    has_viewbox = true;
                }
            }
            continue;
        }

        if tag_name == "g" {
            let parent = *group_stack.last().unwrap();
            let local_m = parse_attr(tag_body, "transform")
                .map(parse_svg_transform)
                .unwrap_or(SvgMat::IDENTITY);
            let fill = resolve_style_attr(tag_body, "fill")
                .map(parse_color_hex)
                .unwrap_or(parent.fill);
            let stroke = if let Some(stroke_s) = resolve_style_attr(tag_body, "stroke") {
                let sw = resolve_style_attr(tag_body, "stroke-width")
                    .and_then(|s| parse_f64_list(s).first().copied())
                    .unwrap_or(1.0)
                    * inv_ppu;
                parse_color_hex(stroke_s).map(|rgba| (rgba, sw.max(1e-4)))
            } else {
                parent.stroke
            };
            if !self_closing {
                group_stack.push(GroupState {
                    mat: parent.mat.mul(local_m),
                    fill,
                    stroke,
                });
            }
            continue;
        }

        let parent = *group_stack.last().unwrap();
        let elem_m = parse_attr(tag_body, "transform")
            .map(parse_svg_transform)
            .unwrap_or(SvgMat::IDENTITY);
        let total_m = parent.mat.mul(elem_m);

        let raw_subpaths: Vec<Vec<Vec2>> = match tag_name {
            "rect" => {
                let x = parse_attr(tag_body, "x").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
                let y = parse_attr(tag_body, "y").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
                let w = parse_attr(tag_body, "width").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
                let h = parse_attr(tag_body, "height").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
                if w > 0.0 && h > 0.0 {
                    vec![vec![
                        Vec2::new(x, y),
                        Vec2::new(x + w, y),
                        Vec2::new(x + w, y + h),
                        Vec2::new(x, y + h),
                    ]]
                } else {
                    Vec::new()
                }
            }
            "circle" => {
                let cx = parse_attr(tag_body, "cx").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
                let cy = parse_attr(tag_body, "cy").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
                let r = parse_attr(tag_body, "r").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
                if r > 0.0 {
                    let segs = 24usize;
                    vec![(0..segs)
                        .map(|k| {
                            let a = 2.0 * PI * (k as f64) / (segs as f64);
                            Vec2::new(cx + r * a.cos(), cy + r * a.sin())
                        })
                        .collect()]
                } else {
                    Vec::new()
                }
            }
            "ellipse" => {
                let cx = parse_attr(tag_body, "cx").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
                let cy = parse_attr(tag_body, "cy").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
                let rx = parse_attr(tag_body, "rx").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
                let ry = parse_attr(tag_body, "ry").and_then(|s| parse_f64_list(s).first().copied()).unwrap_or(0.0);
                if rx > 0.0 && ry > 0.0 {
                    let segs = 24usize;
                    vec![(0..segs)
                        .map(|k| {
                            let a = 2.0 * PI * (k as f64) / (segs as f64);
                            Vec2::new(cx + rx * a.cos(), cy + ry * a.sin())
                        })
                        .collect()]
                } else {
                    Vec::new()
                }
            }
            "polygon" | "polyline" => parse_attr(tag_body, "points")
                .map(|pstr| {
                    let nums = parse_f64_list(pstr);
                    vec![nums.chunks_exact(2).map(|c| Vec2::new(c[0], c[1])).collect()]
                })
                .unwrap_or_default(),
            "path" => parse_attr(tag_body, "d")
                .map(|d| parse_path_d(d, opts.curve_steps))
                .unwrap_or_default(),
            _ => Vec::new(),
        };

        let multi = raw_subpaths.len() > 1;
        let base_id = parse_attr(tag_body, "id").filter(|s| !s.is_empty());

        for (sp_idx, svg_pts) in raw_subpaths.into_iter().enumerate() {
            if svg_pts.len() < 3 {
                continue;
            }

            // Apply SVG affine matrix and flip Y-down into BoneDry Y-up meters
            let world_pts: Vec<Vec2> = svg_pts
                .into_iter()
                .map(|p| {
                    let q = total_m.apply(p);
                    let x = (q.x - view_ox) * inv_ppu;
                    let y = if has_viewbox {
                        (view_h - (q.y - view_oy)) * inv_ppu
                    } else {
                        -q.y * inv_ppu
                    };
                    Vec2::new(x, y)
                })
                .collect();

            // Center vertices around AABB center so link rest_world sits cleanly at the shape center
            let mut min_p = Vec2::splat(f64::INFINITY);
            let mut max_p = Vec2::splat(f64::NEG_INFINITY);
            for &p in &world_pts {
                min_p = min_p.min(p);
                max_p = max_p.max(p);
            }
            let center = (min_p + max_p) * 0.5;
            let local_pts: Vec<Vec2> = world_pts.iter().map(|&p| p - center).collect();

            let name = if let Some(id) = base_id {
                if multi {
                    format!("{id}_{}", sp_idx + 1)
                } else {
                    id.to_owned()
                }
            } else {
                auto_idx += 1;
                format!("svg_part_{auto_idx}")
            };

            let mut mesh = if let Some(edge) = opts.refine_edge {
                Mesh2D::make_polygon_refined(&name, &local_pts, edge)
            } else {
                Mesh2D::make_polygon(&name, &local_pts)
            };
            if mesh.indices.is_empty() {
                continue;
            }

            // Inherit group fill/stroke, overridden by element attributes or inline CSS style
            if let Some(rgba) = parent.fill {
                mesh.style.fill = rgba;
            }
            if let Some(fill_s) = resolve_style_attr(tag_body, "fill") {
                if let Some(rgba) = parse_color_hex(fill_s) {
                    mesh.style.fill = rgba;
                }
            }
            if let Some(st) = parent.stroke {
                mesh.style.stroke = Some(st);
            }
            if let Some(stroke_s) = resolve_style_attr(tag_body, "stroke") {
                let sw = resolve_style_attr(tag_body, "stroke-width")
                    .and_then(|s| parse_f64_list(s).first().copied())
                    .unwrap_or(1.0)
                    * inv_ppu;
                if let Some(rgba) = parse_color_hex(stroke_s) {
                    mesh.style.stroke = Some((rgba, sw.max(1e-4)));
                } else {
                    mesh.style.stroke = None;
                }
            }

            let z_order = parts.len() as i32;
            parts.push(SvgPart {
                name,
                mesh,
                center_world: center,
                z_order,
            });
        }
    }

    if parts.is_empty() {
        return Err("SVG document contained no valid closed 2D vector shapes".into());
    }
    Ok(parts)
}
