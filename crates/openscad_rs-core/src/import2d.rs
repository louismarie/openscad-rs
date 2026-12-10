//! Pure-Rust ASCII DXF and SVG 2D importers producing [`Geometry2D`] contours
//! ready for `linear_extrude()`, `rotate_extrude()`, `offset()`, and SVG export.

use crate::error::{ScadError, ScadResult};
use crate::geom2d::union_2d_polygons;
use crate::math::{deg_to_rad, Vec2};
use crate::primitives::{fragments_for_radius, ring_signed_area, Geometry2D, Polygon2D};
use std::collections::BTreeMap;
use std::f64::consts::PI;

const MAX_DXF_ENTITIES: usize = 50_000;
const MAX_SVG_ELEMENTS: usize = 50_000;
const MAX_2D_POINTS: usize = 200_000;

/// 2D affine matrix `[a, b, c, d, e, f]` where:
/// `x' = a * x + c * y + e`, `y' = b * x + d * y + f`.
#[derive(Debug, Clone, Copy)]
struct Affine2D {
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    e: f64,
    f: f64,
}

impl Affine2D {
    fn identity() -> Self {
        Self {
            a: 1.0,
            b: 0.0,
            c: 0.0,
            d: 1.0,
            e: 0.0,
            f: 0.0,
        }
    }

    fn mul(self, rhs: Self) -> Self {
        Self {
            a: self.a * rhs.a + self.c * rhs.b,
            b: self.b * rhs.a + self.d * rhs.b,
            c: self.a * rhs.c + self.c * rhs.d,
            d: self.b * rhs.c + self.d * rhs.d,
            e: self.a * rhs.e + self.c * rhs.f + self.e,
            f: self.b * rhs.e + self.d * rhs.f + self.f,
        }
    }

    fn apply(self, p: Vec2) -> Vec2 {
        Vec2(
            self.a * p.0 + self.c * p.1 + self.e,
            self.b * p.0 + self.d * p.1 + self.f,
        )
    }

    fn max_scale(self) -> f64 {
        let sx = self.a.hypot(self.b);
        let sy = self.c.hypot(self.d);
        sx.max(sy).max(1e-6)
    }
}

/// Center a [`Geometry2D`] around the origin `(0, 0)` based on its axis-aligned bounding box.
pub fn center_geometry_2d(geom: &mut Geometry2D) {
    let Some((min_x, min_y, max_x, max_y)) = geom.bbox() else {
        return;
    };
    let cx = 0.5 * (min_x + max_x);
    let cy = 0.5 * (min_y + max_y);
    for poly in &mut geom.polygons {
        for p in &mut poly.outer {
            p.0 -= cx;
            p.1 -= cy;
        }
        for h in &mut poly.holes {
            for p in h {
                p.0 -= cx;
                p.1 -= cy;
            }
        }
    }
}

/// Apply OpenSCAD's DXF `origin` and `scale` transformation: `p' = (p - origin) * scale`.
pub fn transform_geometry_2d(geom: &mut Geometry2D, origin: Vec2, scale: f64) {
    if !scale.is_finite() || scale.abs() < 1e-15 {
        return;
    }
    let flip = scale < 0.0;
    for poly in &mut geom.polygons {
        for p in &mut poly.outer {
            p.0 = (p.0 - origin.0) * scale;
            p.1 = (p.1 - origin.1) * scale;
        }
        if flip {
            poly.outer.reverse();
        }
        for h in &mut poly.holes {
            for p in h.iter_mut() {
                p.0 = (p.0 - origin.0) * scale;
                p.1 = (p.1 - origin.1) * scale;
            }
            if flip {
                h.reverse();
            }
        }
    }
}

// ============================================================================
// ASCII DXF 2D Importer
// ============================================================================

/// Import 2D entities from an ASCII DXF byte buffer into closed [`Geometry2D`] contours.
///
/// Supports `LINE`, `LWPOLYLINE`, `POLYLINE`/`VERTEX`/`SEQEND`, `CIRCLE`, `ARC`, `RECT`, and
/// `SOLID`, with optional `layer` filtering, bulge arc expansion, open-segment contour chaining,
/// and automatic even-odd outer/hole classification.
pub fn import_dxf(
    bytes: &[u8],
    layer_filter: Option<&str>,
    fn_val: f64,
    fa: f64,
    fs: f64,
) -> ScadResult<Geometry2D> {
    let text = std::str::from_utf8(bytes)
        .map_err(|_| ScadError::ExportError("DXF file is not valid UTF-8 ASCII".to_string()))?;

    let mut pairs: Vec<(i32, &str)> = Vec::new();
    let mut lines = text.lines();
    while let Some(code_line) = lines.next() {
        let trimmed_code = code_line.trim();
        if trimmed_code.is_empty() {
            continue;
        }
        let Ok(code) = trimmed_code.parse::<i32>() else {
            return Err(ScadError::ExportError(format!(
                "invalid DXF group code '{trimmed_code}'"
            )));
        };
        let Some(val_line) = lines.next() else {
            break;
        };
        pairs.push((code, val_line.trim()));
    }

    if pairs.is_empty() {
        return Ok(Geometry2D::empty());
    }

    // Locate the ENTITIES section if present; otherwise scan from the start.
    let mut start_idx = 0usize;
    let mut end_idx = pairs.len();
    for i in 0..pairs.len() {
        if let (Some(&(0, "SECTION")), Some(&(2, name))) = (pairs.get(i), pairs.get(i + 1)) {
            if name.eq_ignore_ascii_case("ENTITIES") {
                start_idx = i + 2;
                for j in start_idx..pairs.len() {
                    if matches!(pairs.get(j), Some(&(0, "ENDSEC" | "EOF"))) {
                        end_idx = j;
                        break;
                    }
                }
                break;
            }
        }
    }

    let mut closed_rings: Vec<Vec<Vec2>> = Vec::new();
    let mut open_segments: Vec<(Vec2, Vec2)> = Vec::new();
    let mut total_pts = 0usize;
    let mut entity_count = 0usize;

    let mut i = start_idx;
    while i < end_idx {
        let Some(&(code, val)) = pairs.get(i) else {
            break;
        };
        if code != 0 {
            i += 1;
            continue;
        }
        if val.eq_ignore_ascii_case("ENDSEC") || val.eq_ignore_ascii_case("EOF") {
            break;
        }

        entity_count += 1;
        if entity_count > MAX_DXF_ENTITIES {
            return Err(ScadError::LimitExceeded(
                "DXF entity count limit exceeded".to_string(),
            ));
        }

        let entity_type = val.to_ascii_uppercase();
        let mut j = i + 1;
        while j < end_idx && !matches!(pairs.get(j), Some(&(0, _))) {
            j += 1;
        }
        let record = pairs.get((i + 1)..j).unwrap_or(&[]);

        if entity_type == "POLYLINE" {
            let mut poly_layer: Option<&str> = None;
            let mut flags = 0i32;
            for &(c, v) in record {
                match c {
                    8 => poly_layer = Some(v),
                    70 => flags = v.parse().unwrap_or(0),
                    _ => {}
                }
            }
            let mut verts: Vec<(Vec2, f64)> = Vec::new();
            let mut k = j;
            while k < end_idx {
                if let Some(&(0, sub_name)) = pairs.get(k) {
                    if sub_name.eq_ignore_ascii_case("SEQEND") {
                        let mut m = k + 1;
                        while m < end_idx && !matches!(pairs.get(m), Some(&(0, _))) {
                            m += 1;
                        }
                        k = m;
                        break;
                    }
                    if sub_name.eq_ignore_ascii_case("VERTEX") {
                        let mut m = k + 1;
                        let mut vx = 0.0;
                        let mut vy = 0.0;
                        let mut bulge = 0.0;
                        while m < end_idx && !matches!(pairs.get(m), Some(&(0, _))) {
                            if let Some(&(vc, vv)) = pairs.get(m) {
                                match vc {
                                    10 => vx = parse_finite_f64(vv).unwrap_or(vx),
                                    20 => vy = parse_finite_f64(vv).unwrap_or(vy),
                                    42 => bulge = parse_finite_f64(vv).unwrap_or(0.0),
                                    _ => {}
                                }
                            }
                            m += 1;
                        }
                        verts.push((Vec2(vx, vy), bulge));
                        k = m;
                        continue;
                    }
                    break;
                } else {
                    k += 1;
                }
            }
            if layer_matches(poly_layer, layer_filter) {
                emit_dxf_polyline(
                    &verts,
                    (flags & 1) != 0,
                    fn_val,
                    fa,
                    fs,
                    &mut closed_rings,
                    &mut open_segments,
                    &mut total_pts,
                )?;
            }
            i = k;
            continue;
        }

        let mut layer: Option<&str> = None;
        for &(c, v) in record {
            if c == 8 {
                layer = Some(v);
            }
        }
        if !layer_matches(layer, layer_filter) {
            i = j;
            continue;
        }

        match entity_type.as_str() {
            "LINE" => {
                let (mut x1, mut y1, mut x2, mut y2) = (0.0, 0.0, 0.0, 0.0);
                let (mut has1, mut has2) = (false, false);
                for &(c, v) in record {
                    match c {
                        10 => {
                            x1 = parse_finite_f64(v).unwrap_or(x1);
                            has1 = true;
                        }
                        20 => y1 = parse_finite_f64(v).unwrap_or(y1),
                        11 => {
                            x2 = parse_finite_f64(v).unwrap_or(x2);
                            has2 = true;
                        }
                        21 => y2 = parse_finite_f64(v).unwrap_or(y2),
                        _ => {}
                    }
                }
                if has1 && has2 && (x2 - x1).hypot(y2 - y1) > 1e-9 {
                    bump_points(&mut total_pts, 2)?;
                    open_segments.push((Vec2(x1, y1), Vec2(x2, y2)));
                }
            }
            "LWPOLYLINE" => {
                let mut flags = 0i32;
                let mut verts: Vec<(Vec2, f64)> = Vec::new();
                let mut cur_x: Option<f64> = None;
                let mut cur_y: Option<f64> = None;
                for &(c, v) in record {
                    match c {
                        70 => flags = v.parse().unwrap_or(0),
                        10 => {
                            if let (Some(x), Some(y)) = (cur_x.take(), cur_y.take()) {
                                verts.push((Vec2(x, y), 0.0));
                            }
                            cur_x = parse_finite_f64(v);
                            cur_y = Some(0.0);
                        }
                        20 => {
                            cur_y = parse_finite_f64(v);
                            if let (Some(x), Some(y)) = (cur_x.take(), cur_y.take()) {
                                verts.push((Vec2(x, y), 0.0));
                            }
                        }
                        42 => {
                            if let Some(b) = parse_finite_f64(v) {
                                if let Some(last) = verts.last_mut() {
                                    last.1 = b;
                                }
                            }
                        }
                        _ => {}
                    }
                }
                if let (Some(x), Some(y)) = (cur_x, cur_y) {
                    verts.push((Vec2(x, y), 0.0));
                }
                emit_dxf_polyline(
                    &verts,
                    (flags & 1) != 0,
                    fn_val,
                    fa,
                    fs,
                    &mut closed_rings,
                    &mut open_segments,
                    &mut total_pts,
                )?;
            }
            "CIRCLE" => {
                let (mut cx, mut cy, mut r) = (0.0, 0.0, 0.0);
                for &(c, v) in record {
                    match c {
                        10 => cx = parse_finite_f64(v).unwrap_or(cx),
                        20 => cy = parse_finite_f64(v).unwrap_or(cy),
                        40 => r = parse_finite_f64(v).unwrap_or(r),
                        _ => {}
                    }
                }
                if r > 1e-9 && r.is_finite() {
                    let seg = fragments_for_radius(r, fn_val, fa, fs);
                    bump_points(&mut total_pts, seg)?;
                    let mut ring = Vec::with_capacity(seg);
                    for s in 0..seg {
                        let a = 2.0 * PI * (s as f64) / (seg as f64);
                        let (sa, ca) = a.sin_cos();
                        ring.push(Vec2(cx + r * ca, cy + r * sa));
                    }
                    closed_rings.push(ring);
                }
            }
            "ARC" => {
                let (mut cx, mut cy, mut r, mut a0, mut a1) = (0.0, 0.0, 0.0, 0.0, 0.0);
                for &(c, v) in record {
                    match c {
                        10 => cx = parse_finite_f64(v).unwrap_or(cx),
                        20 => cy = parse_finite_f64(v).unwrap_or(cy),
                        40 => r = parse_finite_f64(v).unwrap_or(r),
                        50 => a0 = parse_finite_f64(v).unwrap_or(a0),
                        51 => a1 = parse_finite_f64(v).unwrap_or(a1),
                        _ => {}
                    }
                }
                if r > 1e-9 && r.is_finite() {
                    let mut span = a1 - a0;
                    while span <= 0.0 {
                        span += 360.0;
                    }
                    let full_seg = fragments_for_radius(r, fn_val, fa, fs);
                    let steps =
                        ((full_seg as f64) * span / 360.0).ceil().clamp(1.0, 512.0) as usize;
                    bump_points(&mut total_pts, steps + 1)?;
                    let mut prev = {
                        let (s, c) = deg_to_rad(a0).sin_cos();
                        Vec2(cx + r * c, cy + r * s)
                    };
                    for k in 1..=steps {
                        let deg = a0 + span * (k as f64) / (steps as f64);
                        let (s, c) = deg_to_rad(deg).sin_cos();
                        let cur = Vec2(cx + r * c, cy + r * s);
                        if (cur.0 - prev.0).hypot(cur.1 - prev.1) > 1e-9 {
                            open_segments.push((prev, cur));
                        }
                        prev = cur;
                    }
                }
            }
            "RECT" => {
                let (mut x1, mut y1) = (0.0, 0.0);
                let (mut x2, mut y2) = (None, None);
                let (mut w, mut h) = (None, None);
                for &(c, v) in record {
                    match c {
                        10 => x1 = parse_finite_f64(v).unwrap_or(x1),
                        20 => y1 = parse_finite_f64(v).unwrap_or(y1),
                        11 => x2 = parse_finite_f64(v),
                        21 => y2 = parse_finite_f64(v),
                        40 => w = parse_finite_f64(v),
                        41 => h = parse_finite_f64(v),
                        _ => {}
                    }
                }
                let (rx2, ry2) = if let (Some(px2), Some(py2)) = (x2, y2) {
                    (px2, py2)
                } else if let (Some(rw), Some(rh)) = (w, h) {
                    (x1 + rw, y1 + rh)
                } else {
                    (x1, y1)
                };
                if (rx2 - x1).abs() > 1e-9 && (ry2 - y1).abs() > 1e-9 {
                    bump_points(&mut total_pts, 4)?;
                    let (lo_x, hi_x) = (x1.min(rx2), x1.max(rx2));
                    let (lo_y, hi_y) = (y1.min(ry2), y1.max(ry2));
                    closed_rings.push(vec![
                        Vec2(lo_x, lo_y),
                        Vec2(hi_x, lo_y),
                        Vec2(hi_x, hi_y),
                        Vec2(lo_x, hi_y),
                    ]);
                }
            }
            "SOLID" => {
                let mut pts = [Vec2(0.0, 0.0); 4];
                let mut has = [false; 4];
                for &(c, v) in record {
                    match c {
                        10 => {
                            pts[0].0 = parse_finite_f64(v).unwrap_or(0.0);
                            has[0] = true;
                        }
                        20 => pts[0].1 = parse_finite_f64(v).unwrap_or(0.0),
                        11 => {
                            pts[1].0 = parse_finite_f64(v).unwrap_or(0.0);
                            has[1] = true;
                        }
                        21 => pts[1].1 = parse_finite_f64(v).unwrap_or(0.0),
                        12 => {
                            pts[2].0 = parse_finite_f64(v).unwrap_or(0.0);
                            has[2] = true;
                        }
                        22 => pts[2].1 = parse_finite_f64(v).unwrap_or(0.0),
                        13 => {
                            pts[3].0 = parse_finite_f64(v).unwrap_or(0.0);
                            has[3] = true;
                        }
                        23 => pts[3].1 = parse_finite_f64(v).unwrap_or(0.0),
                        _ => {}
                    }
                }
                if has[0] && has[1] && has[2] {
                    let mut ring = vec![pts[0], pts[1], pts[3], pts[2]];
                    if !has[3] {
                        ring = vec![pts[0], pts[1], pts[2]];
                    }
                    bump_points(&mut total_pts, ring.len())?;
                    closed_rings.push(ring);
                }
            }
            "ELLIPSE" => {
                let (mut cx, mut cy, mut mx, mut my) = (0.0, 0.0, 0.0, 0.0);
                let (mut ratio, mut t0, mut t1) = (1.0, 0.0, 2.0 * PI);
                for &(c, v) in record {
                    match c {
                        10 => cx = parse_finite_f64(v).unwrap_or(cx),
                        20 => cy = parse_finite_f64(v).unwrap_or(cy),
                        11 => mx = parse_finite_f64(v).unwrap_or(mx),
                        21 => my = parse_finite_f64(v).unwrap_or(my),
                        40 => ratio = parse_finite_f64(v).unwrap_or(ratio),
                        41 => t0 = parse_finite_f64(v).unwrap_or(t0),
                        42 => t1 = parse_finite_f64(v).unwrap_or(t1),
                        _ => {}
                    }
                }
                let rx = mx.hypot(my);
                let ry = rx * ratio.abs();
                if rx > 1e-9 && ry > 1e-9 && rx.is_finite() && ry.is_finite() {
                    let rot = my.atan2(mx);
                    let (sin_r, cos_r) = rot.sin_cos();
                    let mut span = t1 - t0;
                    if span <= 1e-9 {
                        span += 2.0 * PI;
                    }
                    let full_seg = fragments_for_radius(rx.max(ry), fn_val, fa, fs);
                    let is_full = span >= 2.0 * PI - 1e-4;
                    if is_full {
                        bump_points(&mut total_pts, full_seg)?;
                        let mut ring = Vec::with_capacity(full_seg);
                        for k in 0..full_seg {
                            let ang = 2.0 * PI * (k as f64) / (full_seg as f64);
                            let (sa, ca) = ang.sin_cos();
                            let lx = rx * ca;
                            let ly = ry * sa;
                            ring.push(Vec2(
                                cx + cos_r * lx - sin_r * ly,
                                cy + sin_r * lx + cos_r * ly,
                            ));
                        }
                        closed_rings.push(ring);
                    } else {
                        let steps = ((full_seg as f64) * span / (2.0 * PI))
                            .ceil()
                            .clamp(2.0, 512.0) as usize;
                        bump_points(&mut total_pts, steps + 1)?;
                        let eval_pt = |ang: f64| -> Vec2 {
                            let (sa, ca) = ang.sin_cos();
                            let lx = rx * ca;
                            let ly = ry * sa;
                            Vec2(cx + cos_r * lx - sin_r * ly, cy + sin_r * lx + cos_r * ly)
                        };
                        let mut prev = eval_pt(t0);
                        for k in 1..=steps {
                            let cur = eval_pt(t0 + span * (k as f64) / (steps as f64));
                            if (cur.0 - prev.0).hypot(cur.1 - prev.1) > 1e-9 {
                                open_segments.push((prev, cur));
                            }
                            prev = cur;
                        }
                    }
                }
            }
            _ => {}
        }

        i = j;
    }

    if !open_segments.is_empty() {
        closed_rings.extend(chain_open_segments_into_loops(&open_segments));
    }

    Ok(classify_rings_even_odd(closed_rings))
}

fn layer_matches(entity_layer: Option<&str>, filter: Option<&str>) -> bool {
    match filter {
        None | Some("") => true,
        Some(want) => entity_layer.is_some_and(|l| l == want),
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_dxf_polyline(
    verts: &[(Vec2, f64)],
    closed_flag: bool,
    fn_val: f64,
    fa: f64,
    fs: f64,
    closed_rings: &mut Vec<Vec<Vec2>>,
    open_segments: &mut Vec<(Vec2, Vec2)>,
    total_pts: &mut usize,
) -> ScadResult<()> {
    if verts.len() < 2 {
        return Ok(());
    }
    let endpoints_touch = match (verts.first(), verts.last()) {
        (Some(&(a, _)), Some(&(b, _))) => (a.0 - b.0).hypot(a.1 - b.1) < 1e-4,
        _ => false,
    };
    let is_closed = closed_flag || (verts.len() >= 3 && endpoints_touch);
    let seg_count = if closed_flag {
        verts.len()
    } else {
        verts.len().saturating_sub(1)
    };

    let mut expanded: Vec<Vec2> = Vec::with_capacity(verts.len());
    for idx in 0..seg_count {
        let Some(&(p0, bulge)) = verts.get(idx) else {
            continue;
        };
        let Some(&(p1, _)) = verts.get((idx + 1) % verts.len()) else {
            continue;
        };
        if expanded.is_empty() {
            expanded.push(p0);
        }
        if bulge.abs() > 1e-9 && (p1.0 - p0.0).hypot(p1.1 - p0.1) > 1e-9 {
            let arc_pts = sample_dxf_bulge(p0, p1, bulge, fn_val, fa, fs);
            bump_points(total_pts, arc_pts.len())?;
            expanded.extend(arc_pts);
        } else {
            bump_points(total_pts, 1)?;
            expanded.push(p1);
        }
    }

    if is_closed {
        closed_rings.push(expanded);
    } else {
        for w in expanded.windows(2) {
            if let (Some(&a), Some(&b)) = (w.first(), w.get(1)) {
                if (b.0 - a.0).hypot(b.1 - a.1) > 1e-9 {
                    open_segments.push((a, b));
                }
            }
        }
    }
    Ok(())
}

/// Sample intermediate points (plus `p1`) along a DXF bulge arc from `p0` to `p1`.
fn sample_dxf_bulge(p0: Vec2, p1: Vec2, bulge: f64, fn_val: f64, fa: f64, fs: f64) -> Vec<Vec2> {
    let dx = p1.0 - p0.0;
    let dy = p1.1 - p0.1;
    let chord = dx.hypot(dy);
    if chord < 1e-9 {
        return vec![p1];
    }
    let theta = 4.0 * bulge.atan();
    let half_sin = (theta / 2.0).sin();
    if half_sin.abs() < 1e-9 {
        return vec![p1];
    }
    let r = (chord / (2.0 * half_sin)).abs();
    let d_center = chord * (1.0 - bulge * bulge) / (4.0 * bulge);
    let mid_x = 0.5 * (p0.0 + p1.0);
    let mid_y = 0.5 * (p0.1 + p1.1);
    let nx = -dy / chord;
    let ny = dx / chord;
    let cx = mid_x + nx * d_center;
    let cy = mid_y + ny * d_center;

    let a0 = (p0.1 - cy).atan2(p0.0 - cx);
    let full_seg = fragments_for_radius(r, fn_val, fa, fs);
    let steps = ((full_seg as f64) * theta.abs() / (2.0 * PI))
        .ceil()
        .clamp(2.0, 256.0) as usize;
    let mut out = Vec::with_capacity(steps);
    for k in 1..steps {
        let ang = a0 + theta * (k as f64) / (steps as f64);
        let (s, c) = ang.sin_cos();
        out.push(Vec2(cx + r * c, cy + r * s));
    }
    out.push(p1);
    out
}

/// Chain unordered open 2D segments (`LINE`, `ARC`, open polylines) into closed polygon loops.
fn chain_open_segments_into_loops(segments: &[(Vec2, Vec2)]) -> Vec<Vec<Vec2>> {
    const SNAP_SCALE: f64 = 10_000.0; // 1e-4 mm endpoint tolerance
    let snap = |p: Vec2| -> (i64, i64) {
        (
            (p.0 * SNAP_SCALE).round().clamp(-9e15, 9e15) as i64,
            (p.1 * SNAP_SCALE).round().clamp(-9e15, 9e15) as i64,
        )
    };

    let mut adj: BTreeMap<(i64, i64), Vec<usize>> = BTreeMap::new();
    for (idx, &(a, b)) in segments.iter().enumerate() {
        let ka = snap(a);
        let kb = snap(b);
        if ka == kb {
            continue;
        }
        adj.entry(ka).or_default().push(idx);
        adj.entry(kb).or_default().push(idx);
    }

    let mut used = vec![false; segments.len()];
    let mut loops: Vec<Vec<Vec2>> = Vec::new();

    for start_idx in 0..segments.len() {
        if used.get(start_idx).copied().unwrap_or(true) {
            continue;
        }
        let Some(&(sa, sb)) = segments.get(start_idx) else {
            continue;
        };
        let start_key = snap(sa);
        let mut cur_pt = sb;
        let mut cur_key = snap(sb);
        if start_key == cur_key {
            continue;
        }
        if let Some(slot) = used.get_mut(start_idx) {
            *slot = true;
        }

        let mut ring = vec![sa];
        let max_hops = segments.len() + 2;
        let mut closed = false;

        for _ in 0..max_hops {
            if cur_key == start_key {
                closed = true;
                break;
            }
            ring.push(cur_pt);

            let Some(cands) = adj.get(&cur_key) else {
                break;
            };
            let mut next_choice: Option<(usize, Vec2)> = None;
            for &ci in cands {
                if used.get(ci).copied().unwrap_or(true) {
                    continue;
                }
                if let Some(&(ca, cb)) = segments.get(ci) {
                    if snap(ca) == cur_key {
                        next_choice = Some((ci, cb));
                        break;
                    } else if snap(cb) == cur_key {
                        next_choice = Some((ci, ca));
                        break;
                    }
                }
            }
            let Some((ni, next_pt)) = next_choice else {
                break;
            };
            if let Some(slot) = used.get_mut(ni) {
                *slot = true;
            }
            cur_pt = next_pt;
            cur_key = snap(next_pt);
        }

        if closed && ring.len() >= 3 && ring_signed_area(&ring).abs() > 1e-8 {
            loops.push(ring);
        }
    }

    loops
}

// ============================================================================
// SVG 2D Importer
// ============================================================================

/// Import 2D shapes and paths from an SVG byte buffer into [`Geometry2D`] contours
/// matching OpenSCAD's viewport scaling and Y-up orientation.
///
/// Supports `<rect>` (including rounded `rx`/`ry`), `<circle>`, `<ellipse>`, `<polygon>`,
/// `<polyline>`, `<path d="M L H V C S Q T A Z">`, `<g transform="...">`, and element transforms.
pub fn import_svg(
    bytes: &[u8],
    center: bool,
    dpi: f64,
    fn_val: f64,
    fa: f64,
    fs: f64,
) -> ScadResult<Geometry2D> {
    let text = std::str::from_utf8(bytes)
        .map_err(|_| ScadError::ExportError("SVG file is not valid UTF-8".to_string()))?;
    let effective_dpi = if dpi.is_finite() && dpi > 0.0 {
        dpi
    } else {
        72.0
    };

    let mut pos = 0usize;
    let raw = text.as_bytes();
    let len = raw.len();

    let mut svg_width_mm: Option<f64> = None;
    let mut svg_height_mm: Option<f64> = None;
    let mut svg_viewbox: Option<[f64; 4]> = None;

    let mut transform_stack: Vec<Affine2D> = vec![Affine2D::identity()];
    let mut skip_stack: Vec<bool> = vec![false];
    // Each SVG shape element keeps its own subpath group so even-odd holes apply within a
    // single `<path>`, while distinct SVG elements union (matching upstream OpenSCAD).
    let mut elem_groups: Vec<Vec<Vec<Vec2>>> = Vec::new();
    let mut total_pts = 0usize;
    let mut elem_count = 0usize;

    while pos < len {
        // Seek next '<'
        while pos < len && raw.get(pos) != Some(&b'<') {
            pos += 1;
        }
        if pos >= len {
            break;
        }
        // Comments `<!-- ... -->`
        if text.get(pos..).is_some_and(|s| s.starts_with("<!--")) {
            if let Some(end_rel) = text.get((pos + 4)..).and_then(|s| s.find("-->")) {
                pos = pos + 4 + end_rel + 3;
                continue;
            } else {
                break;
            }
        }
        // Processing instructions `<? ... ?>` or declarations `<! ... >`
        if text
            .get(pos..)
            .is_some_and(|s| s.starts_with("<?") || s.starts_with("<!"))
        {
            if let Some(end_rel) = text.get((pos + 2)..).and_then(|s| s.find('>')) {
                pos = pos + 2 + end_rel + 1;
                continue;
            } else {
                break;
            }
        }

        // Find matching '>' outside quotes.
        let tag_start = pos + 1;
        let mut cur = tag_start;
        let mut quote: Option<u8> = None;
        while cur < len {
            let Some(&b) = raw.get(cur) else {
                break;
            };
            if let Some(q) = quote {
                if b == q {
                    quote = None;
                }
            } else if b == b'"' || b == b'\'' {
                quote = Some(b);
            } else if b == b'>' {
                break;
            }
            cur += 1;
        }
        if cur >= len {
            break;
        }
        let inner = text.get(tag_start..cur).unwrap_or("").trim();
        pos = cur + 1;

        if inner.is_empty() {
            continue;
        }
        if inner.starts_with('/') {
            if transform_stack.len() > 1 {
                transform_stack.pop();
            }
            if skip_stack.len() > 1 {
                skip_stack.pop();
            }
            continue;
        }

        elem_count += 1;
        if elem_count > MAX_SVG_ELEMENTS {
            return Err(ScadError::LimitExceeded(
                "SVG element count limit exceeded".to_string(),
            ));
        }

        let self_closing = inner.ends_with('/');
        let body = inner.trim_end_matches('/').trim();
        let (tag_raw, attrs) = parse_xml_tag_and_attrs(body);
        // Strip optional XML namespace prefix (e.g. `svg:rect` -> `rect`)
        let tag = tag_raw
            .rsplit_once(':')
            .map_or(tag_raw, |(_, local)| local)
            .to_ascii_lowercase();

        let parent_xform = transform_stack
            .last()
            .copied()
            .unwrap_or_else(Affine2D::identity);
        let parent_skip = skip_stack.last().copied().unwrap_or(false);
        let is_non_rendered_tag = matches!(
            tag.as_str(),
            "defs"
                | "clippath"
                | "mask"
                | "symbol"
                | "title"
                | "desc"
                | "metadata"
                | "style"
                | "pattern"
                | "marker"
        );
        let is_display_none = attrs
            .get("display")
            .is_some_and(|v| v.trim().eq_ignore_ascii_case("none"));
        let skip_here = parent_skip || is_non_rendered_tag || is_display_none;
        let local_xform = attrs
            .get("transform")
            .map(|t| parse_svg_transform(t))
            .unwrap_or_else(Affine2D::identity);
        let xform = parent_xform.mul(local_xform);

        if tag == "svg" {
            if svg_width_mm.is_none() {
                svg_width_mm = attrs
                    .get("width")
                    .and_then(|s| parse_svg_length_mm(s, effective_dpi));
            }
            if svg_height_mm.is_none() {
                svg_height_mm = attrs
                    .get("height")
                    .and_then(|s| parse_svg_length_mm(s, effective_dpi));
            }
            if svg_viewbox.is_none() {
                svg_viewbox = attrs.get("viewBox").and_then(|s| parse_svg_viewbox(s));
            }
        } else if !skip_here {
            let mut local_rings: Vec<Vec<Vec2>> = Vec::new();
            match tag.as_str() {
                "rect" => {
                    let x = attr_f64(&attrs, "x").unwrap_or(0.0);
                    let y = attr_f64(&attrs, "y").unwrap_or(0.0);
                    let w = attr_f64(&attrs, "width").unwrap_or(0.0);
                    let h = attr_f64(&attrs, "height").unwrap_or(0.0);
                    let rx_opt = attr_f64(&attrs, "rx");
                    let ry_opt = attr_f64(&attrs, "ry");
                    let (rx, ry) = match (rx_opt, ry_opt) {
                        (Some(rx), Some(ry)) => {
                            (rx.max(0.0).min(w / 2.0), ry.max(0.0).min(h / 2.0))
                        }
                        (Some(rx), None) => {
                            let r = rx.max(0.0);
                            (r.min(w / 2.0), r.min(h / 2.0))
                        }
                        (None, Some(ry)) => {
                            let r = ry.max(0.0);
                            (r.min(w / 2.0), r.min(h / 2.0))
                        }
                        (None, None) => (0.0, 0.0),
                    };
                    if w > 1e-9 && h > 1e-9 {
                        if rx > 1e-9 || ry > 1e-9 {
                            let r_eff = rx.max(ry) * xform.max_scale();
                            let seg = (fragments_for_radius(r_eff, fn_val, fa, fs) / 4).max(2);
                            bump_points(&mut total_pts, seg * 4 + 4)?;
                            let mut pts = Vec::with_capacity(seg * 4 + 4);
                            // 4 corners in SVG space (clockwise around rect)
                            let corners = [
                                (x + w - rx, y + ry, -PI / 2.0, 0.0),
                                (x + w - rx, y + h - ry, 0.0, PI / 2.0),
                                (x + rx, y + h - ry, PI / 2.0, PI),
                                (x + rx, y + ry, PI, 1.5 * PI),
                            ];
                            for (cx, cy, a0, a1) in corners {
                                for k in 0..=seg {
                                    let ang = a0 + (a1 - a0) * (k as f64) / (seg as f64);
                                    let (s, c) = ang.sin_cos();
                                    pts.push(Vec2(cx + rx * c, cy + ry * s));
                                }
                            }
                            local_rings.push(pts);
                        } else {
                            bump_points(&mut total_pts, 4)?;
                            local_rings.push(vec![
                                Vec2(x, y),
                                Vec2(x + w, y),
                                Vec2(x + w, y + h),
                                Vec2(x, y + h),
                            ]);
                        }
                    }
                }
                "circle" => {
                    let cx = attr_f64(&attrs, "cx").unwrap_or(0.0);
                    let cy = attr_f64(&attrs, "cy").unwrap_or(0.0);
                    let r = attr_f64(&attrs, "r").unwrap_or(0.0);
                    if r > 1e-9 {
                        let seg = fragments_for_radius(r * xform.max_scale(), fn_val, fa, fs);
                        bump_points(&mut total_pts, seg)?;
                        let mut pts = Vec::with_capacity(seg);
                        for k in 0..seg {
                            let a = 2.0 * PI * (k as f64) / (seg as f64);
                            let (s, c) = a.sin_cos();
                            pts.push(Vec2(cx + r * c, cy + r * s));
                        }
                        local_rings.push(pts);
                    }
                }
                "ellipse" => {
                    let cx = attr_f64(&attrs, "cx").unwrap_or(0.0);
                    let cy = attr_f64(&attrs, "cy").unwrap_or(0.0);
                    let rx = attr_f64(&attrs, "rx").unwrap_or(0.0);
                    let ry = attr_f64(&attrs, "ry").unwrap_or(0.0);
                    if rx > 1e-9 && ry > 1e-9 {
                        let seg =
                            fragments_for_radius(rx.max(ry) * xform.max_scale(), fn_val, fa, fs);
                        bump_points(&mut total_pts, seg)?;
                        let mut pts = Vec::with_capacity(seg);
                        for k in 0..seg {
                            let a = 2.0 * PI * (k as f64) / (seg as f64);
                            let (s, c) = a.sin_cos();
                            pts.push(Vec2(cx + rx * c, cy + ry * s));
                        }
                        local_rings.push(pts);
                    }
                }
                "polygon" | "polyline" => {
                    if let Some(pstr) = attrs.get("points") {
                        let nums = parse_svg_number_list(pstr);
                        let (pairs, _) = nums.as_chunks::<2>();
                        let mut pts = Vec::with_capacity(pairs.len());
                        for &[x, y] in pairs {
                            pts.push(Vec2(x, y));
                        }
                        if pts.len() >= 3 {
                            bump_points(&mut total_pts, pts.len())?;
                            local_rings.push(pts);
                        }
                    }
                }
                "path" => {
                    if let Some(d) = attrs.get("d") {
                        let subpaths =
                            parse_svg_path_d(d, xform.max_scale(), fn_val, fa, fs, &mut total_pts)?;
                        local_rings.extend(subpaths);
                    }
                }
                _ => {}
            }

            if !local_rings.is_empty() {
                for r in &mut local_rings {
                    for p in r {
                        *p = xform.apply(*p);
                    }
                }
                elem_groups.push(local_rings);
            }
        }

        if !self_closing {
            transform_stack.push(xform);
            skip_stack.push(skip_here);
        }
    }

    // Apply OpenSCAD's exact SVG viewport-to-millimeters + Y-flip mapping.
    let (scale_x, scale_y, vb_x, vb_y, y_flip_height) =
        match (svg_viewbox, svg_width_mm, svg_height_mm) {
            (Some([vx, vy, vw, vh]), Some(wm), Some(hm)) if vw > 1e-12 && vh > 1e-12 => {
                (wm / vw, hm / vh, vx, vy, hm)
            }
            (Some([vx, vy, _vw, vh]), _, _) => {
                let s = 25.4 / effective_dpi;
                (s, s, vx, vy, vh * s)
            }
            (None, _, Some(hm)) => (1.0, 1.0, 0.0, 0.0, hm),
            (None, _, None) => (1.0, 1.0, 0.0, 0.0, 0.0),
        };

    let mut combined = Geometry2D::empty();
    for mut group in elem_groups {
        for ring in &mut group {
            for p in ring {
                let x_mm = (p.0 - vb_x) * scale_x;
                let y_mm = (p.1 - vb_y) * scale_y;
                *p = Vec2(x_mm, y_flip_height - y_mm);
            }
        }
        combined.extend(classify_rings_even_odd(group));
    }

    let mut geom = if combined.polygons.len() > 1 {
        union_2d_polygons(&combined)
    } else {
        combined
    };
    if center {
        center_geometry_2d(&mut geom);
    }
    Ok(geom)
}

fn parse_xml_tag_and_attrs(body: &str) -> (&str, BTreeMap<String, String>) {
    let mut attrs = BTreeMap::new();
    let bytes = body.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;

    while i < len && !bytes.get(i).is_some_and(|b| b.is_ascii_whitespace()) {
        i += 1;
    }
    let tag = body.get(0..i).unwrap_or("");

    while i < len {
        while i < len && bytes.get(i).is_some_and(|b| b.is_ascii_whitespace()) {
            i += 1;
        }
        if i >= len {
            break;
        }
        let name_start = i;
        while i < len
            && !bytes
                .get(i)
                .is_some_and(|b| b.is_ascii_whitespace() || *b == b'=')
        {
            i += 1;
        }
        let name = body.get(name_start..i).unwrap_or("").trim();
        while i < len && bytes.get(i).is_some_and(|b| b.is_ascii_whitespace()) {
            i += 1;
        }
        if bytes.get(i) != Some(&b'=') {
            continue;
        }
        i += 1;
        while i < len && bytes.get(i).is_some_and(|b| b.is_ascii_whitespace()) {
            i += 1;
        }
        let val = if let Some(&q) = bytes.get(i).filter(|&&b| b == b'"' || b == b'\'') {
            i += 1;
            let vs = i;
            while i < len && bytes.get(i) != Some(&q) {
                i += 1;
            }
            let s = body.get(vs..i).unwrap_or("");
            if i < len {
                i += 1;
            }
            s
        } else {
            let vs = i;
            while i < len && !bytes.get(i).is_some_and(|b| b.is_ascii_whitespace()) {
                i += 1;
            }
            body.get(vs..i).unwrap_or("")
        };
        if !name.is_empty() {
            attrs.insert(name.to_string(), val.to_string());
        }
    }

    (tag, attrs)
}

fn attr_f64(attrs: &BTreeMap<String, String>, key: &str) -> Option<f64> {
    let raw = attrs.get(key)?.trim();
    let num_part = raw
        .trim_end_matches("mm")
        .trim_end_matches("px")
        .trim_end_matches("pt")
        .trim();
    parse_finite_f64(num_part)
}

fn parse_svg_length_mm(raw: &str, dpi: f64) -> Option<f64> {
    let s = raw.trim();
    if let Some(n) = s.strip_suffix("mm") {
        parse_finite_f64(n.trim())
    } else if let Some(n) = s.strip_suffix("cm") {
        parse_finite_f64(n.trim()).map(|v| v * 10.0)
    } else if let Some(n) = s.strip_suffix("in") {
        parse_finite_f64(n.trim()).map(|v| v * 25.4)
    } else if let Some(n) = s.strip_suffix("pt") {
        parse_finite_f64(n.trim()).map(|v| v * 25.4 / 72.0)
    } else if let Some(n) = s.strip_suffix("pc") {
        parse_finite_f64(n.trim()).map(|v| v * 25.4 / 6.0)
    } else if let Some(n) = s.strip_suffix("px") {
        parse_finite_f64(n.trim()).map(|v| v * 25.4 / dpi)
    } else {
        parse_finite_f64(s).map(|v| v * 25.4 / dpi)
    }
}

fn parse_svg_viewbox(raw: &str) -> Option<[f64; 4]> {
    let nums = parse_svg_number_list(raw);
    if nums.len() >= 4 {
        Some([*nums.first()?, *nums.get(1)?, *nums.get(2)?, *nums.get(3)?])
    } else {
        None
    }
}

fn parse_svg_transform(raw: &str) -> Affine2D {
    let mut acc = Affine2D::identity();
    let mut rest = raw.trim();
    while let Some(lp) = rest.find('(') {
        let name = rest.get(..lp).unwrap_or("").trim().to_ascii_lowercase();
        let after_lp = rest.get((lp + 1)..).unwrap_or("");
        let Some(rp) = after_lp.find(')') else {
            break;
        };
        let args_str = after_lp.get(..rp).unwrap_or("");
        let nums = parse_svg_number_list(args_str);
        let op = match name.as_str() {
            "translate" => {
                let tx = nums.first().copied().unwrap_or(0.0);
                let ty = nums.get(1).copied().unwrap_or(0.0);
                Affine2D {
                    a: 1.0,
                    b: 0.0,
                    c: 0.0,
                    d: 1.0,
                    e: tx,
                    f: ty,
                }
            }
            "scale" => {
                let sx = nums.first().copied().unwrap_or(1.0);
                let sy = nums.get(1).copied().unwrap_or(sx);
                Affine2D {
                    a: sx,
                    b: 0.0,
                    c: 0.0,
                    d: sy,
                    e: 0.0,
                    f: 0.0,
                }
            }
            "rotate" => {
                let deg = nums.first().copied().unwrap_or(0.0);
                let (s, c) = deg_to_rad(deg).sin_cos();
                let rot = Affine2D {
                    a: c,
                    b: s,
                    c: -s,
                    d: c,
                    e: 0.0,
                    f: 0.0,
                };
                if let (Some(&cx), Some(&cy)) = (nums.get(1), nums.get(2)) {
                    let t1 = Affine2D {
                        a: 1.0,
                        b: 0.0,
                        c: 0.0,
                        d: 1.0,
                        e: cx,
                        f: cy,
                    };
                    let t2 = Affine2D {
                        a: 1.0,
                        b: 0.0,
                        c: 0.0,
                        d: 1.0,
                        e: -cx,
                        f: -cy,
                    };
                    t1.mul(rot).mul(t2)
                } else {
                    rot
                }
            }
            "matrix" if nums.len() >= 6 => Affine2D {
                a: nums.first().copied().unwrap_or(1.0),
                b: nums.get(1).copied().unwrap_or(0.0),
                c: nums.get(2).copied().unwrap_or(0.0),
                d: nums.get(3).copied().unwrap_or(1.0),
                e: nums.get(4).copied().unwrap_or(0.0),
                f: nums.get(5).copied().unwrap_or(0.0),
            },
            "skewx" => {
                let deg = nums.first().copied().unwrap_or(0.0);
                Affine2D {
                    a: 1.0,
                    b: 0.0,
                    c: deg_to_rad(deg).tan(),
                    d: 1.0,
                    e: 0.0,
                    f: 0.0,
                }
            }
            "skewy" => {
                let deg = nums.first().copied().unwrap_or(0.0);
                Affine2D {
                    a: 1.0,
                    b: deg_to_rad(deg).tan(),
                    c: 0.0,
                    d: 1.0,
                    e: 0.0,
                    f: 0.0,
                }
            }
            _ => Affine2D::identity(),
        };
        acc = acc.mul(op);
        rest = after_lp.get((rp + 1)..).unwrap_or("").trim();
    }
    acc
}

fn parse_svg_number_list(s: &str) -> Vec<f64> {
    let mut out = Vec::new();
    let bytes = s.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;
    while i < len {
        while i < len
            && bytes
                .get(i)
                .is_some_and(|b| b.is_ascii_whitespace() || *b == b',')
        {
            i += 1;
        }
        if i >= len {
            break;
        }
        if let Some((n, next_i)) = scan_svg_number(s, i) {
            out.push(n);
            i = next_i;
        } else {
            i += 1;
        }
    }
    out
}

fn scan_svg_number(s: &str, start: usize) -> Option<(f64, usize)> {
    let bytes = s.as_bytes();
    let len = bytes.len();
    let mut i = start;

    if matches!(bytes.get(i), Some(b'+' | b'-')) {
        i += 1;
    }
    let mut saw_digit = false;
    while i < len && bytes.get(i).is_some_and(u8::is_ascii_digit) {
        saw_digit = true;
        i += 1;
    }
    if bytes.get(i) == Some(&b'.') {
        i += 1;
        while i < len && bytes.get(i).is_some_and(u8::is_ascii_digit) {
            saw_digit = true;
            i += 1;
        }
    }
    if !saw_digit {
        return None;
    }
    if matches!(bytes.get(i), Some(b'e' | b'E')) {
        let mut e_idx = i + 1;
        if matches!(bytes.get(e_idx), Some(b'+' | b'-')) {
            e_idx += 1;
        }
        let exp_start = e_idx;
        while e_idx < len && bytes.get(e_idx).is_some_and(u8::is_ascii_digit) {
            e_idx += 1;
        }
        if e_idx > exp_start {
            i = e_idx;
        }
    }
    let num = parse_finite_f64(s.get(start..i)?)?;
    Some((num, i))
}

fn skip_svg_sep(d: &str, pos: &mut usize) {
    let bytes = d.as_bytes();
    let len = bytes.len();
    while *pos < len
        && bytes
            .get(*pos)
            .is_some_and(|b| b.is_ascii_whitespace() || *b == b',')
    {
        *pos += 1;
    }
}

fn read_svg_num(d: &str, pos: &mut usize) -> Option<f64> {
    skip_svg_sep(d, pos);
    let (num, next_pos) = scan_svg_number(d, *pos)?;
    *pos = next_pos;
    Some(num)
}

/// Read an SVG 1.1 elliptical arc flag (`0` or `1`), supporting packed flags like `A 10 10 0 0120 10`.
fn read_svg_flag(d: &str, pos: &mut usize) -> Option<bool> {
    skip_svg_sep(d, pos);
    match d.as_bytes().get(*pos) {
        Some(&b'0') => {
            *pos += 1;
            Some(false)
        }
        Some(&b'1') => {
            *pos += 1;
            Some(true)
        }
        _ => None,
    }
}

pub(crate) fn parse_svg_path_d_subpaths(
    d: &str,
    scale_hint: f64,
    fn_val: f64,
    fa: f64,
    fs: f64,
    total_pts: &mut usize,
) -> ScadResult<Vec<Vec<Vec2>>> {
    parse_svg_path_d(d, scale_hint, fn_val, fa, fs, total_pts)
}

fn parse_svg_path_d(
    d: &str,
    scale_hint: f64,
    fn_val: f64,
    fa: f64,
    fs: f64,
    total_pts: &mut usize,
) -> ScadResult<Vec<Vec<Vec2>>> {
    let bytes = d.as_bytes();
    let len = bytes.len();
    let mut out_rings: Vec<Vec<Vec2>> = Vec::new();
    let mut current: Vec<Vec2> = Vec::new();

    let mut cur = Vec2(0.0, 0.0);
    let mut subpath_start = Vec2(0.0, 0.0);
    let mut last_cubic_ctrl: Option<Vec2> = None;
    let mut last_quad_ctrl: Option<Vec2> = None;
    let mut cmd = '\0';
    let mut pos = 0usize;

    let curve_steps = |chord: f64| -> usize {
        if fn_val > 0.0 {
            (fn_val.ceil() as usize).clamp(4, 128)
        } else {
            fragments_for_radius((chord * 0.5 * scale_hint).max(1.0), 0.0, fa, fs).clamp(6, 64)
        }
    };

    while pos < len {
        skip_svg_sep(d, &mut pos);
        if pos >= len {
            break;
        }
        let start_pos = pos;
        if let Some(&b) = bytes.get(pos) {
            if b.is_ascii_alphabetic() {
                cmd = char::from(b);
                pos += 1;
            } else if cmd == '\0' {
                pos += 1;
                continue;
            }
        }

        match cmd {
            'M' | 'm' => {
                if current.len() >= 3 {
                    out_rings.push(std::mem::take(&mut current));
                } else {
                    current.clear();
                }
                let Some(x) = read_svg_num(d, &mut pos) else {
                    break;
                };
                let Some(y) = read_svg_num(d, &mut pos) else {
                    break;
                };
                cur = if cmd == 'm' {
                    Vec2(cur.0 + x, cur.1 + y)
                } else {
                    Vec2(x, y)
                };
                subpath_start = cur;
                bump_points(total_pts, 1)?;
                current.push(cur);
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
                // Subsequent coordinate pairs after M/m are implicit L/l!
                cmd = if cmd == 'm' { 'l' } else { 'L' };
            }
            'L' | 'l' => {
                let Some(x) = read_svg_num(d, &mut pos) else {
                    cmd = '\0';
                    continue;
                };
                let Some(y) = read_svg_num(d, &mut pos) else {
                    break;
                };
                cur = if cmd == 'l' {
                    Vec2(cur.0 + x, cur.1 + y)
                } else {
                    Vec2(x, y)
                };
                bump_points(total_pts, 1)?;
                current.push(cur);
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            'H' | 'h' => {
                let Some(x) = read_svg_num(d, &mut pos) else {
                    cmd = '\0';
                    continue;
                };
                cur = if cmd == 'h' {
                    Vec2(cur.0 + x, cur.1)
                } else {
                    Vec2(x, cur.1)
                };
                bump_points(total_pts, 1)?;
                current.push(cur);
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            'V' | 'v' => {
                let Some(y) = read_svg_num(d, &mut pos) else {
                    cmd = '\0';
                    continue;
                };
                cur = if cmd == 'v' {
                    Vec2(cur.0, cur.1 + y)
                } else {
                    Vec2(cur.0, y)
                };
                bump_points(total_pts, 1)?;
                current.push(cur);
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            'C' | 'c' => {
                let (Some(x1), Some(y1), Some(x2), Some(y2), Some(x), Some(y)) = (
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                ) else {
                    cmd = '\0';
                    continue;
                };
                let rel = cmd == 'c';
                let p0 = cur;
                let p1 = if rel {
                    Vec2(cur.0 + x1, cur.1 + y1)
                } else {
                    Vec2(x1, y1)
                };
                let p2 = if rel {
                    Vec2(cur.0 + x2, cur.1 + y2)
                } else {
                    Vec2(x2, y2)
                };
                let p3 = if rel {
                    Vec2(cur.0 + x, cur.1 + y)
                } else {
                    Vec2(x, y)
                };
                let steps = curve_steps((p3.0 - p0.0).hypot(p3.1 - p0.1));
                bump_points(total_pts, steps)?;
                for k in 1..=steps {
                    let t = (k as f64) / (steps as f64);
                    current.push(eval_cubic_bezier(p0, p1, p2, p3, t));
                }
                cur = p3;
                last_cubic_ctrl = Some(p2);
                last_quad_ctrl = None;
            }
            'S' | 's' => {
                let (Some(x2), Some(y2), Some(x), Some(y)) = (
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                ) else {
                    cmd = '\0';
                    continue;
                };
                let rel = cmd == 's';
                let p0 = cur;
                let p1 = match last_cubic_ctrl {
                    Some(prev) => Vec2(2.0 * p0.0 - prev.0, 2.0 * p0.1 - prev.1),
                    None => p0,
                };
                let p2 = if rel {
                    Vec2(cur.0 + x2, cur.1 + y2)
                } else {
                    Vec2(x2, y2)
                };
                let p3 = if rel {
                    Vec2(cur.0 + x, cur.1 + y)
                } else {
                    Vec2(x, y)
                };
                let steps = curve_steps((p3.0 - p0.0).hypot(p3.1 - p0.1));
                bump_points(total_pts, steps)?;
                for k in 1..=steps {
                    let t = (k as f64) / (steps as f64);
                    current.push(eval_cubic_bezier(p0, p1, p2, p3, t));
                }
                cur = p3;
                last_cubic_ctrl = Some(p2);
                last_quad_ctrl = None;
            }
            'Q' | 'q' => {
                let (Some(x1), Some(y1), Some(x), Some(y)) = (
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                ) else {
                    cmd = '\0';
                    continue;
                };
                let rel = cmd == 'q';
                let p0 = cur;
                let p1 = if rel {
                    Vec2(cur.0 + x1, cur.1 + y1)
                } else {
                    Vec2(x1, y1)
                };
                let p2 = if rel {
                    Vec2(cur.0 + x, cur.1 + y)
                } else {
                    Vec2(x, y)
                };
                let steps = curve_steps((p2.0 - p0.0).hypot(p2.1 - p0.1));
                bump_points(total_pts, steps)?;
                for k in 1..=steps {
                    let t = (k as f64) / (steps as f64);
                    current.push(eval_quad_bezier(p0, p1, p2, t));
                }
                cur = p2;
                last_quad_ctrl = Some(p1);
                last_cubic_ctrl = None;
            }
            'T' | 't' => {
                let (Some(x), Some(y)) = (read_svg_num(d, &mut pos), read_svg_num(d, &mut pos))
                else {
                    cmd = '\0';
                    continue;
                };
                let rel = cmd == 't';
                let p0 = cur;
                let p1 = match last_quad_ctrl {
                    Some(prev) => Vec2(2.0 * p0.0 - prev.0, 2.0 * p0.1 - prev.1),
                    None => p0,
                };
                let p2 = if rel {
                    Vec2(cur.0 + x, cur.1 + y)
                } else {
                    Vec2(x, y)
                };
                let steps = curve_steps((p2.0 - p0.0).hypot(p2.1 - p0.1));
                bump_points(total_pts, steps)?;
                for k in 1..=steps {
                    let t = (k as f64) / (steps as f64);
                    current.push(eval_quad_bezier(p0, p1, p2, t));
                }
                cur = p2;
                last_quad_ctrl = Some(p1);
                last_cubic_ctrl = None;
            }
            'A' | 'a' => {
                let (
                    Some(rx),
                    Some(ry),
                    Some(x_rot),
                    Some(large_arc),
                    Some(sweep),
                    Some(x),
                    Some(y),
                ) = (
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                    read_svg_flag(d, &mut pos),
                    read_svg_flag(d, &mut pos),
                    read_svg_num(d, &mut pos),
                    read_svg_num(d, &mut pos),
                )
                else {
                    cmd = '\0';
                    if pos == start_pos {
                        pos += 1;
                    }
                    continue;
                };
                let rel = cmd == 'a';
                let target = if rel {
                    Vec2(cur.0 + x, cur.1 + y)
                } else {
                    Vec2(x, y)
                };
                let arc_pts = sample_svg_arc(
                    cur,
                    target,
                    rx.abs(),
                    ry.abs(),
                    x_rot,
                    large_arc,
                    sweep,
                    scale_hint,
                    fn_val,
                    fa,
                    fs,
                );
                bump_points(total_pts, arc_pts.len())?;
                current.extend(arc_pts);
                cur = target;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
            }
            'Z' | 'z' => {
                if current.len() >= 3 {
                    out_rings.push(std::mem::take(&mut current));
                } else {
                    current.clear();
                }
                cur = subpath_start;
                last_cubic_ctrl = None;
                last_quad_ctrl = None;
                cmd = '\0';
            }
            _ => {
                cmd = '\0';
                if pos == start_pos {
                    pos += 1;
                }
            }
        }
        if pos == start_pos {
            pos += 1;
        }
    }

    if current.len() >= 3 {
        out_rings.push(current);
    }

    Ok(out_rings)
}

fn eval_cubic_bezier(p0: Vec2, p1: Vec2, p2: Vec2, p3: Vec2, t: f64) -> Vec2 {
    let u = 1.0 - t;
    let uu = u * u;
    let tt = t * t;
    let x = uu * u * p0.0 + 3.0 * uu * t * p1.0 + 3.0 * u * tt * p2.0 + tt * t * p3.0;
    let y = uu * u * p0.1 + 3.0 * uu * t * p1.1 + 3.0 * u * tt * p2.1 + tt * t * p3.1;
    Vec2(x, y)
}

fn eval_quad_bezier(p0: Vec2, p1: Vec2, p2: Vec2, t: f64) -> Vec2 {
    let u = 1.0 - t;
    let x = u * u * p0.0 + 2.0 * u * t * p1.0 + t * t * p2.0;
    let y = u * u * p0.1 + 2.0 * u * t * p1.1 + t * t * p2.1;
    Vec2(x, y)
}

#[allow(clippy::too_many_arguments)]
fn sample_svg_arc(
    p1: Vec2,
    p2: Vec2,
    mut rx: f64,
    mut ry: f64,
    x_axis_rot_deg: f64,
    large_arc: bool,
    sweep: bool,
    scale_hint: f64,
    fn_val: f64,
    fa: f64,
    fs: f64,
) -> Vec<Vec2> {
    if (p2.0 - p1.0).hypot(p2.1 - p1.1) < 1e-9 {
        return Vec::new();
    }
    if rx < 1e-9 || ry < 1e-9 {
        return vec![p2];
    }

    let phi = deg_to_rad(x_axis_rot_deg);
    let (sin_phi, cos_phi) = phi.sin_cos();

    let dx2 = 0.5 * (p1.0 - p2.0);
    let dy2 = 0.5 * (p1.1 - p2.1);
    let x1p = cos_phi * dx2 + sin_phi * dy2;
    let y1p = -sin_phi * dx2 + cos_phi * dy2;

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
    let denom = (rx2 * y1p2 + ry2 * x1p2).max(1e-18);
    let num = (rx2 * ry2 - rx2 * y1p2 - ry2 * x1p2).max(0.0);
    let factor = (num / denom).sqrt() * if large_arc == sweep { -1.0 } else { 1.0 };

    let cxp = factor * (rx * y1p / ry);
    let cyp = factor * (-ry * x1p / rx);
    let cx = cos_phi * cxp - sin_phi * cyp + 0.5 * (p1.0 + p2.0);
    let cy = sin_phi * cxp + cos_phi * cyp + 0.5 * (p1.1 + p2.1);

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

    let full_seg = fragments_for_radius(rx.max(ry) * scale_hint, fn_val, fa, fs);
    let steps = ((full_seg as f64) * dtheta.abs() / (2.0 * PI))
        .ceil()
        .clamp(2.0, 256.0) as usize;
    let mut out = Vec::with_capacity(steps);
    for k in 1..steps {
        let ang = theta1 + dtheta * (k as f64) / (steps as f64);
        let (sa, ca) = ang.sin_cos();
        let ex = rx * ca;
        let ey = ry * sa;
        out.push(Vec2(
            cos_phi * ex - sin_phi * ey + cx,
            sin_phi * ex + cos_phi * ey + cy,
        ));
    }
    out.push(p2);
    out
}

// ============================================================================
// Shared Helpers (Even-Odd Ring Classification & Safety Limits)
// ============================================================================

fn parse_finite_f64(s: &str) -> Option<f64> {
    let v: f64 = s.parse().ok()?;
    v.is_finite().then_some(v)
}

fn bump_points(counter: &mut usize, add: usize) -> ScadResult<()> {
    *counter = counter.saturating_add(add);
    if *counter > MAX_2D_POINTS {
        return Err(ScadError::LimitExceeded(
            "2D import vertex limit exceeded".to_string(),
        ));
    }
    Ok(())
}

fn clean_ring(raw: &[Vec2]) -> Vec<Vec2> {
    let mut pts: Vec<Vec2> = Vec::with_capacity(raw.len());
    for &p in raw {
        if !p.is_finite() {
            continue;
        }
        if let Some(&last) = pts.last() {
            if (p.0 - last.0).hypot(p.1 - last.1) < 1e-8 {
                continue;
            }
        }
        pts.push(p);
    }
    while pts.len() >= 2 {
        if let (Some(&first), Some(&last)) = (pts.first(), pts.last()) {
            if (first.0 - last.0).hypot(first.1 - last.1) < 1e-8 {
                pts.pop();
                continue;
            }
        }
        break;
    }
    pts
}

fn point_in_ring(p: Vec2, ring: &[Vec2]) -> bool {
    let n = ring.len();
    let mut inside = false;
    for i in 0..n {
        let (Some(&a), Some(&b)) = (ring.get(i), ring.get((i + 1) % n)) else {
            continue;
        };
        if ((a.1 > p.1) != (b.1 > p.1))
            && (p.0 < (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1 + 1e-30) + a.0)
        {
            inside = !inside;
        }
    }
    inside
}

/// Classify arbitrary closed 2D rings into CCW outer polygons + CW nested holes using even-odd parity.
pub fn classify_rings_even_odd(raw_rings: Vec<Vec<Vec2>>) -> Geometry2D {
    let mut rings: Vec<(f64, Vec<Vec2>)> = Vec::new();
    for r in raw_rings {
        let cleaned = clean_ring(&r);
        if cleaned.len() < 3 {
            continue;
        }
        let area = ring_signed_area(&cleaned);
        if area.abs() > 1e-8 {
            rings.push((area.abs(), cleaned));
        }
    }
    if rings.is_empty() {
        return Geometry2D::empty();
    }

    // Sort descending by absolute area so outer rings always precede their enclosed holes.
    rings.sort_by(|a, b| b.0.total_cmp(&a.0));

    let n = rings.len();
    let mut parent: Vec<Option<usize>> = vec![None; n];
    let mut depth: Vec<usize> = vec![0; n];

    for i in 0..n {
        let Some((_, ring_i)) = rings.get(i) else {
            continue;
        };
        let Some(&sample) = ring_i.first() else {
            continue;
        };
        // Find innermost strictly larger ring containing `sample` (iterate backwards from i-1..0).
        let mut d = 0usize;
        let mut imm_parent = None;
        for j in (0..i).rev() {
            if let Some((_, ring_j)) = rings.get(j) {
                if point_in_ring(sample, ring_j) {
                    d += 1;
                    if imm_parent.is_none() {
                        imm_parent = Some(j);
                    }
                }
            }
        }
        if let Some(slot) = parent.get_mut(i) {
            *slot = imm_parent;
        }
        if let Some(slot) = depth.get_mut(i) {
            *slot = d;
        }
    }

    let mut outer_map: BTreeMap<usize, Polygon2D> = BTreeMap::new();
    for (i, (_, ring)) in rings.iter().enumerate() {
        let d = depth.get(i).copied().unwrap_or(0);
        if d % 2 == 0 {
            let mut r = ring.clone();
            if ring_signed_area(&r) < 0.0 {
                r.reverse();
            }
            outer_map.insert(
                i,
                Polygon2D {
                    outer: r,
                    holes: Vec::new(),
                },
            );
        }
    }

    for (i, (_, ring)) in rings.iter().enumerate() {
        let d = depth.get(i).copied().unwrap_or(0);
        if d % 2 == 1 {
            if let Some(pidx) = parent.get(i).copied().flatten() {
                if let Some(poly) = outer_map.get_mut(&pidx) {
                    let mut h = ring.clone();
                    if ring_signed_area(&h) > 0.0 {
                        h.reverse();
                    }
                    poly.holes.push(h);
                }
            }
        }
    }

    Geometry2D {
        polygons: outer_map.into_values().collect(),
    }
}
