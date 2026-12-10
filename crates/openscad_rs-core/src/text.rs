use crate::error::{ScadError, ScadResult};
use crate::math::Vec2;
use crate::primitives::{ring_signed_area, Geometry2D, Polygon2D};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use ttf_parser::{Face, GlyphId, OutlineBuilder};

/// Parameters matching OpenSCAD's `text(...)` module.
#[derive(Debug, Clone)]
pub struct TextParams<'a> {
    pub text: &'a str,
    pub size: f64,
    pub font: &'a str,
    pub halign: &'a str,
    pub valign: &'a str,
    pub spacing: f64,
    pub direction: &'a str,
    pub fn_val: f64,
    pub fa: f64,
    pub fs: f64,
}

impl<'a> Default for TextParams<'a> {
    fn default() -> Self {
        Self {
            text: "",
            size: 10.0,
            font: "",
            halign: "left",
            valign: "baseline",
            spacing: 1.0,
            direction: "ltr",
            fn_val: 0.0,
            fa: 12.0,
            fs: 2.0,
        }
    }
}

static FONT_CACHE: OnceLock<Mutex<BTreeMap<String, Arc<Vec<u8>>>>> = OnceLock::new();

/// Text layout metrics matching OpenSCAD's `textmetrics(...)` built-in object.
#[derive(Debug, Clone, PartialEq)]
pub struct TextMetricsResult {
    pub position: [f64; 2],
    pub size: [f64; 2],
    pub ascent: f64,
    pub descent: f64,
    pub offset: [f64; 2],
    pub advance: [f64; 2],
}

/// Measure 2D text layout metrics (bounding box, ascent/descent, alignment offset, advance)
/// using the exact same font loading and glyph layout logic as [`make_text_2d`].
pub fn measure_text_2d(params: &TextParams<'_>) -> ScadResult<TextMetricsResult> {
    let (geom, metrics) = build_text_layout(params)?;
    let _ = geom;
    Ok(metrics)
}

/// Render text into 2D vector polygons by parsing TrueType/OpenType glyph Bézier outlines.
pub fn make_text_2d(params: &TextParams<'_>) -> ScadResult<Geometry2D> {
    let (geom, _) = build_text_layout(params)?;
    Ok(geom)
}

fn build_text_layout(params: &TextParams<'_>) -> ScadResult<(Geometry2D, TextMetricsResult)> {
    if params.text.is_empty() || !params.size.is_finite() || params.size <= 0.0 {
        return Ok((
            Geometry2D::empty(),
            TextMetricsResult {
                position: [0.0, 0.0],
                size: [0.0, 0.0],
                ascent: 0.0,
                descent: 0.0,
                offset: [0.0, 0.0],
                advance: [0.0, 0.0],
            },
        ));
    }
    let spacing = if params.spacing.is_finite() && params.spacing > 0.0 {
        params.spacing
    } else {
        1.0
    };

    let font_bytes = load_font_bytes(params.font)?;
    let face = Face::parse(&font_bytes, 0)
        .map_err(|e| ScadError::GeometryError(format!("failed to parse font: {e}")))?;

    let upm = f64::from(face.units_per_em()).max(1.0);
    // OpenSCAD scales FreeType glyph outlines by `(size / 0.72) / upm`, while HarfBuzz
    // advances and alignment extents carry OpenSCAD's `1000 / 1024` fixed-point ratio.
    let scale = (params.size / 0.72) / upm;
    const OPENSCAD_ADVANCE_RATIO: f64 = 1000.0 / 1024.0;
    let adv_scale = scale * OPENSCAD_ADVANCE_RATIO;

    let curve_steps = compute_curve_steps(params.size, params.fn_val, params.fa, params.fs);

    let is_rtl = params.direction.eq_ignore_ascii_case("rtl");
    let is_ttb = params.direction.eq_ignore_ascii_case("ttb");
    let is_btt = params.direction.eq_ignore_ascii_case("btt");
    let is_vertical = is_ttb || is_btt;

    let chars: Vec<char> = if is_rtl || is_btt {
        params.text.chars().rev().collect()
    } else {
        params.text.chars().collect()
    };

    let font_ascent = f64::from(face.ascender()) * adv_scale;
    let font_descent = f64::from(face.descender()) * adv_scale;
    let default_vert_adv = upm * adv_scale;

    let mut all_polygons: Vec<Polygon2D> = Vec::new();
    let mut pen_x = 0.0f64;
    let mut pen_y = 0.0f64;
    let mut prev_glyph: Option<GlyphId> = None;

    for ch in chars {
        let Some(gid) = face.glyph_index(ch) else {
            // Unknown character: advance by half an em (horizontal) or 1 em (vertical)
            if is_vertical {
                pen_y -= default_vert_adv * spacing;
            } else {
                pen_x += params.size * 0.5 * spacing;
            }
            prev_glyph = None;
            continue;
        };

        if !is_vertical {
            if let Some(prev) = prev_glyph {
                let kern = lookup_kerning(&face, prev, gid);
                pen_x += f64::from(kern) * adv_scale * spacing;
            }
        }

        let hor_adv = f64::from(face.glyph_hor_advance(gid).unwrap_or(0)) * adv_scale;
        let ver_adv = face
            .glyph_ver_advance(gid)
            .filter(|&v| v > 0)
            .map_or(default_vert_adv, |v| f64::from(v) * adv_scale);

        let (ox, oy) = if is_vertical {
            // Match FreeType/HarfBuzz vertical glyph origin synthesis used by OpenSCAD:
            // x origin is centered at half horizontal advance; y origin centers the glyph
            // bbox vertically inside the em square (`(upm + y_max + y_min) / 2`).
            let x_off = -hor_adv * 0.5;
            let v_origin_y = if let Some(bb) = face.glyph_bounding_box(gid) {
                0.5 * (upm + f64::from(bb.y_max) + f64::from(bb.y_min))
            } else {
                f64::from(face.ascender())
            };
            let y_off = pen_y - v_origin_y * adv_scale;
            (x_off, y_off)
        } else {
            (pen_x, pen_y)
        };

        let mut builder = OutlineFlattener::new(scale, ox, oy, curve_steps);
        if face.outline_glyph(gid, &mut builder).is_some() {
            let contours = builder.finish();
            let glyph_polys = classify_glyph_contours(contours);
            all_polygons.extend(glyph_polys);
        }

        if is_vertical {
            pen_y -= ver_adv * spacing;
        } else {
            pen_x += hor_adv * spacing;
        }
        prev_glyph = Some(gid);
    }

    let mut geom = Geometry2D {
        polygons: all_polygons,
    };

    let mut metrics = TextMetricsResult {
        position: [0.0, 0.0],
        size: [0.0, 0.0],
        ascent: font_ascent,
        descent: font_descent,
        offset: [0.0, 0.0],
        advance: [pen_x, pen_y],
    };

    if let Some((min_x, min_y, max_x, max_y)) = geom.bbox() {
        let total_advance_x = pen_x;
        let total_advance_y = (-pen_y).max(0.0);
        let dx = match params.halign.to_ascii_lowercase().as_str() {
            "center" => {
                if is_vertical {
                    -(max_x - min_x) * 0.5 * OPENSCAD_ADVANCE_RATIO
                } else {
                    -total_advance_x * 0.5
                }
            }
            "right" => {
                if is_vertical {
                    -(max_x - min_x) * OPENSCAD_ADVANCE_RATIO
                } else {
                    -total_advance_x
                }
            }
            _ => 0.0, // "left"
        };

        let dy = if is_vertical {
            match params.valign.to_ascii_lowercase().as_str() {
                "top" => total_advance_y,
                "center" => total_advance_y * 0.5,
                _ => 0.0, // "bottom" | "baseline"
            }
        } else {
            match params.valign.to_ascii_lowercase().as_str() {
                "bottom" => -min_y * OPENSCAD_ADVANCE_RATIO,
                "center" => -(min_y + max_y) * 0.5 * OPENSCAD_ADVANCE_RATIO,
                "top" => -max_y * OPENSCAD_ADVANCE_RATIO,
                _ => 0.0, // "baseline"
            }
        };

        if dx.abs() > 1e-12 || dy.abs() > 1e-12 {
            for poly in &mut geom.polygons {
                for p in &mut poly.outer {
                    p.0 += dx;
                    p.1 += dy;
                }
                for hole in &mut poly.holes {
                    for p in hole {
                        p.0 += dx;
                        p.1 += dy;
                    }
                }
            }
        }

        metrics = TextMetricsResult {
            position: [min_x + dx, min_y + dy],
            size: [(max_x - min_x).max(0.0), (max_y - min_y).max(0.0)],
            ascent: max_y,
            descent: min_y,
            offset: [dx, dy],
            advance: [pen_x, pen_y],
        };
    }

    Ok((geom, metrics))
}

fn compute_curve_steps(size: f64, fn_val: f64, fa: f64, fs: f64) -> usize {
    if fn_val.is_finite() && fn_val > 0.0 {
        // OpenSCAD divides circular arcs roughly proportional to $fn / 4 per Bézier segment.
        return ((fn_val / 2.0).ceil() as usize).clamp(3, 32);
    }
    let fa_steps = (90.0 / fa.max(1.0)).ceil();
    let fs_steps = (size * 0.5 / fs.max(0.05)).ceil();
    (fa_steps.min(fs_steps).max(4.0) as usize).clamp(4, 24)
}

fn lookup_kerning(face: &Face<'_>, left: GlyphId, right: GlyphId) -> i16 {
    // 1. OpenType GPOS `kern` pair-adjustment lookups (used by HarfBuzz in OpenSCAD for modern TTF/OTF).
    if let Some(gpos) = face.tables().gpos {
        let kern_tag = ttf_parser::Tag::from_bytes(b"kern");
        let mut total_kern: i32 = 0;
        let mut found_gpos_kern = false;
        for feature in gpos.features {
            if feature.tag != kern_tag {
                continue;
            }
            for lookup_idx in feature.lookup_indices {
                let Some(lookup) = gpos.lookups.get(lookup_idx) else {
                    continue;
                };
                for subtable in lookup
                    .subtables
                    .into_iter::<ttf_parser::gpos::PositioningSubtable<'_>>()
                {
                    let ttf_parser::gpos::PositioningSubtable::Pair(pair) = subtable else {
                        continue;
                    };
                    let adj = match pair {
                        ttf_parser::gpos::PairAdjustment::Format1 { coverage, sets } => coverage
                            .get(left)
                            .and_then(|ci| sets.get(ci))
                            .and_then(|set| set.get(right))
                            .map(|(v1, v2)| i32::from(v1.x_advance) + i32::from(v2.x_advance)),
                        ttf_parser::gpos::PairAdjustment::Format2 {
                            coverage,
                            classes,
                            matrix,
                        } => coverage.get(left).and_then(|_| {
                            let c1 = classes.0.get(left);
                            let c2 = classes.1.get(right);
                            matrix
                                .get((c1, c2))
                                .map(|(v1, v2)| i32::from(v1.x_advance) + i32::from(v2.x_advance))
                        }),
                    };
                    if let Some(dx) = adj {
                        found_gpos_kern = true;
                        total_kern += dx;
                        break;
                    }
                }
            }
            if found_gpos_kern {
                return total_kern.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
            }
        }
    }

    // 2. Fallback to legacy TrueType `kern` table.
    let Some(kern) = face.tables().kern else {
        return 0;
    };
    for subtable in kern.subtables {
        if subtable.horizontal && !subtable.has_cross_stream {
            if let Some(val) = subtable.glyphs_kerning(left, right) {
                return val;
            }
        }
    }
    0
}

struct OutlineFlattener {
    scale: f64,
    ox: f64,
    oy: f64,
    steps: usize,
    contours: Vec<Vec<Vec2>>,
    current: Vec<Vec2>,
    last_pt: Vec2,
}

impl OutlineFlattener {
    fn new(scale: f64, ox: f64, oy: f64, steps: usize) -> Self {
        Self {
            scale,
            ox,
            oy,
            steps: steps.max(2),
            contours: Vec::new(),
            current: Vec::new(),
            last_pt: Vec2(ox, oy),
        }
    }

    #[inline]
    fn map_pt(&self, x: f32, y: f32) -> Vec2 {
        Vec2(
            self.ox + f64::from(x) * self.scale,
            self.oy + f64::from(y) * self.scale,
        )
    }

    fn push_pt(&mut self, p: Vec2) {
        if let Some(&prev) = self.current.last() {
            if (p.0 - prev.0).hypot(p.1 - prev.1) < 1e-7 {
                return;
            }
        }
        self.current.push(p);
        self.last_pt = p;
    }

    fn flush_current(&mut self) {
        if self.current.is_empty() {
            return;
        }
        let mut ring = std::mem::take(&mut self.current);
        while ring.len() >= 2 {
            if let (Some(&first), Some(&last)) = (ring.first(), ring.last()) {
                if (first.0 - last.0).hypot(first.1 - last.1) < 1e-7 {
                    ring.pop();
                    continue;
                }
            }
            break;
        }
        if ring.len() >= 3 && ring_signed_area(&ring).abs() > 1e-9 {
            self.contours.push(ring);
        }
    }

    fn finish(mut self) -> Vec<Vec<Vec2>> {
        self.flush_current();
        self.contours
    }
}

impl OutlineBuilder for OutlineFlattener {
    fn move_to(&mut self, x: f32, y: f32) {
        self.flush_current();
        let p = self.map_pt(x, y);
        self.current.push(p);
        self.last_pt = p;
    }

    fn line_to(&mut self, x: f32, y: f32) {
        let p = self.map_pt(x, y);
        self.push_pt(p);
    }

    fn quad_to(&mut self, x1: f32, y1: f32, x2: f32, y2: f32) {
        let p0 = self.last_pt;
        let p1 = self.map_pt(x1, y1);
        let p2 = self.map_pt(x2, y2);
        let steps = self.steps;
        for i in 1..=steps {
            let t = (i as f64) / (steps as f64);
            let mt = 1.0 - t;
            let x = mt * mt * p0.0 + 2.0 * mt * t * p1.0 + t * t * p2.0;
            let y = mt * mt * p0.1 + 2.0 * mt * t * p1.1 + t * t * p2.1;
            self.push_pt(Vec2(x, y));
        }
    }

    fn curve_to(&mut self, x1: f32, y1: f32, x2: f32, y2: f32, x3: f32, y3: f32) {
        let p0 = self.last_pt;
        let p1 = self.map_pt(x1, y1);
        let p2 = self.map_pt(x2, y2);
        let p3 = self.map_pt(x3, y3);
        let steps = self.steps;
        for i in 1..=steps {
            let t = (i as f64) / (steps as f64);
            let mt = 1.0 - t;
            let mt2 = mt * mt;
            let t2 = t * t;
            let x = mt2 * mt * p0.0 + 3.0 * mt2 * t * p1.0 + 3.0 * mt * t2 * p2.0 + t2 * t * p3.0;
            let y = mt2 * mt * p0.1 + 3.0 * mt2 * t * p1.1 + 3.0 * mt * t2 * p2.1 + t2 * t * p3.1;
            self.push_pt(Vec2(x, y));
        }
    }

    fn close(&mut self) {
        self.flush_current();
    }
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

/// Classify raw glyph contours into CCW outer rings and CW hole rings using even-odd containment.
fn classify_glyph_contours(contours: Vec<Vec<Vec2>>) -> Vec<Polygon2D> {
    let mut cleaned: Vec<(f64, Vec<Vec2>)> = Vec::with_capacity(contours.len());
    for ring in contours {
        let area = ring_signed_area(&ring).abs();
        if ring.len() >= 3 && area > 1e-9 {
            cleaned.push((area, ring));
        }
    }
    if cleaned.is_empty() {
        return Vec::new();
    }

    let n = cleaned.len();
    let mut depths = vec![0usize; n];
    for i in 0..n {
        let Some((area_i, ring_i)) = cleaned.get(i) else {
            continue;
        };
        let Some(&sample) = ring_i.first() else {
            continue;
        };
        let mut depth = 0usize;
        for (j, (area_j, ring_j)) in cleaned.iter().enumerate() {
            if i == j || *area_j <= *area_i {
                continue;
            }
            if point_in_ring(sample, ring_j) {
                depth += 1;
            }
        }
        if let Some(slot) = depths.get_mut(i) {
            *slot = depth;
        }
    }

    // Collect even-depth outer rings sorted by ascending area so holes attach to innermost parent.
    let mut outers: Vec<(f64, Polygon2D)> = Vec::new();
    let mut holes: Vec<Vec<Vec2>> = Vec::new();

    for (idx, (area, mut ring)) in cleaned.into_iter().enumerate() {
        let depth = depths.get(idx).copied().unwrap_or(0);
        if depth % 2 == 0 {
            if ring_signed_area(&ring) < 0.0 {
                ring.reverse();
            }
            outers.push((
                area,
                Polygon2D {
                    outer: ring,
                    holes: Vec::new(),
                },
            ));
        } else {
            if ring_signed_area(&ring) > 0.0 {
                ring.reverse();
            }
            holes.push(ring);
        }
    }

    outers.sort_by(|a, b| a.0.total_cmp(&b.0));

    for hole in holes {
        let Some(&sample) = hole.first() else {
            continue;
        };
        for (_, poly) in &mut outers {
            if point_in_ring(sample, &poly.outer) {
                poly.holes.push(hole);
                break;
            }
        }
    }

    outers.into_iter().map(|(_, p)| p).collect()
}

/// Resolve an OpenSCAD `font="..."` specifier to a system TTF/OTF file deterministically.
fn load_font_bytes(font_spec: &str) -> ScadResult<Arc<Vec<u8>>> {
    let key = font_spec.trim().to_string();
    let cache = FONT_CACHE.get_or_init(|| Mutex::new(BTreeMap::new()));
    if let Ok(guard) = cache.lock() {
        if let Some(bytes) = guard.get(&key) {
            return Ok(Arc::clone(bytes));
        }
    }

    let path = resolve_font_path(&key)?;
    let data = std::fs::read(&path).map_err(|e| {
        ScadError::GeometryError(format!("failed to read font '{}': {e}", path.display()))
    })?;
    let arc = Arc::new(data);
    if let Ok(mut guard) = cache.lock() {
        guard.insert(key, Arc::clone(&arc));
    }
    Ok(arc)
}

fn resolve_font_path(font_spec: &str) -> ScadResult<PathBuf> {
    // 1. Direct path if user passed a file path.
    if !font_spec.is_empty() {
        let direct = Path::new(font_spec);
        if direct.is_file() {
            return Ok(direct.to_path_buf());
        }
    }

    // Parse "Family Name:style=Bold Italic"
    let (family_raw, style_raw) = match font_spec.split_once(':') {
        Some((f, rest)) => (f.trim(), rest.trim()),
        None => (font_spec.trim(), ""),
    };
    let family = family_raw.to_ascii_lowercase();
    let style = style_raw.to_ascii_lowercase();
    let is_bold = style.contains("bold");
    let is_italic = style.contains("italic") || style.contains("oblique");

    let mut candidates: Vec<&'static str> = Vec::new();
    let prefer_dejavu = family.contains("dejavu");

    if family.contains("mono") || family.contains("courier") {
        if prefer_dejavu {
            if is_bold && is_italic {
                candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSansMono-BoldOblique.ttf");
            }
            if is_bold {
                candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf");
            } else if is_italic {
                candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Oblique.ttf");
            }
            candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf");
        }
        if is_bold && is_italic {
            candidates.push("/usr/share/fonts/truetype/liberation/LiberationMono-BoldItalic.ttf");
        } else if is_bold {
            candidates.push("/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf");
        } else if is_italic {
            candidates.push("/usr/share/fonts/truetype/liberation/LiberationMono-Italic.ttf");
        }
        candidates.push("/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf");
        if is_bold {
            candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf");
        }
        candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf");
        candidates.push("/System/Library/Fonts/Supplemental/Courier New.ttf");
    } else if family.contains("serif") && !family.contains("sans") {
        if prefer_dejavu {
            if is_bold {
                candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSerif-Bold.ttf");
            }
            candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSerif.ttf");
        }
        if is_bold && is_italic {
            candidates.push("/usr/share/fonts/truetype/liberation/LiberationSerif-BoldItalic.ttf");
        } else if is_bold {
            candidates.push("/usr/share/fonts/truetype/liberation/LiberationSerif-Bold.ttf");
        } else if is_italic {
            candidates.push("/usr/share/fonts/truetype/liberation/LiberationSerif-Italic.ttf");
        }
        candidates.push("/usr/share/fonts/truetype/liberation/LiberationSerif-Regular.ttf");
        if is_bold {
            candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSerif-Bold.ttf");
        }
        candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSerif.ttf");
        candidates.push("/System/Library/Fonts/Supplemental/Times New Roman.ttf");
    } else if prefer_dejavu {
        if is_bold && is_italic {
            candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSans-BoldOblique.ttf");
            candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf");
        } else if is_bold {
            candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf");
        } else if is_italic {
            candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSans-Oblique.ttf");
        }
        candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf");
        candidates.push("/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf");
    } else {
        // OpenSCAD's bundled default font is Liberation Sans (`Liberation-2.00.1`).
        if is_bold && is_italic {
            candidates.push("/usr/share/fonts/truetype/liberation/LiberationSans-BoldItalic.ttf");
            candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSans-BoldOblique.ttf");
            candidates.push("/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf");
        } else if is_bold {
            candidates.push("/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf");
            candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf");
        } else if is_italic {
            candidates.push("/usr/share/fonts/truetype/liberation/LiberationSans-Italic.ttf");
            candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSans-Oblique.ttf");
        }
        candidates.push("/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf");
        candidates.push("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf");
        candidates.push("/usr/share/fonts/truetype/freefont/FreeSans.ttf");
        candidates.push("/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf");
        candidates.push("/System/Library/Fonts/Supplemental/Arial.ttf");
        candidates.push("/Library/Fonts/Arial.ttf");
        candidates.push("C:\\Windows\\Fonts\\arial.ttf");
    }

    for cand in candidates {
        let p = Path::new(cand);
        if p.is_file() {
            return Ok(p.to_path_buf());
        }
    }

    // Last-resort deterministic scan of standard Linux font directories for any valid .ttf.
    for root in [
        "/usr/share/fonts/truetype",
        "/usr/local/share/fonts",
        "/System/Library/Fonts/Supplemental",
    ] {
        if let Some(found) = find_first_ttf_deterministic(Path::new(root)) {
            return Ok(found);
        }
    }

    Err(ScadError::GeometryError(format!(
        "no TrueType font found on system for '{font_spec}'"
    )))
}

fn find_first_ttf_deterministic(dir: &Path) -> Option<PathBuf> {
    let entries = std::fs::read_dir(dir).ok()?;
    let mut paths: Vec<PathBuf> = entries.filter_map(|e| e.ok().map(|x| x.path())).collect();
    paths.sort();
    for p in paths {
        if p.is_dir() {
            if let Some(found) = find_first_ttf_deterministic(&p) {
                return Some(found);
            }
        } else if p
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("ttf"))
        {
            return Some(p);
        }
    }
    None
}
