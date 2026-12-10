use crate::error::{ScadError, ScadResult};
use crate::math::{quantize_vec3, Aabb, Mat4, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use crate::printability::analyze_overhangs;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Options controlling multi-part build-plate auto-arrangement (`openscad-rs plate`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlateOptions {
    /// Build-bed X width in millimeters (default: `220.0`).
    pub bed_width_mm: f64,
    /// Build-bed Y depth in millimeters (default: `220.0`).
    pub bed_depth_mm: f64,
    /// Optional build-volume Z height limit in millimeters (e.g. `250.0` from `220x220x250`).
    pub bed_height_mm: Option<f64>,
    /// Minimum XY clearance margin between adjacent part bounding boxes in millimeters (default: `4.0`).
    pub spacing_mm: f64,
    /// Allow 90-degree Z-axis rotation during 2D bin packing for tighter bed utilization (default: `true`).
    pub allow_rotation_90: bool,
    /// Maximum unsupported overhang angle from vertical in degrees for per-part BOM overhang % (default: `45.0`).
    pub max_overhang_deg: f64,
}

impl Default for PlateOptions {
    fn default() -> Self {
        Self {
            bed_width_mm: 220.0,
            bed_depth_mm: 220.0,
            bed_height_mm: None,
            spacing_mm: 4.0,
            allow_rotation_90: true,
            max_overhang_deg: 45.0,
        }
    }
}

/// Per-part placement and Bill of Materials entry on the arranged build plate.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlatePartPlacement {
    pub part_id: String,
    pub index: usize,
    pub triangle_count: usize,
    pub original_bbox_min: [f64; 3],
    pub original_bbox_max: [f64; 3],
    pub bed_bbox_min: [f64; 3],
    pub bed_bbox_max: [f64; 3],
    pub bed_center_xy: [f64; 2],
    pub translation_mm: [f64; 3],
    pub rotated_90_z: bool,
    pub z_dropped_mm: f64,
    pub dimensions_mm: [f64; 3],
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub pla_mass_g: f64,
    pub petg_mass_g: f64,
    pub overhang_area_pct: f64,
    pub needs_supports: bool,
    pub color_hex: String,
}

/// Diagnostic entry for a part that could not fit on the requested build plate.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlateOverflowPart {
    pub part_id: String,
    pub index: usize,
    pub dimensions_mm: [f64; 3],
    pub volume_mm3: f64,
    pub reason: String,
}

/// Complete arranged build-plate Assembly BOM and packing verification summary.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlateBom {
    pub bed_width_mm: f64,
    pub bed_depth_mm: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bed_height_mm: Option<f64>,
    pub spacing_mm: f64,
    pub all_fit: bool,
    pub total_parts: usize,
    pub placed_parts: usize,
    pub overflow_parts: usize,
    pub zero_overlaps_verified: bool,
    pub bed_contained_verified: bool,
    pub floating_parts_eliminated: usize,
    pub used_footprint_mm: [f64; 2],
    pub bed_utilization_pct: f64,
    pub total_triangles: usize,
    pub total_volume_mm3: f64,
    pub total_volume_cm3: f64,
    pub total_pla_mass_g: f64,
    pub total_petg_mass_g: f64,
    pub parts: Vec<PlatePartPlacement>,
    pub overflows: Vec<PlateOverflowPart>,
}

/// Output of [`arrange_build_plate`]: ready-to-slice single-plate mesh + assembly BOM.
#[derive(Debug, Clone)]
pub struct PlateResult {
    pub mesh: TriangleMesh,
    pub bom: PlateBom,
}

#[inline]
fn round3(v: f64) -> f64 {
    if !v.is_finite() {
        return 0.0;
    }
    (v * 1000.0).round() / 1000.0
}

#[inline]
fn round2(v: f64) -> f64 {
    if !v.is_finite() {
        return 0.0;
    }
    (v * 100.0).round() / 100.0
}

fn format_rgba_hex(rgba: [u8; 4]) -> String {
    if rgba[3] == 255 {
        format!("#{:02x}{:02x}{:02x}", rgba[0], rgba[1], rgba[2])
    } else {
        format!(
            "#{:02x}{:02x}{:02x}{:02x}",
            rgba[0], rgba[1], rgba[2], rgba[3]
        )
    }
}

/// Parse a build-plate specification string (`"220x220"`, `"256x256x256"`, or `"220,220"`).
pub fn parse_bed_spec(spec: &str) -> ScadResult<(f64, f64, Option<f64>)> {
    let trimmed = spec.trim();
    if trimmed.is_empty() {
        return Err(ScadError::EvalError(
            "empty --bed specification (expected WxD or WxDxH, e.g. 220x220)".to_string(),
        ));
    }
    let parts: Vec<&str> = trimmed
        .split(['x', 'X', ','])
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .collect();
    if parts.len() != 2 && parts.len() != 3 {
        return Err(ScadError::EvalError(format!(
            "invalid --bed '{spec}' (expected WxD or WxDxH, e.g. 220x220)"
        )));
    }
    let parse_dim = |raw: &str, axis: &str| -> ScadResult<f64> {
        let v: f64 = raw.parse().map_err(|_| {
            ScadError::EvalError(format!(
                "invalid --bed {axis} dimension '{raw}' in '{spec}'"
            ))
        })?;
        if !v.is_finite() || v <= 0.0 || v > 10_000.0 {
            return Err(ScadError::EvalError(format!(
                "--bed {axis} dimension {v} out of valid range (0, 10000] mm"
            )));
        }
        Ok(v)
    };
    let w = parse_dim(parts.first().copied().unwrap_or(""), "width")?;
    let d = parse_dim(parts.get(1).copied().unwrap_or(""), "depth")?;
    let h = if let Some(&raw_h) = parts.get(2) {
        Some(parse_dim(raw_h, "height")?)
    } else {
        None
    };
    Ok((w, d, h))
}

#[derive(Debug, Clone)]
struct SolidComponent {
    mesh: TriangleMesh,
    original_aabb: Aabb,
    signed_volume: f64,
    surface_area: f64,
    dominant_color: String,
}

/// Split a [`TriangleMesh`] into its edge-connected solid components, keeping any
/// negative-signed-volume internal cavity shell attached to its enclosing solid shell.
pub fn split_solid_components(mesh: &TriangleMesh) -> Vec<TriangleMesh> {
    extract_solid_components(mesh)
        .into_iter()
        .map(|c| c.mesh)
        .collect()
}

fn extract_solid_components(mesh: &TriangleMesh) -> Vec<SolidComponent> {
    let f_count = mesh.triangles.len();
    if f_count == 0 {
        return Vec::new();
    }

    // Map quantized vertex coordinates to canonical IDs so edge-connected shells stay linked
    // even on unwelded STL inputs, while separate solids touching at a single point stay split.
    let mut q_to_id: BTreeMap<(i64, i64, i64), usize> = BTreeMap::new();
    let mut vert_canon: Vec<usize> = Vec::with_capacity(mesh.vertices.len());
    for &v in &mesh.vertices {
        let q = quantize_vec3(v);
        let next_id = q_to_id.len();
        let id = *q_to_id.entry(q).or_insert(next_id);
        vert_canon.push(id);
    }

    let mut edge_to_tris: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        let (Some(&c0), Some(&c1), Some(&c2)) =
            (vert_canon.get(i0), vert_canon.get(i1), vert_canon.get(i2))
        else {
            continue;
        };
        for (u, v) in [(c0, c1), (c1, c2), (c2, c0)] {
            if u != v {
                edge_to_tris
                    .entry((u.min(v), u.max(v)))
                    .or_default()
                    .push(ti);
            }
        }
    }

    let mut visited = vec![false; f_count];
    struct RawShell {
        tris: Vec<usize>,
        aabb: Aabb,
        signed_vol: f64,
    }
    let mut shells: Vec<RawShell> = Vec::new();

    for start in 0..f_count {
        if visited.get(start).copied().unwrap_or(true) {
            continue;
        }
        let mut queue = vec![start];
        if let Some(slot) = visited.get_mut(start) {
            *slot = true;
        }
        let mut head = 0usize;
        let mut aabb = Aabb::empty();
        let mut vol6 = 0.0f64;

        while head < queue.len() {
            let Some(&ti) = queue.get(head) else {
                break;
            };
            head += 1;
            if let Some(&[i0, i1, i2]) = mesh.triangles.get(ti) {
                if let (Some(&a), Some(&b), Some(&c)) = (
                    mesh.vertices.get(i0),
                    mesh.vertices.get(i1),
                    mesh.vertices.get(i2),
                ) {
                    aabb.expand_point(a);
                    aabb.expand_point(b);
                    aabb.expand_point(c);
                    vol6 += a.dot(b.cross(c));
                }
                if let (Some(&c0), Some(&c1), Some(&c2)) =
                    (vert_canon.get(i0), vert_canon.get(i1), vert_canon.get(i2))
                {
                    for (u, v) in [(c0, c1), (c1, c2), (c2, c0)] {
                        if u == v {
                            continue;
                        }
                        if let Some(neighbors) = edge_to_tris.get(&(u.min(v), u.max(v))) {
                            for &nb in neighbors {
                                if !visited.get(nb).copied().unwrap_or(true) {
                                    if let Some(slot) = visited.get_mut(nb) {
                                        *slot = true;
                                    }
                                    queue.push(nb);
                                }
                            }
                        }
                    }
                }
            }
        }
        shells.push(RawShell {
            tris: queue,
            aabb,
            signed_vol: vol6 / 6.0,
        });
    }

    // Group any negative-signed-volume internal cavity shell with its smallest enclosing outer shell.
    let n_shells = shells.len();
    let mut parent: Vec<Option<usize>> = vec![None; n_shells];
    for i in 0..n_shells {
        let Some(sh_i) = shells.get(i) else {
            continue;
        };
        if sh_i.signed_vol >= -1e-6 || sh_i.aabb.is_empty() {
            continue;
        }
        let mut best_parent: Option<(usize, f64)> = None;
        for (j, sh_j) in shells.iter().enumerate() {
            if i == j || sh_j.signed_vol <= 1e-6 || sh_j.aabb.is_empty() {
                continue;
            }
            let encloses = (0..3).all(|ax| {
                sh_j.aabb.min[ax] <= sh_i.aabb.min[ax] + 1e-5
                    && sh_j.aabb.max[ax] >= sh_i.aabb.max[ax] - 1e-5
            });
            if encloses {
                let replace = best_parent.is_none_or(|(_, vol)| sh_j.signed_vol < vol);
                if replace {
                    best_parent = Some((j, sh_j.signed_vol));
                }
            }
        }
        if let Some((pj, _)) = best_parent {
            if let Some(slot) = parent.get_mut(i) {
                *slot = Some(pj);
            }
        }
    }

    let mut grouped_tris: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (idx, sh) in shells.into_iter().enumerate() {
        let root = parent.get(idx).and_then(|p| *p).unwrap_or(idx);
        grouped_tris.entry(root).or_default().extend(sh.tris);
    }

    let has_colors = mesh.triangle_colors.len() == mesh.triangles.len();
    let default_hex = "#f9d72c".to_string();
    let mut components: Vec<SolidComponent> = Vec::with_capacity(grouped_tris.len());

    for mut tri_list in grouped_tris.into_values() {
        tri_list.sort_unstable();
        let mut remap: BTreeMap<usize, usize> = BTreeMap::new();
        let mut verts = Vec::new();
        let mut tris = Vec::with_capacity(tri_list.len());
        let mut colors: Vec<Option<[u8; 4]>> = Vec::new();
        let mut aabb = Aabb::empty();
        let mut vol6 = 0.0f64;
        let mut area = 0.0f64;
        let mut color_counts: BTreeMap<[u8; 4], usize> = BTreeMap::new();

        for ti in tri_list {
            let Some(&[i0, i1, i2]) = mesh.triangles.get(ti) else {
                continue;
            };
            let (Some(&v0), Some(&v1), Some(&v2)) = (
                mesh.vertices.get(i0),
                mesh.vertices.get(i1),
                mesh.vertices.get(i2),
            ) else {
                continue;
            };
            aabb.expand_point(v0);
            aabb.expand_point(v1);
            aabb.expand_point(v2);
            vol6 += v0.dot(v1.cross(v2));
            area += 0.5 * (v1 - v0).cross(v2 - v0).length();

            let n0 = *remap.entry(i0).or_insert_with(|| {
                let id = verts.len();
                verts.push(v0);
                id
            });
            let n1 = *remap.entry(i1).or_insert_with(|| {
                let id = verts.len();
                verts.push(v1);
                id
            });
            let n2 = *remap.entry(i2).or_insert_with(|| {
                let id = verts.len();
                verts.push(v2);
                id
            });
            tris.push([n0, n1, n2]);
            if has_colors {
                let c = mesh.color_of(ti);
                colors.push(c);
                if let Some(rgba) = c {
                    *color_counts.entry(rgba).or_insert(0) += 1;
                }
            }
        }

        if tris.is_empty() {
            continue;
        }

        let dominant_color = color_counts
            .into_iter()
            .max_by(|a, b| a.1.cmp(&b.1).then_with(|| b.0.cmp(&a.0)))
            .map(|(rgba, _)| format_rgba_hex(rgba))
            .unwrap_or_else(|| default_hex.clone());

        let tri_colors = if has_colors && colors.len() == tris.len() {
            colors
        } else {
            Vec::new()
        };
        components.push(SolidComponent {
            mesh: TriangleMesh {
                vertices: verts,
                triangles: tris,
                triangle_colors: tri_colors,
            },
            original_aabb: aabb,
            signed_volume: vol6 / 6.0,
            surface_area: area,
            dominant_color,
        });
    }

    // Deterministic ordering matching printability.rs: (z_min, x_min, y_min, -volume).
    components.sort_by(|a, b| {
        a.original_aabb.min[2]
            .total_cmp(&b.original_aabb.min[2])
            .then_with(|| a.original_aabb.min[0].total_cmp(&b.original_aabb.min[0]))
            .then_with(|| a.original_aabb.min[1].total_cmp(&b.original_aabb.min[1]))
            .then_with(|| b.signed_volume.abs().total_cmp(&a.signed_volume.abs()))
    });

    components
}

// ============================================================================
// Deterministic 2D MaxRects Bin Packing (BSSF / BAF / Bottom-Left)
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct Rect2D {
    x: f64,
    y: f64,
    w: f64,
    h: f64,
}

impl Rect2D {
    #[inline]
    fn contains(&self, other: &Rect2D) -> bool {
        const EPS: f64 = 1e-7;
        other.x >= self.x - EPS
            && other.y >= self.y - EPS
            && other.x + other.w <= self.x + self.w + EPS
            && other.y + other.h <= self.y + self.h + EPS
    }

    #[inline]
    fn intersects(&self, other: &Rect2D) -> bool {
        const EPS: f64 = 1e-7;
        self.x < other.x + other.w - EPS
            && self.x + self.w > other.x + EPS
            && self.y < other.y + other.h - EPS
            && self.y + self.h > other.y + EPS
    }
}

#[derive(Debug, Clone, Copy)]
enum MaxRectsHeuristic {
    BestShortSideFit,
    BestAreaFit,
    BottomLeft,
}

#[derive(Debug, Clone, Copy)]
struct PackItem {
    orig_index: usize,
    width: f64,
    depth: f64,
    height: f64,
}

#[derive(Debug, Clone, Copy)]
struct PackPlacement {
    orig_index: usize,
    x: f64,
    y: f64,
    rotated_90: bool,
}

struct PackAttempt {
    placements: Vec<PackPlacement>,
    unplaced: Vec<usize>,
    used_w: f64,
    used_d: f64,
}

fn run_maxrects_pack(
    items: &[PackItem],
    order: &[usize],
    bed_w: f64,
    bed_d: f64,
    spacing: f64,
    allow_rot: bool,
    heuristic: MaxRectsHeuristic,
) -> PackAttempt {
    const EPS: f64 = 1e-6;
    // Inflating the bin by `spacing` and each part by `spacing` guarantees:
    //  1. Every placed mesh lies strictly inside `[0, bed_w] x [0, bed_d]`
    //  2. Any two placed meshes are separated by at least `spacing` in X or Y.
    let bin_w = bed_w + spacing;
    let bin_d = bed_d + spacing;
    let mut free_rects: Vec<Rect2D> = vec![Rect2D {
        x: 0.0,
        y: 0.0,
        w: bin_w,
        h: bin_d,
    }];

    let mut placements = Vec::with_capacity(items.len());
    let mut unplaced = Vec::new();
    let mut used_w = 0.0f64;
    let mut used_d = 0.0f64;

    for &idx in order {
        let Some(&item) = items.get(idx) else {
            continue;
        };
        let rw = item.width + spacing;
        let rh = item.depth + spacing;

        let mut best: Option<(f64, f64, f64, f64, Rect2D, bool)> = None;

        for &fr in &free_rects {
            // Unrotated candidate
            if rw <= fr.w + EPS && rh <= fr.h + EPS {
                let (s1, s2) = score_rect(fr, rw, rh, heuristic);
                let cand = (
                    s1,
                    s2,
                    fr.y,
                    fr.x,
                    Rect2D {
                        x: fr.x,
                        y: fr.y,
                        w: rw,
                        h: rh,
                    },
                    false,
                );
                if is_better_candidate(&cand, &best) {
                    best = Some(cand);
                }
            }
            // 90-degree rotated candidate
            if allow_rot
                && (item.width - item.depth).abs() > 1e-6
                && rh <= fr.w + EPS
                && rw <= fr.h + EPS
            {
                let (s1, s2) = score_rect(fr, rh, rw, heuristic);
                let cand = (
                    s1,
                    s2,
                    fr.y,
                    fr.x,
                    Rect2D {
                        x: fr.x,
                        y: fr.y,
                        w: rh,
                        h: rw,
                    },
                    true,
                );
                if is_better_candidate(&cand, &best) {
                    best = Some(cand);
                }
            }
        }

        if let Some((_, _, _, _, placed_rect, rotated_90)) = best {
            let (pw, pd) = if rotated_90 {
                (item.depth, item.width)
            } else {
                (item.width, item.depth)
            };
            placements.push(PackPlacement {
                orig_index: item.orig_index,
                x: placed_rect.x,
                y: placed_rect.y,
                rotated_90,
            });
            used_w = used_w.max(placed_rect.x + pw);
            used_d = used_d.max(placed_rect.y + pd);

            // Split intersecting free rectangles into up to 4 maximal sub-rectangles.
            let mut next_free: Vec<Rect2D> = Vec::with_capacity(free_rects.len() + 8);
            for fr in &free_rects {
                if !fr.intersects(&placed_rect) {
                    next_free.push(*fr);
                    continue;
                }
                // Left strip
                if placed_rect.x > fr.x + EPS {
                    next_free.push(Rect2D {
                        x: fr.x,
                        y: fr.y,
                        w: placed_rect.x - fr.x,
                        h: fr.h,
                    });
                }
                // Right strip
                let pr_right = placed_rect.x + placed_rect.w;
                let fr_right = fr.x + fr.w;
                if pr_right < fr_right - EPS {
                    next_free.push(Rect2D {
                        x: pr_right,
                        y: fr.y,
                        w: fr_right - pr_right,
                        h: fr.h,
                    });
                }
                // Bottom strip
                if placed_rect.y > fr.y + EPS {
                    next_free.push(Rect2D {
                        x: fr.x,
                        y: fr.y,
                        w: fr.w,
                        h: placed_rect.y - fr.y,
                    });
                }
                // Top strip
                let pr_top = placed_rect.y + placed_rect.h;
                let fr_top = fr.y + fr.h;
                if pr_top < fr_top - EPS {
                    next_free.push(Rect2D {
                        x: fr.x,
                        y: pr_top,
                        w: fr.w,
                        h: fr_top - pr_top,
                    });
                }
            }

            // Prune redundant free rectangles completely contained inside another free rectangle.
            let mut keep = vec![true; next_free.len()];
            for i in 0..next_free.len() {
                if !keep.get(i).copied().unwrap_or(false) {
                    continue;
                }
                let Some(ri) = next_free.get(i) else {
                    continue;
                };
                for j in (i + 1)..next_free.len() {
                    if !keep.get(j).copied().unwrap_or(false) {
                        continue;
                    }
                    let Some(rj) = next_free.get(j) else {
                        continue;
                    };
                    if rj.contains(ri) {
                        if let Some(slot) = keep.get_mut(i) {
                            *slot = false;
                        }
                        break;
                    }
                    if ri.contains(rj) {
                        if let Some(slot) = keep.get_mut(j) {
                            *slot = false;
                        }
                    }
                }
            }
            free_rects.clear();
            for (r, k) in next_free.into_iter().zip(keep) {
                if k && r.w > EPS && r.h > EPS {
                    free_rects.push(r);
                }
            }
            // Deterministic sort of free rectangles.
            free_rects.sort_by(|a, b| {
                a.y.total_cmp(&b.y)
                    .then_with(|| a.x.total_cmp(&b.x))
                    .then_with(|| a.w.total_cmp(&b.w))
                    .then_with(|| a.h.total_cmp(&b.h))
            });
        } else {
            unplaced.push(item.orig_index);
        }
    }

    PackAttempt {
        placements,
        unplaced,
        used_w,
        used_d,
    }
}

#[inline]
fn score_rect(fr: Rect2D, rw: f64, rh: f64, heuristic: MaxRectsHeuristic) -> (f64, f64) {
    let rem_w = (fr.w - rw).max(0.0);
    let rem_h = (fr.h - rh).max(0.0);
    match heuristic {
        MaxRectsHeuristic::BestShortSideFit => (rem_w.min(rem_h), rem_w.max(rem_h)),
        MaxRectsHeuristic::BestAreaFit => ((fr.w * fr.h - rw * rh).max(0.0), rem_w.min(rem_h)),
        MaxRectsHeuristic::BottomLeft => (fr.y + rh, fr.x),
    }
}

#[inline]
fn is_better_candidate(
    cand: &(f64, f64, f64, f64, Rect2D, bool),
    best: &Option<(f64, f64, f64, f64, Rect2D, bool)>,
) -> bool {
    const TIE: f64 = 1e-7;
    let Some(b) = best else {
        return true;
    };
    if (cand.0 - b.0).abs() > TIE {
        return cand.0 < b.0;
    }
    if (cand.1 - b.1).abs() > TIE {
        return cand.1 < b.1;
    }
    if (cand.2 - b.2).abs() > TIE {
        return cand.2 < b.2;
    }
    if (cand.3 - b.3).abs() > TIE {
        return cand.3 < b.3;
    }
    !cand.5 && b.5
}

fn best_maxrects_pack(
    items: &[PackItem],
    bed_w: f64,
    bed_d: f64,
    spacing: f64,
    allow_rot: bool,
) -> PackAttempt {
    let mut order_max_side: Vec<usize> = (0..items.len()).collect();
    order_max_side.sort_by(|&a, &b| {
        let ia = items.get(a);
        let ib = items.get(b);
        match (ia, ib) {
            (Some(ia), Some(ib)) => ia
                .width
                .max(ia.depth)
                .total_cmp(&ib.width.max(ib.depth))
                .reverse()
                .then_with(|| (ib.width * ib.depth).total_cmp(&(ia.width * ia.depth)))
                .then_with(|| ib.height.total_cmp(&ia.height))
                .then_with(|| ia.orig_index.cmp(&ib.orig_index)),
            _ => a.cmp(&b),
        }
    });

    let mut order_area: Vec<usize> = (0..items.len()).collect();
    order_area.sort_by(|&a, &b| {
        let ia = items.get(a);
        let ib = items.get(b);
        match (ia, ib) {
            (Some(ia), Some(ib)) => (ib.width * ib.depth)
                .total_cmp(&(ia.width * ia.depth))
                .then_with(|| ib.width.max(ib.depth).total_cmp(&ia.width.max(ia.depth)))
                .then_with(|| ia.orig_index.cmp(&ib.orig_index)),
            _ => a.cmp(&b),
        }
    });

    let strategies: [(&[usize], MaxRectsHeuristic); 4] = [
        (&order_max_side, MaxRectsHeuristic::BestShortSideFit),
        (&order_area, MaxRectsHeuristic::BestAreaFit),
        (&order_max_side, MaxRectsHeuristic::BottomLeft),
        (&order_area, MaxRectsHeuristic::BestShortSideFit),
    ];

    let mut best: Option<PackAttempt> = None;
    for (order, heur) in strategies {
        let attempt = run_maxrects_pack(items, order, bed_w, bed_d, spacing, allow_rot, heur);
        let replace = match &best {
            None => true,
            Some(prev) => {
                if attempt.placements.len() != prev.placements.len() {
                    attempt.placements.len() > prev.placements.len()
                } else {
                    let area_new = attempt.used_w * attempt.used_d;
                    let area_old = prev.used_w * prev.used_d;
                    if (area_new - area_old).abs() > 1e-4 {
                        area_new < area_old
                    } else {
                        attempt.used_w.max(attempt.used_d) < prev.used_w.max(prev.used_d)
                    }
                }
            }
        };
        if replace {
            best = Some(attempt);
        }
    }

    best.unwrap_or(PackAttempt {
        placements: Vec::new(),
        unplaced: items.iter().map(|i| i.orig_index).collect(),
        used_w: 0.0,
        used_d: 0.0,
    })
}

/// Arrange all connected manifold solid components of `mesh` onto a 3D-printer build plate:
///
/// 1. Splits the assembly into connected solid components (preserving internal cavities & colors).
/// 2. Drops every component flat onto `Z = 0` (eliminating mid-air floating parts).
/// 3. Packs all parts inside `[0, bed_width_mm] x [0, bed_depth_mm]` with `>= spacing_mm`
///    pairwise clearance using deterministic 2D MaxRects bin packing.
/// 4. Verifies zero bounding-box overlaps and 100% build-bed containment on the output mesh,
///    and emits both the ready-to-slice combined mesh and a detailed Assembly BOM.
pub fn arrange_build_plate(mesh: &TriangleMesh, opts: &PlateOptions) -> ScadResult<PlateResult> {
    if !opts.bed_width_mm.is_finite() || opts.bed_width_mm <= 0.0 {
        return Err(ScadError::EvalError(format!(
            "invalid bed_width_mm: {}",
            opts.bed_width_mm
        )));
    }
    if !opts.bed_depth_mm.is_finite() || opts.bed_depth_mm <= 0.0 {
        return Err(ScadError::EvalError(format!(
            "invalid bed_depth_mm: {}",
            opts.bed_depth_mm
        )));
    }
    if let Some(h) = opts.bed_height_mm {
        if !h.is_finite() || h <= 0.0 {
            return Err(ScadError::EvalError(format!("invalid bed_height_mm: {h}")));
        }
    }
    if !opts.spacing_mm.is_finite() || opts.spacing_mm < 0.0 {
        return Err(ScadError::EvalError(format!(
            "invalid spacing_mm: {}",
            opts.spacing_mm
        )));
    }

    let components = extract_solid_components(mesh);
    let total_parts = components.len();
    if total_parts == 0 {
        return Ok(PlateResult {
            mesh: TriangleMesh::empty(),
            bom: PlateBom {
                bed_width_mm: round3(opts.bed_width_mm),
                bed_depth_mm: round3(opts.bed_depth_mm),
                bed_height_mm: opts.bed_height_mm.map(round3),
                spacing_mm: round3(opts.spacing_mm),
                all_fit: true,
                total_parts: 0,
                placed_parts: 0,
                overflow_parts: 0,
                zero_overlaps_verified: true,
                bed_contained_verified: true,
                floating_parts_eliminated: 0,
                used_footprint_mm: [0.0, 0.0],
                bed_utilization_pct: 0.0,
                total_triangles: 0,
                total_volume_mm3: 0.0,
                total_volume_cm3: 0.0,
                total_pla_mass_g: 0.0,
                total_petg_mass_g: 0.0,
                parts: Vec::new(),
                overflows: Vec::new(),
            },
        });
    }

    let mut packable: Vec<PackItem> = Vec::with_capacity(total_parts);
    let mut overflows: Vec<PlateOverflowPart> = Vec::new();

    for (idx, comp) in components.iter().enumerate() {
        let dims = [
            (comp.original_aabb.max[0] - comp.original_aabb.min[0]).max(0.0),
            (comp.original_aabb.max[1] - comp.original_aabb.min[1]).max(0.0),
            (comp.original_aabb.max[2] - comp.original_aabb.min[2]).max(0.0),
        ];
        if let Some(max_h) = opts.bed_height_mm {
            if dims[2] > max_h + 1e-6 {
                overflows.push(PlateOverflowPart {
                    part_id: format!("part_{:02}", idx + 1),
                    index: idx,
                    dimensions_mm: [round3(dims[0]), round3(dims[1]), round3(dims[2])],
                    volume_mm3: round3(comp.signed_volume.abs()),
                    reason: format!(
                        "part height {:.2} mm exceeds bed Z limit {:.2} mm",
                        dims[2], max_h
                    ),
                });
                continue;
            }
        }
        let fits_native =
            dims[0] <= opts.bed_width_mm + 1e-6 && dims[1] <= opts.bed_depth_mm + 1e-6;
        let fits_rot = opts.allow_rotation_90
            && dims[1] <= opts.bed_width_mm + 1e-6
            && dims[0] <= opts.bed_depth_mm + 1e-6;
        if !fits_native && !fits_rot {
            overflows.push(PlateOverflowPart {
                part_id: format!("part_{:02}", idx + 1),
                index: idx,
                dimensions_mm: [round3(dims[0]), round3(dims[1]), round3(dims[2])],
                volume_mm3: round3(comp.signed_volume.abs()),
                reason: format!(
                    "part footprint {:.2}x{:.2} mm exceeds build bed {:.2}x{:.2} mm",
                    dims[0], dims[1], opts.bed_width_mm, opts.bed_depth_mm
                ),
            });
            continue;
        }
        packable.push(PackItem {
            orig_index: idx,
            width: dims[0],
            depth: dims[1],
            height: dims[2],
        });
    }

    let packed = best_maxrects_pack(
        &packable,
        opts.bed_width_mm,
        opts.bed_depth_mm,
        opts.spacing_mm,
        opts.allow_rotation_90,
    );

    for idx in packed.unplaced {
        if let Some(comp) = components.get(idx) {
            let dims = [
                (comp.original_aabb.max[0] - comp.original_aabb.min[0]).max(0.0),
                (comp.original_aabb.max[1] - comp.original_aabb.min[1]).max(0.0),
                (comp.original_aabb.max[2] - comp.original_aabb.min[2]).max(0.0),
            ];
            overflows.push(PlateOverflowPart {
                part_id: format!("part_{:02}", idx + 1),
                index: idx,
                dimensions_mm: [round3(dims[0]), round3(dims[1]), round3(dims[2])],
                volume_mm3: round3(comp.signed_volume.abs()),
                reason: format!(
                    "insufficient remaining space on {:.1}x{:.1} mm bed with {:.1} mm spacing",
                    opts.bed_width_mm, opts.bed_depth_mm, opts.spacing_mm
                ),
            });
        }
    }
    overflows.sort_by_key(|o| o.index);

    // Build transformed placed meshes and per-part BOM entries sorted deterministically by part index.
    let mut placement_by_idx: BTreeMap<usize, PackPlacement> = BTreeMap::new();
    for pl in packed.placements {
        placement_by_idx.insert(pl.orig_index, pl);
    }

    let has_any_color = components
        .iter()
        .any(|c| !c.mesh.triangle_colors.is_empty());
    let default_rgba = crate::render::OPENSCAD_DEFAULT_COLOR;

    let mut combined_verts: Vec<Vec3> = Vec::new();
    let mut combined_tris: Vec<[usize; 3]> = Vec::new();
    let mut combined_colors: Vec<Option<[u8; 4]>> = Vec::new();
    let mut part_entries: Vec<PlatePartPlacement> = Vec::with_capacity(placement_by_idx.len());
    let mut placed_aabbs: Vec<Aabb> = Vec::with_capacity(placement_by_idx.len());
    let mut floating_eliminated = 0usize;

    for (idx, pl) in placement_by_idx {
        let Some(comp) = components.get(idx) else {
            continue;
        };
        let mut part_mesh = comp.mesh.clone();
        if pl.rotated_90 {
            // Exact 90-degree CCW rotation around Z: (x, y, z) -> (-y, x, z)
            for v in &mut part_mesh.vertices {
                *v = Vec3(-v.1, v.0, v.2);
            }
        }
        let rot_aabb = part_mesh.aabb();
        let tx = pl.x - rot_aabb.min[0];
        let ty = pl.y - rot_aabb.min[1];
        let tz = -rot_aabb.min[2];
        part_mesh.transform(&Mat4::translate(tx, ty, tz));

        // Snap near-zero Z vertices cleanly to exact 0.0 to avoid -0.0 / 1e-16 noise.
        for v in &mut part_mesh.vertices {
            if v.2.abs() < 1e-11 {
                v.2 = 0.0;
            }
        }

        let placed_aabb = part_mesh.aabb();
        placed_aabbs.push(placed_aabb);

        if comp.original_aabb.min[2] > 0.05 {
            floating_eliminated += 1;
        }

        let overhangs = analyze_overhangs(
            &part_mesh,
            comp.surface_area,
            opts.max_overhang_deg,
            0.05,
            0,
        );
        let vol_mm3 = comp.signed_volume.abs();
        let vol_cm3 = vol_mm3 / 1000.0;
        let pla_g = round2(vol_cm3 * 1.24);
        let petg_g = round2(vol_cm3 * 1.27);
        let placed_dims = [
            round3((placed_aabb.max[0] - placed_aabb.min[0]).max(0.0)),
            round3((placed_aabb.max[1] - placed_aabb.min[1]).max(0.0)),
            round3((placed_aabb.max[2] - placed_aabb.min[2]).max(0.0)),
        ];

        part_entries.push(PlatePartPlacement {
            part_id: format!("part_{:02}", idx + 1),
            index: idx,
            triangle_count: part_mesh.triangles.len(),
            original_bbox_min: [
                round3(comp.original_aabb.min[0]),
                round3(comp.original_aabb.min[1]),
                round3(comp.original_aabb.min[2]),
            ],
            original_bbox_max: [
                round3(comp.original_aabb.max[0]),
                round3(comp.original_aabb.max[1]),
                round3(comp.original_aabb.max[2]),
            ],
            bed_bbox_min: [
                round3(placed_aabb.min[0]),
                round3(placed_aabb.min[1]),
                round3(placed_aabb.min[2]),
            ],
            bed_bbox_max: [
                round3(placed_aabb.max[0]),
                round3(placed_aabb.max[1]),
                round3(placed_aabb.max[2]),
            ],
            bed_center_xy: [
                round3(0.5 * (placed_aabb.min[0] + placed_aabb.max[0])),
                round3(0.5 * (placed_aabb.min[1] + placed_aabb.max[1])),
            ],
            translation_mm: [round3(tx), round3(ty), round3(tz)],
            rotated_90_z: pl.rotated_90,
            z_dropped_mm: round3(comp.original_aabb.min[2]),
            dimensions_mm: placed_dims,
            volume_mm3: round3(vol_mm3),
            surface_area_mm2: round3(comp.surface_area),
            pla_mass_g: pla_g,
            petg_mass_g: petg_g,
            overhang_area_pct: overhangs.overhang_area_pct,
            needs_supports: overhangs.needs_supports,
            color_hex: comp.dominant_color.clone(),
        });

        let base_v = combined_verts.len();
        combined_verts.extend_from_slice(&part_mesh.vertices);
        for (ti, &[a, b, c]) in part_mesh.triangles.iter().enumerate() {
            combined_tris.push([base_v + a, base_v + b, base_v + c]);
            if has_any_color {
                combined_colors.push(Some(part_mesh.color_of(ti).unwrap_or(default_rgba)));
            }
        }
    }

    // Formal post-packing verification directly on placed mesh AABBs.
    const VERIFY_EPS: f64 = 1e-4;
    let mut zero_overlaps_verified = true;
    for i in 0..placed_aabbs.len() {
        let Some(a) = placed_aabbs.get(i) else {
            continue;
        };
        for b in placed_aabbs.iter().skip(i + 1) {
            let separated_x = a.max[0] + opts.spacing_mm - VERIFY_EPS <= b.min[0]
                || b.max[0] + opts.spacing_mm - VERIFY_EPS <= a.min[0];
            let separated_y = a.max[1] + opts.spacing_mm - VERIFY_EPS <= b.min[1]
                || b.max[1] + opts.spacing_mm - VERIFY_EPS <= a.min[1];
            if !separated_x && !separated_y {
                zero_overlaps_verified = false;
            }
        }
    }

    let mut bed_contained_verified = true;
    for a in &placed_aabbs {
        let xy_ok = a.min[0] >= -VERIFY_EPS
            && a.min[1] >= -VERIFY_EPS
            && a.max[0] <= opts.bed_width_mm + VERIFY_EPS
            && a.max[1] <= opts.bed_depth_mm + VERIFY_EPS;
        let z_ok = a.min[2].abs() <= VERIFY_EPS
            && opts
                .bed_height_mm
                .is_none_or(|max_h| a.max[2] <= max_h + VERIFY_EPS);
        if !xy_ok || !z_ok {
            bed_contained_verified = false;
        }
    }

    let plate_mesh = TriangleMesh {
        vertices: combined_verts,
        triangles: combined_tris,
        triangle_colors: if has_any_color {
            combined_colors
        } else {
            Vec::new()
        },
    };
    let plate_metrics = analyze_mesh(&plate_mesh);

    let total_vol_mm3 = round3(plate_metrics.volume);
    let total_vol_cm3 = round3(plate_metrics.volume / 1000.0);
    let used_area = placed_aabbs
        .iter()
        .map(|a| (a.max[0] - a.min[0]).max(0.0) * (a.max[1] - a.min[1]).max(0.0))
        .sum::<f64>();
    let bed_area = (opts.bed_width_mm * opts.bed_depth_mm).max(1e-9);
    let utilization_pct = round2(((used_area / bed_area) * 100.0).clamp(0.0, 100.0));

    let bom = PlateBom {
        bed_width_mm: round3(opts.bed_width_mm),
        bed_depth_mm: round3(opts.bed_depth_mm),
        bed_height_mm: opts.bed_height_mm.map(round3),
        spacing_mm: round3(opts.spacing_mm),
        all_fit: overflows.is_empty(),
        total_parts,
        placed_parts: part_entries.len(),
        overflow_parts: overflows.len(),
        zero_overlaps_verified,
        bed_contained_verified,
        floating_parts_eliminated: floating_eliminated,
        used_footprint_mm: [round3(packed.used_w), round3(packed.used_d)],
        bed_utilization_pct: utilization_pct,
        total_triangles: plate_mesh.triangles.len(),
        total_volume_mm3: total_vol_mm3,
        total_volume_cm3: total_vol_cm3,
        total_pla_mass_g: round2(total_vol_cm3 * 1.24),
        total_petg_mass_g: round2(total_vol_cm3 * 1.27),
        parts: part_entries,
        overflows,
    };

    Ok(PlateResult {
        mesh: plate_mesh,
        bom,
    })
}
