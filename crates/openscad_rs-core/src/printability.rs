use crate::math::{Aabb, Vec3};
use crate::mesh::{analyze_mesh, MeshMetrics, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// Options controlling 3D-printability preflight checks (`openscad-rs check-print`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PrintCheckOptions {
    /// Maximum unsupported overhang angle from vertical in degrees (default: `45.0`).
    pub max_overhang_deg: f64,
    /// Minimum acceptable wall thickness in millimeters (default: `0.8`).
    pub min_wall_mm: f64,
    /// Material fill percentage `0.0..=100.0` used for filament mass/cost estimates (default: `100.0`).
    pub infill_pct: f64,
    /// Height tolerance above the model bottom plane considered sitting on the build plate (mm).
    pub bed_tolerance_mm: f64,
}

impl Default for PrintCheckOptions {
    fn default() -> Self {
        Self {
            max_overhang_deg: 45.0,
            min_wall_mm: 0.8,
            infill_pct: 100.0,
            bed_tolerance_mm: 0.05,
        }
    }
}

/// Build-plate fit verification against a standard 3D printer volume.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BuildPlateFit {
    pub name: String,
    pub plate_mm: [f64; 3],
    pub fits: bool,
    pub fits_rotated_xy: bool,
    pub margin_mm: [f64; 3],
}

/// Filament volume, mass, spool length, and material cost estimate.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FilamentEstimate {
    pub material: String,
    pub density_g_cm3: f64,
    pub cost_per_kg_usd: f64,
    pub volume_cm3: f64,
    pub mass_g: f64,
    pub filament_length_m_175mm: f64,
    pub estimated_cost_usd: f64,
}

/// Overhang facet and bed-contact analysis for FDM/SLA printing.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct OverhangReport {
    pub threshold_deg: f64,
    pub worst_overhang_deg: f64,
    pub overhang_triangles: usize,
    pub overhang_area_mm2: f64,
    pub overhang_area_pct: f64,
    pub bed_contact_area_mm2: f64,
    pub needs_supports: bool,
}

/// Opposing-surface BVH raycast wall-thickness analysis.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct WallThicknessReport {
    pub threshold_mm: f64,
    pub sampled_facets: usize,
    pub min_wall_mm: Option<f64>,
    pub median_wall_mm: Option<f64>,
    pub thin_wall_facets: usize,
    pub thin_wall_area_mm2: f64,
    pub thin_wall_area_pct: f64,
    pub has_thin_walls: bool,
}

/// Summary of an individual edge-connected mesh component / shell.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ComponentSummary {
    pub index: usize,
    pub triangle_count: usize,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub dimensions_mm: [f64; 3],
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub z_clearance_mm: f64,
    pub is_floating: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub color_hex: Option<String>,
}

/// Actionable diagnostic issue emitted by [`check_printability`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PrintIssue {
    pub severity: String,
    pub code: String,
    pub message: String,
}

/// Complete 3D-printability preflight report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PrintabilityReport {
    pub printable: bool,
    pub ready_without_supports: bool,
    pub metrics: MeshMetrics,
    pub dimensions_mm: [f64; 3],
    pub volume_mm3: f64,
    pub volume_cm3: f64,
    pub connected_components: usize,
    pub floating_islands: usize,
    pub build_plates: Vec<BuildPlateFit>,
    pub overhangs: OverhangReport,
    pub wall_thickness: WallThicknessReport,
    pub filament_estimates: Vec<FilamentEstimate>,
    pub components: Vec<ComponentSummary>,
    pub issues: Vec<PrintIssue>,
}

/// Part entry in a parametric assembly Bill of Materials (BOM).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BomPart {
    pub part_id: String,
    pub component_index: usize,
    pub color_hex: String,
    pub triangle_count: usize,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub dimensions_mm: [f64; 3],
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub pla_mass_g: f64,
    pub petg_mass_g: f64,
}

/// Material/color rollup entry in an [`AssemblyBom`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BomColorGroup {
    pub color_hex: String,
    pub part_count: usize,
    pub volume_mm3: f64,
    pub pla_mass_g: f64,
    pub petg_mass_g: f64,
}

/// Structured parametric assembly Bill of Materials (BOM).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AssemblyBom {
    pub total_parts: usize,
    pub total_triangles: usize,
    pub total_volume_mm3: f64,
    pub total_volume_cm3: f64,
    pub total_surface_area_mm2: f64,
    pub overall_bbox_min: [f64; 3],
    pub overall_bbox_max: [f64; 3],
    pub overall_dimensions_mm: [f64; 3],
    pub pla_mass_g: f64,
    pub petg_mass_g: f64,
    pub parts: Vec<BomPart>,
    pub color_groups: Vec<BomColorGroup>,
}

const STANDARD_BUILD_PLATES: [(&str, [f64; 3]); 2] = [
    ("220x220x250", [220.0, 220.0, 250.0]),
    ("256x256x256", [256.0, 256.0, 256.0]),
];

const FILAMENT_MATERIALS: [(&str, f64, f64); 4] = [
    ("PLA", 1.24, 20.0),
    ("PETG", 1.27, 24.0),
    ("ABS", 1.04, 22.0),
    ("TPU", 1.21, 32.0),
];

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

fn compute_components(mesh: &TriangleMesh, bed_tol: f64) -> Vec<ComponentSummary> {
    let f_count = mesh.triangles.len();
    if f_count == 0 {
        return Vec::new();
    }

    let global_aabb = mesh.aabb();
    let global_z_min = if global_aabb.is_empty() {
        0.0
    } else {
        global_aabb.min[2]
    };

    // Build edge-to-triangle adjacency map deterministically.
    let mut edge_to_tris: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            let key = (u.min(v), u.max(v));
            edge_to_tris.entry(key).or_default().push(ti);
        }
    }

    let mut visited = vec![false; f_count];
    let mut comps = Vec::new();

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
        let mut area = 0.0f64;
        let mut color_counts: BTreeMap<[u8; 4], usize> = BTreeMap::new();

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
                    area += 0.5 * (b - a).cross(c - a).length();
                }
                if let Some(rgba) = mesh.color_of(ti) {
                    *color_counts.entry(rgba).or_insert(0) += 1;
                }
                for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
                    let key = (u.min(v), u.max(v));
                    if let Some(neighbors) = edge_to_tris.get(&key) {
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

        let (bmin, bmax) = if aabb.is_empty() {
            ([0.0; 3], [0.0; 3])
        } else {
            (aabb.min, aabb.max)
        };
        let dims = [
            round3((bmax[0] - bmin[0]).max(0.0)),
            round3((bmax[1] - bmin[1]).max(0.0)),
            round3((bmax[2] - bmin[2]).max(0.0)),
        ];
        let z_clearance = (bmin[2] - global_z_min).max(0.0);
        let dominant_color = color_counts
            .into_iter()
            .max_by(|a, b| a.1.cmp(&b.1).then_with(|| b.0.cmp(&a.0)))
            .map(|(rgba, _)| format_rgba_hex(rgba));

        comps.push(ComponentSummary {
            index: comps.len(),
            triangle_count: queue.len(),
            bbox_min: [round3(bmin[0]), round3(bmin[1]), round3(bmin[2])],
            bbox_max: [round3(bmax[0]), round3(bmax[1]), round3(bmax[2])],
            dimensions_mm: dims,
            volume_mm3: round3((vol6 / 6.0).abs()),
            surface_area_mm2: round3(area),
            z_clearance_mm: round3(z_clearance),
            is_floating: z_clearance > bed_tol,
            color_hex: dominant_color,
        });
    }

    // Deterministic ordering by (z_min, x_min, y_min, -volume) so component IDs stay stable.
    comps.sort_by(|a, b| {
        a.bbox_min[2]
            .total_cmp(&b.bbox_min[2])
            .then_with(|| a.bbox_min[0].total_cmp(&b.bbox_min[0]))
            .then_with(|| a.bbox_min[1].total_cmp(&b.bbox_min[1]))
            .then_with(|| b.volume_mm3.total_cmp(&a.volume_mm3))
    });
    for (idx, comp) in comps.iter_mut().enumerate() {
        comp.index = idx;
    }
    comps
}

// ============================================================================
// Compact Deterministic Triangle BVH for Fast Opposing-Wall Thickness Raycasts
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct TriRecord {
    tri_idx: usize,
    v0: Vec3,
    e1: Vec3,
    e2: Vec3,
    normal: Vec3,
    centroid: Vec3,
    area: f64,
    aabb: Aabb,
}

#[derive(Debug, Clone)]
enum BvhNode {
    Leaf {
        aabb: Aabb,
        start: usize,
        len: usize,
    },
    Internal {
        aabb: Aabb,
        left: usize,
        right: usize,
    },
}

struct TriBvh {
    records: Vec<TriRecord>,
    nodes: Vec<BvhNode>,
    root: Option<usize>,
}

impl TriBvh {
    fn build(mesh: &TriangleMesh) -> Self {
        let mut records = Vec::with_capacity(mesh.triangles.len());
        for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
            let (Some(&a), Some(&b), Some(&c)) = (
                mesh.vertices.get(i0),
                mesh.vertices.get(i1),
                mesh.vertices.get(i2),
            ) else {
                continue;
            };
            if !a.is_finite() || !b.is_finite() || !c.is_finite() {
                continue;
            }
            let e1 = b - a;
            let e2 = c - a;
            let cross = e1.cross(e2);
            let cross_len = cross.length();
            if cross_len <= 1e-12 || !cross_len.is_finite() {
                continue;
            }
            let normal = cross.scale(1.0 / cross_len);
            let centroid = Vec3(
                (a.0 + b.0 + c.0) / 3.0,
                (a.1 + b.1 + c.1) / 3.0,
                (a.2 + b.2 + c.2) / 3.0,
            );
            let mut aabb = Aabb::empty();
            aabb.expand_point(a);
            aabb.expand_point(b);
            aabb.expand_point(c);
            records.push(TriRecord {
                tri_idx: ti,
                v0: a,
                e1,
                e2,
                normal,
                centroid,
                area: 0.5 * cross_len,
                aabb,
            });
        }
        let mut bvh = Self {
            records,
            nodes: Vec::new(),
            root: None,
        };
        let len = bvh.records.len();
        if len > 0 {
            let r = bvh.build_node(0, len, 0);
            bvh.root = Some(r);
        }
        bvh
    }

    fn build_node(&mut self, start: usize, end: usize, depth: usize) -> usize {
        let mut bounds = Aabb::empty();
        let mut cent_bounds = Aabb::empty();
        if let Some(slice) = self.records.get(start..end) {
            for r in slice {
                bounds.expand_aabb(&r.aabb);
                cent_bounds.expand_point(r.centroid);
            }
        }
        let len = end.saturating_sub(start);
        if len <= 8 || depth >= 32 {
            let idx = self.nodes.len();
            self.nodes.push(BvhNode::Leaf {
                aabb: bounds,
                start,
                len,
            });
            return idx;
        }

        let ext_x = cent_bounds.max[0] - cent_bounds.min[0];
        let ext_y = cent_bounds.max[1] - cent_bounds.min[1];
        let ext_z = cent_bounds.max[2] - cent_bounds.min[2];
        let axis = if ext_x >= ext_y && ext_x >= ext_z {
            0usize
        } else if ext_y >= ext_z {
            1usize
        } else {
            2usize
        };
        let mid = start + len / 2;
        if let Some(slice) = self.records.get_mut(start..end) {
            slice.sort_by(|a, b| {
                let ca = match axis {
                    0 => a.centroid.0,
                    1 => a.centroid.1,
                    _ => a.centroid.2,
                };
                let cb = match axis {
                    0 => b.centroid.0,
                    1 => b.centroid.1,
                    _ => b.centroid.2,
                };
                ca.total_cmp(&cb).then_with(|| a.tri_idx.cmp(&b.tri_idx))
            });
        }

        let left = self.build_node(start, mid, depth + 1);
        let right = self.build_node(mid, end, depth + 1);
        let idx = self.nodes.len();
        self.nodes.push(BvhNode::Internal {
            aabb: bounds,
            left,
            right,
        });
        idx
    }

    /// Cast a ray `(origin, dir)` and return the nearest opposing-wall hit distance `t > t_min`.
    fn raycast_opposing_wall(
        &self,
        origin: Vec3,
        dir: Vec3,
        skip_tri_idx: usize,
        t_min: f64,
    ) -> Option<f64> {
        let root = self.root?;
        let inv_dir = [
            if dir.0.abs() > 1e-12 {
                1.0 / dir.0
            } else {
                f64::INFINITY
            },
            if dir.1.abs() > 1e-12 {
                1.0 / dir.1
            } else {
                f64::INFINITY
            },
            if dir.2.abs() > 1e-12 {
                1.0 / dir.2
            } else {
                f64::INFINITY
            },
        ];

        let mut best_t = f64::INFINITY;
        let mut stack = Vec::with_capacity(64);
        stack.push(root);

        while let Some(node_idx) = stack.pop() {
            let Some(node) = self.nodes.get(node_idx) else {
                continue;
            };
            let aabb = match node {
                BvhNode::Leaf { aabb, .. } | BvhNode::Internal { aabb, .. } => aabb,
            };
            if !ray_intersects_aabb(origin, inv_dir, aabb, t_min, best_t) {
                continue;
            }
            match *node {
                BvhNode::Leaf { start, len, .. } => {
                    if let Some(slice) = self.records.get(start..start + len) {
                        for rec in slice {
                            if rec.tri_idx == skip_tri_idx {
                                continue;
                            }
                            // Opposing exit wall has outward normal aligned with inward ray direction.
                            if dir.dot(rec.normal) <= 0.35 {
                                continue;
                            }
                            if let Some(t) = ray_triangle_intersect(origin, dir, rec, t_min, best_t)
                            {
                                if t < best_t {
                                    best_t = t;
                                }
                            }
                        }
                    }
                }
                BvhNode::Internal { left, right, .. } => {
                    stack.push(left);
                    stack.push(right);
                }
            }
        }

        if best_t.is_finite() {
            Some(best_t)
        } else {
            None
        }
    }
}

#[inline]
fn ray_intersects_aabb(
    origin: Vec3,
    inv_dir: [f64; 3],
    aabb: &Aabb,
    t_min_in: f64,
    t_max_in: f64,
) -> bool {
    let orig = [origin.0, origin.1, origin.2];
    let mut tmin = t_min_in;
    let mut tmax = t_max_in;
    for axis in 0..3 {
        let inv = inv_dir[axis];
        if inv.is_finite() {
            let t0 = (aabb.min[axis] - orig[axis]) * inv;
            let t1 = (aabb.max[axis] - orig[axis]) * inv;
            let lo = t0.min(t1);
            let hi = t0.max(t1);
            tmin = tmin.max(lo);
            tmax = tmax.min(hi);
            if tmax < tmin {
                return false;
            }
        } else if orig[axis] < aabb.min[axis] - 1e-9 || orig[axis] > aabb.max[axis] + 1e-9 {
            return false;
        }
    }
    tmax >= tmin.max(0.0)
}

#[inline]
fn ray_triangle_intersect(
    origin: Vec3,
    dir: Vec3,
    rec: &TriRecord,
    t_min: f64,
    t_max: f64,
) -> Option<f64> {
    let pvec = dir.cross(rec.e2);
    let det = rec.e1.dot(pvec);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = origin - rec.v0;
    let u = tvec.dot(pvec) * inv_det;
    if !(-1e-6..=1.0 + 1e-6).contains(&u) {
        return None;
    }
    let qvec = tvec.cross(rec.e1);
    let v = dir.dot(qvec) * inv_det;
    if v < -1e-6 || u + v > 1.0 + 1e-6 {
        return None;
    }
    let t = rec.e2.dot(qvec) * inv_det;
    if t > t_min && t < t_max {
        Some(t)
    } else {
        None
    }
}

fn analyze_wall_thickness(mesh: &TriangleMesh, threshold_mm: f64) -> WallThicknessReport {
    if mesh.is_empty() {
        return WallThicknessReport {
            threshold_mm: round3(threshold_mm),
            sampled_facets: 0,
            min_wall_mm: None,
            median_wall_mm: None,
            thin_wall_facets: 0,
            thin_wall_area_mm2: 0.0,
            thin_wall_area_pct: 0.0,
            has_thin_walls: false,
        };
    }

    let bvh = TriBvh::build(mesh);
    let total_recs = bvh.records.len();
    if total_recs == 0 {
        return WallThicknessReport {
            threshold_mm: round3(threshold_mm),
            sampled_facets: 0,
            min_wall_mm: None,
            median_wall_mm: None,
            thin_wall_facets: 0,
            thin_wall_area_mm2: 0.0,
            thin_wall_area_pct: 0.0,
            has_thin_walls: false,
        };
    }

    // Deterministic stride keeps runtime under a few ms even for 20k+ triangle stress meshes.
    const MAX_SAMPLES: usize = 2048;
    let stride = (total_recs / MAX_SAMPLES).max(1);
    const RAY_EPS: f64 = 1e-4;

    let mut samples: Vec<f64> = Vec::with_capacity(total_recs.min(MAX_SAMPLES));
    let mut thin_facets = 0usize;
    let mut thin_area = 0.0f64;
    let mut sampled_area = 0.0f64;

    for (idx, rec) in bvh.records.iter().enumerate() {
        if idx % stride != 0 {
            continue;
        }
        let inward = -rec.normal;
        let origin = rec.centroid + inward.scale(RAY_EPS);
        if let Some(hit_t) = bvh.raycast_opposing_wall(origin, inward, rec.tri_idx, RAY_EPS) {
            let thickness = hit_t + RAY_EPS;
            samples.push(thickness);
            sampled_area += rec.area;
            if thickness + 1e-4 < threshold_mm {
                thin_facets += 1;
                thin_area += rec.area;
            }
        }
    }

    if samples.is_empty() {
        return WallThicknessReport {
            threshold_mm: round3(threshold_mm),
            sampled_facets: 0,
            min_wall_mm: None,
            median_wall_mm: None,
            thin_wall_facets: 0,
            thin_wall_area_mm2: 0.0,
            thin_wall_area_pct: 0.0,
            has_thin_walls: false,
        };
    }

    samples.sort_by(f64::total_cmp);
    let min_wall = samples.first().copied().map(round3);
    let median_wall = samples.get(samples.len() / 2).copied().map(round3);
    let thin_pct = if sampled_area > 1e-12 {
        (thin_area / sampled_area) * 100.0
    } else {
        0.0
    };
    let scale_factor = stride as f64;
    WallThicknessReport {
        threshold_mm: round3(threshold_mm),
        sampled_facets: samples.len(),
        min_wall_mm: min_wall,
        median_wall_mm: median_wall,
        thin_wall_facets: thin_facets,
        thin_wall_area_mm2: round3(thin_area * scale_factor),
        thin_wall_area_pct: round2(thin_pct.clamp(0.0, 100.0)),
        has_thin_walls: thin_facets > 0,
    }
}

pub(crate) fn analyze_overhangs(
    mesh: &TriangleMesh,
    total_surface_area: f64,
    threshold_deg: f64,
    bed_tol: f64,
    floating_islands: usize,
) -> OverhangReport {
    let clamped_threshold = threshold_deg.clamp(0.0, 90.0);
    if mesh.is_empty() {
        return OverhangReport {
            threshold_deg: round2(clamped_threshold),
            worst_overhang_deg: 0.0,
            overhang_triangles: 0,
            overhang_area_mm2: 0.0,
            overhang_area_pct: 0.0,
            bed_contact_area_mm2: 0.0,
            needs_supports: false,
        };
    }

    let aabb = mesh.aabb();
    let z_min = if aabb.is_empty() { 0.0 } else { aabb.min[2] };
    let sin_threshold = clamped_threshold.to_radians().sin();

    let mut worst_deg = 0.0f64;
    let mut overhang_tris = 0usize;
    let mut overhang_area = 0.0f64;
    let mut bed_area = 0.0f64;

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };
        let cross = (b - a).cross(c - a);
        let len = cross.length();
        if len <= 1e-12 || !len.is_finite() {
            continue;
        }
        let area = 0.5 * len;
        let nz = cross.2 / len;
        if nz >= -1e-6 {
            continue;
        }
        let tri_max_z = a.2.max(b.2).max(c.2);
        // Facets sitting directly on the build plate are bed contact, not unsupported overhangs.
        if tri_max_z <= z_min + bed_tol && nz < -0.95 {
            bed_area += area;
            continue;
        }
        let down = (-nz).clamp(0.0, 1.0);
        let deg = down.asin().to_degrees();
        if deg > worst_deg {
            worst_deg = deg;
        }
        if down > sin_threshold + 1e-4 {
            overhang_tris += 1;
            overhang_area += area;
        }
    }

    let pct = if total_surface_area > 1e-12 {
        (overhang_area / total_surface_area) * 100.0
    } else {
        0.0
    };

    OverhangReport {
        threshold_deg: round2(clamped_threshold),
        worst_overhang_deg: round2(worst_deg),
        overhang_triangles: overhang_tris,
        overhang_area_mm2: round3(overhang_area),
        overhang_area_pct: round2(pct.clamp(0.0, 100.0)),
        bed_contact_area_mm2: round3(bed_area),
        needs_supports: overhang_tris > 0 || floating_islands > 0,
    }
}

fn compute_filament_estimates(volume_mm3: f64, infill_pct: f64) -> Vec<FilamentEstimate> {
    let fill_ratio = (infill_pct.clamp(0.0, 100.0)) / 100.0;
    let eff_vol_mm3 = volume_mm3.max(0.0) * fill_ratio;
    let vol_cm3 = eff_vol_mm3 / 1000.0;
    // Standard 1.75 mm filament cross-sectional area = pi * (1.75 / 2)^2 mm^2
    let filament_area_mm2 = PI * (0.875 * 0.875);
    let length_m = eff_vol_mm3 / (filament_area_mm2 * 1000.0);

    FILAMENT_MATERIALS
        .iter()
        .map(|&(name, density, cost_per_kg)| {
            let mass_g = vol_cm3 * density;
            let cost_usd = (mass_g / 1000.0) * cost_per_kg;
            FilamentEstimate {
                material: name.to_string(),
                density_g_cm3: density,
                cost_per_kg_usd: cost_per_kg,
                volume_cm3: round3(vol_cm3),
                mass_g: round2(mass_g),
                filament_length_m_175mm: round3(length_m),
                estimated_cost_usd: round3(cost_usd),
            }
        })
        .collect()
}

/// Run a full FDM/SLA 3D-printability preflight check on a [`TriangleMesh`].
pub fn check_printability(mesh: &TriangleMesh, opts: &PrintCheckOptions) -> PrintabilityReport {
    let metrics = analyze_mesh(mesh);
    let dims = [
        round3((metrics.bbox_max[0] - metrics.bbox_min[0]).max(0.0)),
        round3((metrics.bbox_max[1] - metrics.bbox_min[1]).max(0.0)),
        round3((metrics.bbox_max[2] - metrics.bbox_min[2]).max(0.0)),
    ];

    let components = compute_components(mesh, opts.bed_tolerance_mm);
    let floating_islands = components.iter().filter(|c| c.is_floating).count();

    let build_plates: Vec<BuildPlateFit> = STANDARD_BUILD_PLATES
        .iter()
        .map(|&(name, plate)| {
            let fits_native = dims[0] <= plate[0] + 1e-6
                && dims[1] <= plate[1] + 1e-6
                && dims[2] <= plate[2] + 1e-6;
            let fits_rot = dims[1] <= plate[0] + 1e-6
                && dims[0] <= plate[1] + 1e-6
                && dims[2] <= plate[2] + 1e-6;
            BuildPlateFit {
                name: name.to_string(),
                plate_mm: plate,
                fits: fits_native,
                fits_rotated_xy: fits_rot,
                margin_mm: [
                    round3(plate[0] - dims[0]),
                    round3(plate[1] - dims[1]),
                    round3(plate[2] - dims[2]),
                ],
            }
        })
        .collect();

    let overhangs = analyze_overhangs(
        mesh,
        metrics.surface_area,
        opts.max_overhang_deg,
        opts.bed_tolerance_mm,
        floating_islands,
    );
    let wall_thickness = analyze_wall_thickness(mesh, opts.min_wall_mm);
    let filament_estimates = compute_filament_estimates(metrics.volume, opts.infill_pct);

    let mut issues = Vec::new();
    if mesh.is_empty() {
        issues.push(PrintIssue {
            severity: "error".to_string(),
            code: "empty_mesh".to_string(),
            message: "model contains zero 3D triangles".to_string(),
        });
    } else {
        if !metrics.all_vertices_finite {
            issues.push(PrintIssue {
                severity: "error".to_string(),
                code: "non_finite".to_string(),
                message: "mesh contains NaN or infinite vertex coordinates".to_string(),
            });
        }
        if !metrics.is_watertight {
            issues.push(PrintIssue {
                severity: "error".to_string(),
                code: "non_watertight".to_string(),
                message: format!(
                    "mesh is not watertight ({} boundary edges, {} non-manifold edges)",
                    metrics.boundary_edges, metrics.non_manifold_edges
                ),
            });
        } else if !metrics.is_manifold {
            issues.push(PrintIssue {
                severity: "error".to_string(),
                code: "non_manifold".to_string(),
                message: "mesh has non-manifold pinch vertices".to_string(),
            });
        }
        if !metrics.is_outward_winding {
            issues.push(PrintIssue {
                severity: "error".to_string(),
                code: "inverted_winding".to_string(),
                message: "mesh has negative or zero signed volume (inverted face winding)"
                    .to_string(),
            });
        }
        if floating_islands > 0 {
            issues.push(PrintIssue {
                severity: "warning".to_string(),
                code: "floating_island".to_string(),
                message: format!(
                    "{floating_islands} disconnected component(s) float above the build plate (z_min + {:.2} mm)",
                    opts.bed_tolerance_mm
                ),
            });
        }
        if metrics.connected_components > 1 {
            issues.push(PrintIssue {
                severity: "warning".to_string(),
                code: "disconnected_components".to_string(),
                message: format!(
                    "mesh contains {} disconnected bodies (connected components > 1)",
                    metrics.connected_components
                ),
            });
        }
        if overhangs.overhang_triangles > 0 {
            issues.push(PrintIssue {
                severity: "warning".to_string(),
                code: "overhang".to_string(),
                message: format!(
                    "{:.2} mm^2 ({:.2}% of surface, {} tris, max {:.1} deg) exceeds {:.1} deg overhang limit",
                    overhangs.overhang_area_mm2,
                    overhangs.overhang_area_pct,
                    overhangs.overhang_triangles,
                    overhangs.worst_overhang_deg,
                    overhangs.threshold_deg
                ),
            });
        }
        if wall_thickness.has_thin_walls {
            let min_str = wall_thickness
                .min_wall_mm
                .map(|v| format!("{v:.3} mm"))
                .unwrap_or_else(|| "unknown".to_string());
            issues.push(PrintIssue {
                severity: "warning".to_string(),
                code: "thin_wall".to_string(),
                message: format!(
                    "detected thin walls down to {min_str} (< {:.2} mm threshold across {:.2}% of sampled surface)",
                    wall_thickness.threshold_mm, wall_thickness.thin_wall_area_pct
                ),
            });
        }
        if build_plates
            .iter()
            .all(|bp| !bp.fits && !bp.fits_rotated_xy)
        {
            issues.push(PrintIssue {
                severity: "warning".to_string(),
                code: "exceeds_build_plate".to_string(),
                message: format!(
                    "model dimensions {:.1}x{:.1}x{:.1} mm exceed standard 220x220x250 and 256x256x256 build volumes",
                    dims[0], dims[1], dims[2]
                ),
            });
        }
    }

    let has_errors = issues.iter().any(|i| i.severity == "error");
    let printable = !has_errors;
    let ready_without_supports = printable
        && !overhangs.needs_supports
        && !wall_thickness.has_thin_walls
        && floating_islands == 0;

    PrintabilityReport {
        printable,
        ready_without_supports,
        volume_mm3: round3(metrics.volume),
        volume_cm3: round3(metrics.volume / 1000.0),
        connected_components: metrics.connected_components,
        floating_islands,
        dimensions_mm: dims,
        metrics,
        build_plates,
        overhangs,
        wall_thickness,
        filament_estimates,
        components,
        issues,
    }
}

/// Extract a deterministic parametric assembly Bill of Materials (BOM) from a [`TriangleMesh`].
pub fn build_assembly_bom(mesh: &TriangleMesh) -> AssemblyBom {
    let metrics = analyze_mesh(mesh);
    let components = compute_components(mesh, 0.05);
    let default_hex = "#f9d72c".to_string();

    let mut parts = Vec::with_capacity(components.len());
    let mut color_map: BTreeMap<String, (usize, f64)> = BTreeMap::new();

    for c in &components {
        let color_hex = c.color_hex.clone().unwrap_or_else(|| default_hex.clone());
        let vol_cm3 = c.volume_mm3 / 1000.0;
        let pla_g = round2(vol_cm3 * 1.24);
        let petg_g = round2(vol_cm3 * 1.27);
        let entry = color_map.entry(color_hex.clone()).or_insert((0, 0.0));
        entry.0 += 1;
        entry.1 += c.volume_mm3;

        parts.push(BomPart {
            part_id: format!("part_{:02}", c.index + 1),
            component_index: c.index,
            color_hex,
            triangle_count: c.triangle_count,
            bbox_min: c.bbox_min,
            bbox_max: c.bbox_max,
            dimensions_mm: c.dimensions_mm,
            volume_mm3: c.volume_mm3,
            surface_area_mm2: c.surface_area_mm2,
            pla_mass_g: pla_g,
            petg_mass_g: petg_g,
        });
    }

    let color_groups = color_map
        .into_iter()
        .map(|(color_hex, (part_count, vol_mm3))| {
            let vol_cm3 = vol_mm3 / 1000.0;
            BomColorGroup {
                color_hex,
                part_count,
                volume_mm3: round3(vol_mm3),
                pla_mass_g: round2(vol_cm3 * 1.24),
                petg_mass_g: round2(vol_cm3 * 1.27),
            }
        })
        .collect();

    let total_vol_mm3 = round3(metrics.volume);
    let total_vol_cm3 = round3(metrics.volume / 1000.0);
    let overall_dims = [
        round3((metrics.bbox_max[0] - metrics.bbox_min[0]).max(0.0)),
        round3((metrics.bbox_max[1] - metrics.bbox_min[1]).max(0.0)),
        round3((metrics.bbox_max[2] - metrics.bbox_min[2]).max(0.0)),
    ];

    AssemblyBom {
        total_parts: parts.len(),
        total_triangles: metrics.triangle_count,
        total_volume_mm3: total_vol_mm3,
        total_volume_cm3: total_vol_cm3,
        total_surface_area_mm2: round3(metrics.surface_area),
        overall_bbox_min: [
            round3(metrics.bbox_min[0]),
            round3(metrics.bbox_min[1]),
            round3(metrics.bbox_min[2]),
        ],
        overall_bbox_max: [
            round3(metrics.bbox_max[0]),
            round3(metrics.bbox_max[1]),
            round3(metrics.bbox_max[2]),
        ],
        overall_dimensions_mm: overall_dims,
        pla_mass_g: round2(total_vol_cm3 * 1.24),
        petg_mass_g: round2(total_vol_cm3 * 1.27),
        parts,
        color_groups,
    }
}
