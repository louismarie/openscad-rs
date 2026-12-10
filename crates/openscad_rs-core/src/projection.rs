//! Exact 3D -> 2D `projection(cut=true|false)` engine and laser-cut DXF R12 / SVG exporters.
//!
//! - `projection(cut = true)`: exact geometric cross-section slice of 3D solids at the `Z = 0`
//!   plane (triangle-plane intersection segments with opposite-twin cancellation, coplanar `Z = 0`
//!   handling from above/below matching OpenSCAD/CGAL, boundary-immune loop stitching, and CCW
//!   outer / CW hole ring classification including nested islands & cavities).
//! - `projection(cut = false)`: exact orthographic shadow/silhouette projection onto the XY plane
//!   accelerated by a deterministic 2D spatial triangle grid with exact bounding box & union area.
//! - Laser-cutter-ready **DXF R12** (`$ACADVER AC1009`, `$INSUNITS 4` mm, `$EXTMIN`/`$EXTMAX`,
//!   closed `LWPOLYLINE` or `LINE` loops) and **SVG** (`width`/`height`/`viewBox` in mm, crisp
//!   stroke paths, `fill-rule="evenodd"`, optional interior-first laser cut groups).

use crate::error::{ScadError, ScadResult};
use crate::geom2d::{
    classify_rings_to_geometry, extract_boolean_boundary, orient2d, quantize_vec2,
    stitch_directed_segments, union_2d_if_overlapping, union_2d_polygons, EdgeKey2,
};
use crate::import2d::{classify_rings_even_odd, parse_svg_path_d_subpaths};
use crate::math::Vec2;
use crate::mesh::TriangleMesh;
use crate::primitives::{ring_signed_area, Geometry2D};
use serde::Serialize;
use std::collections::BTreeMap;
use std::fmt::Write;

const COPLANAR_DETECT_EPS: f64 = 1e-5;
const COPLANAR_SLICE_EPS: f64 = 5e-6;

/// Quantitative 2D geometry & laser-cut path metrics computed from a [`Geometry2D`].
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ProjectionMetrics {
    pub area_mm2: f64,
    pub perimeter_mm: f64,
    pub outer_contours: usize,
    pub hole_contours: usize,
    pub total_contours: usize,
    pub vertex_count: usize,
    pub bbox_min: [f64; 2],
    pub bbox_max: [f64; 2],
    pub width_mm: f64,
    pub height_mm: f64,
    pub all_points_finite: bool,
    pub orientation_valid: bool,
}

/// Analyze a 2D [`Geometry2D`] (e.g., output of `projection()` or 2D `import()`).
pub fn analyze_geometry_2d(geom: &Geometry2D) -> ProjectionMetrics {
    let mut outer_contours = 0usize;
    let mut hole_contours = 0usize;
    let mut vertex_count = 0usize;
    let mut perimeter_mm = 0.0f64;
    let mut all_points_finite = true;
    let mut orientation_valid = true;

    for poly in &geom.polygons {
        if poly.outer.len() >= 3 {
            outer_contours += 1;
            vertex_count = vertex_count.saturating_add(poly.outer.len());
            if ring_signed_area(&poly.outer) <= 0.0 {
                orientation_valid = false;
            }
            perimeter_mm += ring_perimeter(&poly.outer, &mut all_points_finite);
        }
        for hole in &poly.holes {
            if hole.len() >= 3 {
                hole_contours += 1;
                vertex_count = vertex_count.saturating_add(hole.len());
                if ring_signed_area(hole) >= 0.0 {
                    orientation_valid = false;
                }
                perimeter_mm += ring_perimeter(hole, &mut all_points_finite);
            }
        }
    }

    let (min_x, min_y, max_x, max_y) = geom.bbox().unwrap_or((0.0, 0.0, 0.0, 0.0));
    ProjectionMetrics {
        area_mm2: geom.total_area(),
        perimeter_mm,
        outer_contours,
        hole_contours,
        total_contours: outer_contours.saturating_add(hole_contours),
        vertex_count,
        bbox_min: [min_x, min_y],
        bbox_max: [max_x, max_y],
        width_mm: (max_x - min_x).max(0.0),
        height_mm: (max_y - min_y).max(0.0),
        all_points_finite,
        orientation_valid,
    }
}

fn ring_perimeter(ring: &[Vec2], all_finite: &mut bool) -> f64 {
    let n = ring.len();
    if n < 2 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        if let (Some(&a), Some(&b)) = (ring.get(i), ring.get((i + 1) % n)) {
            if !a.is_finite() || !b.is_finite() {
                *all_finite = false;
            } else {
                sum += (b.0 - a.0).hypot(b.1 - a.1);
            }
        }
    }
    sum
}

// ============================================================================
// Exact 3D -> 2D Projection (`projection(cut=true|false)`)
// ============================================================================

/// Project a single 3D mesh into a 2D [`Geometry2D`] (`projection(cut=true|false)`).
///
/// - `cut = true`: exact cross-section slice of the solid at the `z = 0` plane (including
///   coplanar faces resting on `z = 0` from either above or below, matching OpenSCAD/CGAL).
/// - `cut = false`: exact orthographic shadow/silhouette projection onto the XY plane.
pub fn project_mesh_to_2d(mesh: &TriangleMesh, cut: bool) -> Geometry2D {
    if mesh.is_empty() {
        return Geometry2D::empty();
    }
    if cut {
        slice_single_solid_z0(mesh)
    } else {
        silhouette_project_solids_xy(std::slice::from_ref(mesh))
    }
}

/// Project one or more 3D solids into a 2D [`Geometry2D`] (`projection(cut=true|false)`).
///
/// Exploits the exact set identities:
/// - `(A ∪ B) ∩ {z = 0} = (A ∩ {z = 0}) ∪ (B ∩ {z = 0})`
/// - `proj_xy(A ∪ B) = proj_xy(A) ∪ proj_xy(B)`
///
/// so multi-part assemblies project directly without an expensive intermediate 3D BSP union.
pub fn project_solids_to_2d(solids: &[TriangleMesh], cut: bool) -> Geometry2D {
    let non_empty: Vec<&TriangleMesh> = solids.iter().filter(|m| !m.is_empty()).collect();
    if non_empty.is_empty() {
        return Geometry2D::empty();
    }
    if cut {
        if non_empty.len() == 1 {
            return non_empty
                .first()
                .map(|m| slice_single_solid_z0(m))
                .unwrap_or_else(Geometry2D::empty);
        }
        let mut combined = Geometry2D::empty();
        for mesh in non_empty {
            let sliced = slice_single_solid_z0(mesh);
            if !sliced.is_empty() {
                combined.extend(sliced);
            }
        }
        union_2d_if_overlapping(&combined)
    } else {
        silhouette_project_solids_xy(solids)
    }
}

/// Slice a single closed 3D solid at `z = 0`, matching OpenSCAD/CGAL coplanar boundary semantics.
fn slice_single_solid_z0(mesh: &TriangleMesh) -> Geometry2D {
    let has_coplanar_z0 = mesh.triangles.iter().any(|&[i0, i1, i2]| {
        if let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) {
            a.2.abs() < COPLANAR_DETECT_EPS
                && b.2.abs() < COPLANAR_DETECT_EPS
                && c.2.abs() < COPLANAR_DETECT_EPS
        } else {
            false
        }
    });

    if has_coplanar_z0 {
        let pos = slice_mesh_at_z(mesh, COPLANAR_SLICE_EPS);
        let neg = slice_mesh_at_z(mesh, -COPLANAR_SLICE_EPS);
        if pos.is_empty() {
            neg
        } else if neg.is_empty() {
            pos
        } else {
            let mut combined = pos;
            combined.extend(neg);
            union_2d_polygons(&combined)
        }
    } else {
        let geom = slice_mesh_at_z(mesh, 0.0);
        if !geom.is_empty() {
            geom
        } else {
            let pos = slice_mesh_at_z(mesh, COPLANAR_SLICE_EPS);
            if !pos.is_empty() {
                pos
            } else {
                slice_mesh_at_z(mesh, -COPLANAR_SLICE_EPS)
            }
        }
    }
}

/// Slice a closed 3D mesh with horizontal plane `z = z_plane`, returning CCW outer + CW hole rings.
fn slice_mesh_at_z(mesh: &TriangleMesh, z_plane: f64) -> Geometry2D {
    let mut directed_edges: BTreeMap<EdgeKey2, (Vec2, Vec2, usize)> = BTreeMap::new();

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };
        let da = a.2 - z_plane;
        let db = b.2 - z_plane;
        let dc = c.2 - z_plane;

        let above = [da >= 0.0, db >= 0.0, dc >= 0.0];
        let count_above = above.iter().filter(|&&x| x).count();
        if count_above == 0 || count_above == 3 {
            continue;
        }

        let vert_ids = [i0, i1, i2];
        let verts = [a, b, c];
        let dists = [da, db, dc];

        let mut pt_ab_to_bl: Option<Vec2> = None;
        let mut pt_bl_to_ab: Option<Vec2> = None;

        for e in 0..3 {
            let next = (e + 1) % 3;
            let (Some(&u_up), Some(&v_up)) = (above.get(e), above.get(next)) else {
                continue;
            };
            if u_up == v_up {
                continue;
            }
            let (Some(&vid_e), Some(&vid_n), Some(&v_e), Some(&v_n), Some(&d_e), Some(&d_n)) = (
                vert_ids.get(e),
                vert_ids.get(next),
                verts.get(e),
                verts.get(next),
                dists.get(e),
                dists.get(next),
            ) else {
                continue;
            };
            let (p_start, d_start, p_end, d_end) = if vid_e <= vid_n {
                (v_e, d_e, v_n, d_n)
            } else {
                (v_n, d_n, v_e, d_e)
            };
            let denom = d_start - d_end;
            if denom.abs() < 1e-15 {
                continue;
            }
            let t = (d_start / denom).clamp(0.0, 1.0);
            let p = p_start.lerp(p_end, t);
            let p2 = Vec2(p.0, p.1);
            if u_up && !v_up {
                pt_ab_to_bl = Some(p2);
            } else {
                pt_bl_to_ab = Some(p2);
            }
        }

        if let (Some(p0), Some(p1)) = (pt_ab_to_bl, pt_bl_to_ab) {
            if (p1.0 - p0.0).hypot(p1.1 - p0.1) > 1e-9 {
                let k0 = quantize_vec2(p0);
                let k1 = quantize_vec2(p1);
                if k0 == k1 {
                    continue;
                }
                // Cancel opposite directed twin segments (e.g. tangent ridges touching z=0).
                if let Some(twin) = directed_edges.get_mut(&(k1, k0)) {
                    if twin.2 > 0 {
                        twin.2 -= 1;
                        if twin.2 == 0 {
                            directed_edges.remove(&(k1, k0));
                        }
                        continue;
                    }
                }
                let entry = directed_edges.entry((k0, k1)).or_insert((p0, p1, 0));
                entry.2 += 1;
            }
        }
    }

    if directed_edges.is_empty() {
        return Geometry2D::empty();
    }

    let mut segments: Vec<(Vec2, Vec2)> = Vec::with_capacity(directed_edges.len());
    for (_, (u, v, cnt)) in directed_edges {
        for _ in 0..cnt {
            segments.push((u, v));
        }
    }

    let rings = stitch_directed_segments(&segments);
    let geom = classify_rings_to_geometry(rings);
    union_2d_if_overlapping(&geom)
}

struct PreparedTri2D {
    a: Vec2,
    b: Vec2,
    c: Vec2,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    ab_tol: f64,
    bc_tol: f64,
    ca_tol: f64,
}

impl PreparedTri2D {
    #[inline]
    fn contains(&self, p: Vec2) -> bool {
        if p.0 < self.min_x - 1e-9
            || p.0 > self.max_x + 1e-9
            || p.1 < self.min_y - 1e-9
            || p.1 > self.max_y + 1e-9
        {
            return false;
        }
        orient2d(self.a, self.b, p) >= self.ab_tol
            && orient2d(self.b, self.c, p) >= self.bc_tol
            && orient2d(self.c, self.a, p) >= self.ca_tol
    }
}

/// Deterministic 2D uniform spatial grid accelerating point-in-projected-triangle probes.
struct TriGrid2D {
    tris: Vec<PreparedTri2D>,
    min_x: f64,
    min_y: f64,
    inv_cell_w: f64,
    inv_cell_h: f64,
    nx: usize,
    ny: usize,
    cells: Vec<Vec<usize>>,
}

impl TriGrid2D {
    fn build(tris: Vec<PreparedTri2D>) -> Self {
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for t in &tris {
            min_x = min_x.min(t.min_x);
            min_y = min_y.min(t.min_y);
            max_x = max_x.max(t.max_x);
            max_y = max_y.max(t.max_y);
        }
        if !min_x.is_finite() || tris.is_empty() {
            return Self {
                tris,
                min_x: 0.0,
                min_y: 0.0,
                inv_cell_w: 1.0,
                inv_cell_h: 1.0,
                nx: 1,
                ny: 1,
                cells: vec![Vec::new()],
            };
        }
        let span_x = (max_x - min_x).max(1e-6);
        let span_y = (max_y - min_y).max(1e-6);
        let side = ((tris.len() as f64).sqrt().ceil() as usize).clamp(1, 64);
        let nx = side;
        let ny = side;
        let inv_cell_w = (nx as f64) / span_x;
        let inv_cell_h = (ny as f64) / span_y;
        let mut cells: Vec<Vec<usize>> = vec![Vec::new(); nx.saturating_mul(ny)];

        for (ti, t) in tris.iter().enumerate() {
            let x0 = (((t.min_x - min_x) * inv_cell_w).floor() as isize).clamp(0, (nx as isize) - 1)
                as usize;
            let x1 = (((t.max_x - min_x) * inv_cell_w).floor() as isize).clamp(0, (nx as isize) - 1)
                as usize;
            let y0 = (((t.min_y - min_y) * inv_cell_h).floor() as isize).clamp(0, (ny as isize) - 1)
                as usize;
            let y1 = (((t.max_y - min_y) * inv_cell_h).floor() as isize).clamp(0, (ny as isize) - 1)
                as usize;
            for cy in y0..=y1 {
                let row = cy.saturating_mul(nx);
                for cx in x0..=x1 {
                    if let Some(bucket) = cells.get_mut(row.saturating_add(cx)) {
                        bucket.push(ti);
                    }
                }
            }
        }

        Self {
            tris,
            min_x,
            min_y,
            inv_cell_w,
            inv_cell_h,
            nx,
            ny,
            cells,
        }
    }

    #[inline]
    fn contains(&self, p: Vec2) -> bool {
        if self.tris.is_empty() {
            return false;
        }
        let cx = (((p.0 - self.min_x) * self.inv_cell_w).floor() as isize)
            .clamp(0, (self.nx as isize) - 1) as usize;
        let cy = (((p.1 - self.min_y) * self.inv_cell_h).floor() as isize)
            .clamp(0, (self.ny as isize) - 1) as usize;
        let Some(bucket) = self
            .cells
            .get(cy.saturating_mul(self.nx).saturating_add(cx))
        else {
            return false;
        };
        for &ti in bucket {
            if let Some(tri) = self.tris.get(ti) {
                if tri.contains(p) {
                    return true;
                }
            }
        }
        false
    }
}

/// Orthographic silhouette projection onto XY (`projection(cut=false)`) across one or more solids.
fn silhouette_project_solids_xy(solids: &[TriangleMesh]) -> Geometry2D {
    let mut up_tris: Vec<PreparedTri2D> = Vec::new();
    let mut directed_edges: BTreeMap<EdgeKey2, (Vec2, Vec2, usize)> = BTreeMap::new();

    for mesh in solids {
        for &[i0, i1, i2] in &mesh.triangles {
            let (Some(&a), Some(&b), Some(&c)) = (
                mesh.vertices.get(i0),
                mesh.vertices.get(i1),
                mesh.vertices.get(i2),
            ) else {
                continue;
            };
            let n = (b - a).cross(c - a);
            if n.2 <= 1e-12 {
                continue;
            }
            let p0 = Vec2(a.0, a.1);
            let p1 = Vec2(b.0, b.1);
            let p2 = Vec2(c.0, c.1);
            if orient2d(p0, p1, p2) <= 1e-12 {
                continue;
            }
            let ab_len = (p1.0 - p0.0).hypot(p1.1 - p0.1);
            let bc_len = (p2.0 - p1.0).hypot(p2.1 - p1.1);
            let ca_len = (p0.0 - p2.0).hypot(p0.1 - p2.1);
            up_tris.push(PreparedTri2D {
                a: p0,
                b: p1,
                c: p2,
                min_x: p0.0.min(p1.0).min(p2.0),
                max_x: p0.0.max(p1.0).max(p2.0),
                min_y: p0.1.min(p1.1).min(p2.1),
                max_y: p0.1.max(p1.1).max(p2.1),
                ab_tol: -1e-9 * ab_len.max(1e-6),
                bc_tol: -1e-9 * bc_len.max(1e-6),
                ca_tol: -1e-9 * ca_len.max(1e-6),
            });
            for (u, v) in [(p0, p1), (p1, p2), (p2, p0)] {
                let ku = quantize_vec2(u);
                let kv = quantize_vec2(v);
                if ku == kv {
                    continue;
                }
                if let Some(twin) = directed_edges.get_mut(&(kv, ku)) {
                    if twin.2 > 0 {
                        twin.2 -= 1;
                        if twin.2 == 0 {
                            directed_edges.remove(&(kv, ku));
                        }
                        continue;
                    }
                }
                let entry = directed_edges.entry((ku, kv)).or_insert((u, v, 0));
                entry.2 += 1;
            }
        }
    }

    if up_tris.is_empty() {
        return Geometry2D::empty();
    }

    let raw_segs: Vec<(Vec2, Vec2)> = directed_edges
        .into_values()
        .filter(|(_, _, cnt)| *cnt > 0)
        .map(|(u, v, _)| (u, v))
        .collect();

    let grid = TriGrid2D::build(up_tris);
    extract_boolean_boundary(&raw_segs, |p| grid.contains(p))
}

// ============================================================================
// Laser-Cut DXF R12 Export (`LWPOLYLINE` / `LINE` closed loops in mm)
// ============================================================================

/// DXF R12 entity representation mode for 2D contours.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DxfEntityMode {
    /// Continuous closed `LWPOLYLINE` loops (flag `70=1`, ideal for laser cutters & modern CAM).
    LwPolyline,
    /// Individual `LINE` segments forming closed loops (strict legacy R12 / OpenSCAD style).
    Lines,
}

/// Configuration for laser-cutter-ready DXF R12 export.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DxfExportOptions {
    pub entity_mode: DxfEntityMode,
    pub outer_layer: String,
    pub hole_layer: String,
    pub holes_first: bool,
}

impl Default for DxfExportOptions {
    fn default() -> Self {
        Self {
            entity_mode: DxfEntityMode::LwPolyline,
            outer_layer: "0".to_string(),
            hole_layer: "0".to_string(),
            holes_first: false,
        }
    }
}

impl DxfExportOptions {
    /// Strict legacy R12 `LINE`-segment export matching OpenSCAD's default DXF entity output.
    pub fn lines() -> Self {
        Self {
            entity_mode: DxfEntityMode::Lines,
            outer_layer: "0".to_string(),
            hole_layer: "0".to_string(),
            holes_first: false,
        }
    }

    /// Laser-cutter preset: closed `LWPOLYLINE` loops with interior `HOLES` emitted before `OUTER`
    /// perimeter cuts so parts stay anchored while inner cutouts are made.
    pub fn laser_cut() -> Self {
        Self {
            entity_mode: DxfEntityMode::LwPolyline,
            outer_layer: "OUTER".to_string(),
            hole_layer: "HOLES".to_string(),
            holes_first: true,
        }
    }
}

#[inline]
fn clean_zero(v: f64) -> f64 {
    if v.abs() < 1e-12 {
        0.0
    } else {
        v
    }
}

/// Export a 2D [`Geometry2D`] to deterministic, laser-cutter-ready **DXF R12** in millimeters.
///
/// Emits a clean `HEADER` (`$ACADVER AC1009`, `$INSUNITS 4` = mm, `$MEASUREMENT 1` = metric,
/// `$EXTMIN`/`$EXTMAX`), `BLOCKS`, `ENTITIES` (closed `LWPOLYLINE` or `LINE` loops), `OBJECTS`,
/// and `EOF`. Imports cleanly into OpenSCAD, LightBurn, RDWorks, LaserGRBL, QCAD, and `import_dxf`.
pub fn export_dxf_r12(geom: &Geometry2D, opts: &DxfExportOptions) -> String {
    let (min_x, min_y, max_x, max_y) = geom.bbox().unwrap_or((0.0, 0.0, 0.0, 0.0));
    let min_x = clean_zero(min_x);
    let min_y = clean_zero(min_y);
    let max_x = clean_zero(max_x);
    let max_y = clean_zero(max_y);

    let mut out = String::with_capacity(1024);
    let _ = writeln!(out, "  0\nSECTION\n  2\nHEADER");
    let _ = writeln!(out, "  9\n$ACADVER\n  1\nAC1009");
    let _ = writeln!(out, "  9\n$INSUNITS\n 70\n4");
    let _ = writeln!(out, "  9\n$MEASUREMENT\n 70\n1");
    let _ = writeln!(
        out,
        "  9\n$EXTMIN\n 10\n{min_x:.6}\n 20\n{min_y:.6}\n 30\n0.000000"
    );
    let _ = writeln!(
        out,
        "  9\n$EXTMAX\n 10\n{max_x:.6}\n 20\n{max_y:.6}\n 30\n0.000000"
    );
    let _ = writeln!(out, "  0\nENDSEC");
    let _ = writeln!(out, "  0\nSECTION\n  2\nBLOCKS\n  0\nENDSEC");
    let _ = writeln!(out, "  0\nSECTION\n  2\nENTITIES");

    if opts.holes_first {
        for poly in &geom.polygons {
            for hole in &poly.holes {
                append_dxf_ring(&mut out, hole, &opts.hole_layer, opts.entity_mode);
            }
        }
        for poly in &geom.polygons {
            append_dxf_ring(&mut out, &poly.outer, &opts.outer_layer, opts.entity_mode);
        }
    } else {
        for poly in &geom.polygons {
            append_dxf_ring(&mut out, &poly.outer, &opts.outer_layer, opts.entity_mode);
            for hole in &poly.holes {
                append_dxf_ring(&mut out, hole, &opts.hole_layer, opts.entity_mode);
            }
        }
    }

    let _ = writeln!(out, "  0\nENDSEC");
    let _ = writeln!(
        out,
        "  0\nSECTION\n  2\nOBJECTS\n  0\nDICTIONARY\n  0\nENDSEC"
    );
    let _ = writeln!(out, "  0\nEOF");
    out
}

/// Export a 2D [`Geometry2D`] to deterministic DXF R12 (`LWPOLYLINE` closed loops in mm).
pub fn export_dxf(geom: &Geometry2D) -> String {
    export_dxf_r12(geom, &DxfExportOptions::default())
}

/// Export a 2D [`Geometry2D`] to deterministic DXF R12 (`LINE` closed loops in mm).
pub fn export_dxf_lines(geom: &Geometry2D) -> String {
    export_dxf_r12(geom, &DxfExportOptions::lines())
}

fn append_dxf_ring(out: &mut String, ring: &[Vec2], layer: &str, mode: DxfEntityMode) {
    match mode {
        DxfEntityMode::LwPolyline => append_dxf_lwpolyline(out, ring, layer),
        DxfEntityMode::Lines => append_dxf_lines(out, ring, layer),
    }
}

fn append_dxf_lwpolyline(out: &mut String, ring: &[Vec2], layer: &str) {
    let mut cleaned: Vec<Vec2> = Vec::with_capacity(ring.len());
    for &p in ring {
        if !p.is_finite() {
            continue;
        }
        if let Some(&last) = cleaned.last() {
            if (p.0 - last.0).hypot(p.1 - last.1) < 1e-12 {
                continue;
            }
        }
        cleaned.push(p);
    }
    while cleaned.len() >= 2 {
        if let (Some(&first), Some(&last)) = (cleaned.first(), cleaned.last()) {
            if (first.0 - last.0).hypot(first.1 - last.1) < 1e-12 {
                cleaned.pop();
                continue;
            }
        }
        break;
    }
    if cleaned.len() < 3 {
        return;
    }
    let _ = writeln!(
        out,
        "  0\nLWPOLYLINE\n  8\n{layer}\n 90\n{}\n 70\n1",
        cleaned.len()
    );
    for p in cleaned {
        let x = clean_zero(p.0);
        let y = clean_zero(p.1);
        let _ = writeln!(out, " 10\n{x:.6}\n 20\n{y:.6}");
    }
}

fn append_dxf_lines(out: &mut String, ring: &[Vec2], layer: &str) {
    let n = ring.len();
    if n < 3 {
        return;
    }
    for i in 0..n {
        let (Some(&a), Some(&b)) = (ring.get(i), ring.get((i + 1) % n)) else {
            continue;
        };
        if (b.0 - a.0).hypot(b.1 - a.1) < 1e-12 {
            continue;
        }
        let ax = clean_zero(a.0);
        let ay = clean_zero(a.1);
        let bx = clean_zero(b.0);
        let by = clean_zero(b.1);
        let _ = writeln!(
            out,
            "  0\nLINE\n  8\n{layer}\n 10\n{ax:.6}\n 20\n{ay:.6}\n 11\n{bx:.6}\n 21\n{by:.6}"
        );
    }
}

// ============================================================================
// Laser-Cut SVG 1.1 Export (`viewBox` in mm, crisp stroke paths)
// ============================================================================

/// Configuration for deterministic millimeter-scale SVG 1.1 export.
#[derive(Debug, Clone, PartialEq)]
pub struct SvgExportOptions {
    pub stroke: String,
    pub hole_stroke: Option<String>,
    pub fill: String,
    pub stroke_width_mm: f64,
    pub separate_cut_groups: bool,
}

impl Default for SvgExportOptions {
    fn default() -> Self {
        Self {
            stroke: "black".to_string(),
            hole_stroke: None,
            fill: "lightgray".to_string(),
            stroke_width_mm: 0.5,
            separate_cut_groups: false,
        }
    }
}

impl SvgExportOptions {
    /// Laser-cutter hairline SVG preset (`fill="none"`, `0.1mm` crisp hairline strokes,
    /// `<g id="holes">` emitted before `<g id="outer">` for interior-first cutting).
    pub fn laser_cut() -> Self {
        Self {
            stroke: "#FF0000".to_string(),
            hole_stroke: Some("#0000FF".to_string()),
            fill: "none".to_string(),
            stroke_width_mm: 0.1,
            separate_cut_groups: true,
        }
    }
}

/// Export a 2D [`Geometry2D`] to deterministic SVG 1.1 with configurable stroke/fill styling.
pub fn export_svg_with_options(geom: &Geometry2D, opts: &SvgExportOptions) -> String {
    let (min_x, min_y, max_x, max_y) = geom.bbox().unwrap_or((0.0, 0.0, 0.0, 0.0));
    let width = (max_x - min_x).max(0.0);
    let height = (max_y - min_y).max(0.0);
    let vb_x = clean_zero(min_x);
    let vb_y = clean_zero(-max_y);
    let sw = if opts.stroke_width_mm.is_finite() && opts.stroke_width_mm > 0.0 {
        opts.stroke_width_mm
    } else {
        0.5
    };

    let mut out = String::with_capacity(512);
    let _ = writeln!(out, "<?xml version=\"1.0\" standalone=\"no\"?>");
    let _ = writeln!(
        out,
        "<!DOCTYPE svg PUBLIC \"-//W3C//DTD SVG 1.1//EN\" \"http://www.w3.org/Graphics/SVG/1.1/DTD/svg11.dtd\">"
    );
    let _ = writeln!(
        out,
        "<svg width=\"{width:.6}mm\" height=\"{height:.6}mm\" viewBox=\"{vb_x:.6} {vb_y:.6} {width:.6} {height:.6}\" xmlns=\"http://www.w3.org/2000/svg\" version=\"1.1\">"
    );
    let _ = writeln!(out, "<title>OpenSCAD Model</title>");

    if !geom.polygons.is_empty() {
        if opts.separate_cut_groups {
            let mut holes_d = String::new();
            for poly in &geom.polygons {
                for hole in &poly.holes {
                    append_svg_ring(&mut holes_d, hole);
                }
            }
            if !holes_d.is_empty() {
                let h_stroke = opts.hole_stroke.as_deref().unwrap_or(&opts.stroke);
                let _ = writeln!(out, "<g id=\"holes\">");
                let _ = writeln!(
                    out,
                    "  <path d=\"{}\" stroke=\"{h_stroke}\" fill=\"{}\" fill-rule=\"evenodd\" stroke-width=\"{sw}\"/>",
                    holes_d.trim(),
                    opts.fill
                );
                let _ = writeln!(out, "</g>");
            }
            let mut outer_d = String::new();
            for poly in &geom.polygons {
                append_svg_ring(&mut outer_d, &poly.outer);
            }
            if !outer_d.is_empty() {
                let _ = writeln!(out, "<g id=\"outer\">");
                let _ = writeln!(
                    out,
                    "  <path d=\"{}\" stroke=\"{}\" fill=\"{}\" fill-rule=\"evenodd\" stroke-width=\"{sw}\"/>",
                    outer_d.trim(),
                    opts.stroke,
                    opts.fill
                );
                let _ = writeln!(out, "</g>");
            }
        } else {
            let mut d = String::new();
            for poly in &geom.polygons {
                append_svg_ring(&mut d, &poly.outer);
                for hole in &poly.holes {
                    append_svg_ring(&mut d, hole);
                }
            }
            let _ = writeln!(
                out,
                "<path d=\"{}\" stroke=\"{}\" fill=\"{}\" fill-rule=\"evenodd\" stroke-width=\"{sw}\"/>",
                d.trim(),
                opts.stroke,
                opts.fill
            );
        }
    }

    let _ = writeln!(out, "</svg>");
    out
}

/// Export a 2D [`Geometry2D`] to deterministic SVG 1.1 matching OpenSCAD's Y-flipped mm coordinate system.
pub fn export_svg(geom: &Geometry2D) -> String {
    export_svg_with_options(geom, &SvgExportOptions::default())
}

fn append_svg_ring(out: &mut String, ring: &[Vec2]) {
    if ring.len() < 3 {
        return;
    }
    for (i, p) in ring.iter().enumerate() {
        let cmd = if i == 0 { "M" } else { "L" };
        let x_svg = clean_zero(p.0);
        let y_svg = clean_zero(-p.1);
        let _ = write!(out, "{cmd} {x_svg:.6},{y_svg:.6} ");
    }
    out.push_str("Z ");
}

// ============================================================================
// OpenSCAD Native SVG Export Parser (exact coordinate round-trip & live diff)
// ============================================================================

/// Parse an OpenSCAD-exported (or `openscad-rs`-exported) SVG back into native Y-up mm
/// [`Geometry2D`] coordinates (`x_scad = x_svg`, `y_scad = -y_svg`) without shifting the
/// `viewBox` origin.
///
/// Used for lossless SVG round-trip verification and exact 2D area/bbox parity diffing against
/// upstream `openscad -o out.svg`.
pub fn parse_openscad_svg_2d(bytes: &[u8]) -> ScadResult<Geometry2D> {
    let text = std::str::from_utf8(bytes)
        .map_err(|_| ScadError::ExportError("SVG output is not valid UTF-8".to_string()))?;
    let mut rings: Vec<Vec<Vec2>> = Vec::new();
    let mut total_pts = 0usize;

    let mut rest = text;
    while let Some(path_idx) = rest.find("<path") {
        let after_path = rest.get((path_idx + 5)..).unwrap_or("");
        let Some(tag_end) = after_path.find('>') else {
            break;
        };
        let attrs = after_path.get(..tag_end).unwrap_or("");
        if let Some(d_val) = extract_attr_value(attrs, "d") {
            let subpaths = parse_svg_path_d_subpaths(d_val, 1.0, 24.0, 12.0, 2.0, &mut total_pts)?;
            for mut sp in subpaths {
                for p in &mut sp {
                    p.1 = -p.1;
                }
                rings.push(sp);
            }
        }
        rest = after_path.get((tag_end + 1)..).unwrap_or("");
    }

    Ok(classify_rings_even_odd(rings))
}

fn extract_attr_value<'a>(attrs: &'a str, key: &str) -> Option<&'a str> {
    let bytes = attrs.as_bytes();
    let key_bytes = key.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;
    while i < len {
        while i < len && bytes.get(i).is_some_and(u8::is_ascii_whitespace) {
            i += 1;
        }
        let name_start = i;
        while i < len
            && !bytes
                .get(i)
                .is_some_and(|b| b.is_ascii_whitespace() || *b == b'=')
        {
            i += 1;
        }
        let name_slice = bytes.get(name_start..i).unwrap_or(&[]);
        while i < len && bytes.get(i).is_some_and(u8::is_ascii_whitespace) {
            i += 1;
        }
        if bytes.get(i) != Some(&b'=') {
            continue;
        }
        i += 1;
        while i < len && bytes.get(i).is_some_and(u8::is_ascii_whitespace) {
            i += 1;
        }
        let val_opt = if let Some(&q) = bytes.get(i).filter(|&&b| b == b'"' || b == b'\'') {
            i += 1;
            let vs = i;
            while i < len && bytes.get(i) != Some(&q) {
                i += 1;
            }
            let v = attrs.get(vs..i);
            if i < len {
                i += 1;
            }
            v
        } else {
            let vs = i;
            while i < len && !bytes.get(i).is_some_and(u8::is_ascii_whitespace) {
                i += 1;
            }
            attrs.get(vs..i)
        };
        if name_slice == key_bytes {
            return val_opt;
        }
    }
    None
}
