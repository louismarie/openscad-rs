use crate::math::{deg_to_rad, Vec2, Vec3};
use crate::mesh::{merge_many_meshes, weld_mesh, TriangleMesh};
use crate::primitives::{fragments_for_radius, ring_signed_area, Geometry2D, Polygon2D};

/// Triangulate a 2D polygon (CCW outer ring + optional CW hole rings).
///
/// Returned indices refer to the concatenated vertex buffer `[outer..., holes[0]..., holes[1]...]`.
pub fn triangulate_polygon_2d(outer: &[Vec2], holes: &[Vec<Vec2>]) -> Vec<[usize; 3]> {
    if outer.len() < 3 {
        return Vec::new();
    }

    // Build flat vertex list preserving original indices.
    let mut all_pts: Vec<Vec2> =
        Vec::with_capacity(outer.len() + holes.iter().map(Vec::len).sum::<usize>());
    all_pts.extend_from_slice(outer);

    let mut outer_indices: Vec<usize> = (0..outer.len()).collect();
    if ring_signed_area(outer) < 0.0 {
        outer_indices.reverse();
    }

    // Collect holes with their starting indices in `all_pts`.
    let mut hole_rings: Vec<Vec<usize>> = Vec::with_capacity(holes.len());
    for hole in holes {
        if hole.len() < 3 {
            continue;
        }
        let start = all_pts.len();
        all_pts.extend_from_slice(hole);
        let mut indices: Vec<usize> = (start..(start + hole.len())).collect();
        // Holes must be CW (negative signed area)
        if ring_signed_area(hole) > 0.0 {
            indices.reverse();
        }
        hole_rings.push(indices);
    }

    // Sort holes by their rightmost X coordinate descending for deterministic bridging.
    hole_rings.sort_by(|a, b| {
        let max_x_a = a
            .iter()
            .filter_map(|&i| all_pts.get(i).map(|p| p.0))
            .fold(f64::NEG_INFINITY, f64::max);
        let max_x_b = b
            .iter()
            .filter_map(|&i| all_pts.get(i).map(|p| p.0))
            .fold(f64::NEG_INFINITY, f64::max);
        max_x_b.total_cmp(&max_x_a)
    });

    // Bridge each hole into the outer polygon.
    let mut merged = outer_indices;
    for hole in hole_rings {
        merged = bridge_hole(&all_pts, merged, &hole);
    }

    ear_clip(&all_pts, merged)
}

fn bridge_hole(pts: &[Vec2], outer: Vec<usize>, hole: &[usize]) -> Vec<usize> {
    if hole.is_empty() || outer.is_empty() {
        return outer;
    }

    // Find rightmost vertex in hole.
    let mut best_hole_pos = 0usize;
    let mut best_x = f64::NEG_INFINITY;
    for (pos, &idx) in hole.iter().enumerate() {
        if let Some(&p) = pts.get(idx) {
            if p.0 > best_x {
                best_x = p.0;
                best_hole_pos = pos;
            }
        }
    }
    let Some(&hole_vert_idx) = hole.get(best_hole_pos) else {
        return outer;
    };
    let Some(&m_pt) = pts.get(hole_vert_idx) else {
        return outer;
    };

    // Find closest visible vertex on `outer` to the right of `m_pt` (or closest overall fallback).
    let n = outer.len();
    let mut best_outer_pos = 0usize;
    let mut best_dist = f64::INFINITY;
    let mut found_right = false;

    for (pos, &o_idx) in outer.iter().enumerate() {
        let Some(&o_pt) = pts.get(o_idx) else {
            continue;
        };
        let dx = o_pt.0 - m_pt.0;
        let dy = o_pt.1 - m_pt.1;
        let dist = dx * dx + dy * dy;
        if dist < 1e-18 {
            continue;
        }
        let is_right = dx >= -1e-9;

        // Ensure the bridge segment enters the local interior cone at `outer[pos]`.
        // This is critical when `outer` already contains duplicated bridge vertices from prior holes.
        let prev_idx = outer.get((pos + n - 1) % n).copied();
        let next_idx = outer.get((pos + 1) % n).copied();
        if let (Some(pi), Some(ni)) = (prev_idx, next_idx) {
            if let (Some(&p_prev), Some(&p_next)) = (pts.get(pi), pts.get(ni)) {
                if !in_local_interior_cone(p_prev, o_pt, p_next, m_pt) {
                    continue;
                }
            }
        }

        // Check that the bridge segment (m_pt -> o_pt) does not cross any outer edge or hole edge.
        let mut intersects = false;
        for i in 0..n {
            let (Some(&a_idx), Some(&b_idx)) = (outer.get(i), outer.get((i + 1) % n)) else {
                continue;
            };
            if a_idx == o_idx || b_idx == o_idx || a_idx == hole_vert_idx || b_idx == hole_vert_idx
            {
                continue;
            }
            if let (Some(&a), Some(&b)) = (pts.get(a_idx), pts.get(b_idx)) {
                if segments_properly_intersect(m_pt, o_pt, a, b)
                    || point_strictly_on_segment(a, m_pt, o_pt)
                {
                    intersects = true;
                    break;
                }
            }
        }
        if !intersects && !is_right {
            let hn = hole.len();
            for i in 0..hn {
                let (Some(&a_idx), Some(&b_idx)) = (hole.get(i), hole.get((i + 1) % hn)) else {
                    continue;
                };
                if a_idx == hole_vert_idx || b_idx == hole_vert_idx {
                    continue;
                }
                if let (Some(&a), Some(&b)) = (pts.get(a_idx), pts.get(b_idx)) {
                    if segments_properly_intersect(m_pt, o_pt, a, b) {
                        intersects = true;
                        break;
                    }
                }
            }
        }
        if intersects {
            continue;
        }

        if is_right && (!found_right || dist < best_dist) {
            found_right = true;
            best_dist = dist;
            best_outer_pos = pos;
        } else if !found_right && dist < best_dist {
            best_dist = dist;
            best_outer_pos = pos;
        }
    }

    // Splice hole into outer at `best_outer_pos`.
    let mut out = Vec::with_capacity(outer.len() + hole.len() + 2);
    for &idx in outer.iter().take(best_outer_pos + 1) {
        out.push(idx);
    }
    for k in 0..hole.len() {
        if let Some(&idx) = hole.get((best_hole_pos + k) % hole.len()) {
            out.push(idx);
        }
    }
    out.push(hole_vert_idx);
    if let Some(&bridge_outer) = outer.get(best_outer_pos) {
        out.push(bridge_outer);
    }
    for &idx in outer.iter().skip(best_outer_pos + 1) {
        out.push(idx);
    }
    out
}

fn orient2d(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    (b - a).cross(c - a)
}

fn in_local_interior_cone(prev: Vec2, curr: Vec2, next: Vec2, target: Vec2) -> bool {
    let turn = orient2d(prev, curr, next);
    if turn >= -1e-10 {
        // Convex or straight corner: interior is to the left of both incident edges.
        orient2d(prev, curr, target) >= -1e-9 && orient2d(curr, next, target) >= -1e-9
    } else {
        // Reflex corner: exterior is the narrow wedge to the right of both edges.
        !(orient2d(prev, curr, target) < -1e-9 && orient2d(curr, next, target) < -1e-9)
    }
}

fn point_strictly_on_segment(p: Vec2, a: Vec2, b: Vec2) -> bool {
    let ab = b - a;
    let len_sq = ab.0 * ab.0 + ab.1 * ab.1;
    if len_sq < 1e-18 {
        return false;
    }
    let cross = (p - a).cross(ab).abs();
    if cross * cross > 1e-16 * len_sq {
        return false;
    }
    let t = ((p.0 - a.0) * ab.0 + (p.1 - a.1) * ab.1) / len_sq;
    t > 1e-6 && t < 1.0 - 1e-6
}

fn segments_properly_intersect(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let o1 = orient2d(a, b, c);
    let o2 = orient2d(a, b, d);
    let o3 = orient2d(c, d, a);
    let o4 = orient2d(c, d, b);
    const EPS: f64 = 1e-10;
    ((o1 > EPS && o2 < -EPS) || (o1 < -EPS && o2 > EPS))
        && ((o3 > EPS && o4 < -EPS) || (o3 < -EPS && o4 > EPS))
}

fn point_in_triangle_2d(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let c1 = orient2d(a, b, p);
    let c2 = orient2d(b, c, p);
    let c3 = orient2d(c, a, p);
    c1 >= -1e-10 && c2 >= -1e-10 && c3 >= -1e-10
}

fn ear_clip(pts: &[Vec2], mut poly: Vec<usize>) -> Vec<[usize; 3]> {
    // Strip consecutive duplicate vertex indices before ear clipping.
    poly.dedup();
    while poly.len() > 1 && poly.first() == poly.last() {
        poly.pop();
    }

    let mut tris = Vec::new();
    let max_iters = poly.len().saturating_mul(poly.len()).max(16);
    let mut iter = 0usize;

    while poly.len() > 3 && iter < max_iters {
        iter += 1;
        let n = poly.len();
        let mut best_ear: Option<(usize, [usize; 3], f64)> = None;

        for i in 0..n {
            let prev = (i + n - 1) % n;
            let next = (i + 1) % n;
            let (Some(&ia), Some(&ib), Some(&ic)) = (poly.get(prev), poly.get(i), poly.get(next))
            else {
                continue;
            };
            if ia == ib || ib == ic || ic == ia {
                continue;
            }
            let (Some(&a), Some(&b), Some(&c)) = (pts.get(ia), pts.get(ib), pts.get(ic)) else {
                continue;
            };
            let area2 = orient2d(a, b, c);
            if area2 <= 1e-11 {
                continue;
            }
            let mut contains_any = false;
            for (j, &idx) in poly.iter().enumerate() {
                if j == prev || j == i || j == next || idx == ia || idx == ib || idx == ic {
                    continue;
                }
                if let Some(&p) = pts.get(idx) {
                    if point_in_triangle_2d(p, a, b, c) {
                        contains_any = true;
                        break;
                    }
                }
            }
            if !contains_any {
                // Quality metric: area2 / perimeter_sq favors well-shaped, non-sliver ears.
                let l0 = (b.0 - a.0).hypot(b.1 - a.1);
                let l1 = (c.0 - b.0).hypot(c.1 - b.1);
                let l2 = (a.0 - c.0).hypot(a.1 - c.1);
                let perim_sq = (l0 + l1 + l2).powi(2).max(1e-24);
                let quality = area2 / perim_sq;
                let better = match best_ear {
                    None => true,
                    Some((_, _, best_q)) => quality > best_q,
                };
                if better {
                    best_ear = Some((i, [ia, ib, ic], quality));
                }
            }
        }

        if let Some((ear_pos, tri, _)) = best_ear {
            tris.push(tri);
            poly.remove(ear_pos);
        } else {
            // Degenerate / collinear fallback: remove smallest-angle convex/collinear vertex.
            let mut removed = false;
            for i in 0..n {
                let prev = (i + n - 1) % n;
                let next = (i + 1) % n;
                if let (Some(&ia), Some(&ib), Some(&ic)) =
                    (poly.get(prev), poly.get(i), poly.get(next))
                {
                    if let (Some(&a), Some(&b), Some(&c)) = (pts.get(ia), pts.get(ib), pts.get(ic))
                    {
                        if orient2d(a, b, c) >= -1e-11 {
                            if orient2d(a, b, c) > 1e-12 && ia != ib && ib != ic && ic != ia {
                                tris.push([ia, ib, ic]);
                            }
                            poly.remove(i);
                            removed = true;
                            break;
                        }
                    }
                }
            }
            if !removed {
                break;
            }
        }
    }

    if poly.len() == 3 {
        if let (Some(&ia), Some(&ib), Some(&ic)) = (poly.first(), poly.get(1), poly.get(2)) {
            if ia != ib && ib != ic && ic != ia {
                if let (Some(&a), Some(&b), Some(&c)) = (pts.get(ia), pts.get(ib), pts.get(ic)) {
                    if orient2d(a, b, c).abs() > 1e-12 {
                        tris.push([ia, ib, ic]);
                    }
                }
            }
        }
    }

    tris
}

/// Linearly extrude 2D geometry along +Z (`linear_extrude`).
pub fn linear_extrude(
    geom: &Geometry2D,
    height: f64,
    center: bool,
    twist_deg: f64,
    scale: [f64; 2],
    slices: usize,
) -> TriangleMesh {
    if geom.is_empty()
        || !height.is_finite()
        || height <= 0.0
        || !twist_deg.is_finite()
        || !scale[0].is_finite()
        || !scale[1].is_finite()
    {
        return TriangleMesh::empty();
    }
    let sx_end = scale[0].max(0.0);
    let sy_end = scale[1].max(0.0);
    let num_slices = slices.clamp(1, 512);
    let z0 = if center { -height / 2.0 } else { 0.0 };

    let mut parts = Vec::with_capacity(geom.polygons.len());
    for poly in &geom.polygons {
        let part =
            extrude_single_polygon(poly, height, z0, twist_deg, [sx_end, sy_end], num_slices);
        if !part.is_empty() {
            parts.push(part);
        }
    }
    merge_many_meshes(parts)
}

fn extrude_single_polygon(
    poly: &Polygon2D,
    height: f64,
    z0: f64,
    twist_deg: f64,
    scale_end: [f64; 2],
    slices: usize,
) -> TriangleMesh {
    if poly.outer.len() < 3 {
        return TriangleMesh::empty();
    }

    // Collect all rings in deterministic order: outer (CCW) followed by holes (CW).
    let mut base_pts: Vec<Vec2> = Vec::new();
    let mut ring_ranges: Vec<(usize, usize)> = Vec::new();

    let mut outer = poly.outer.clone();
    if ring_signed_area(&outer) < 0.0 {
        outer.reverse();
    }
    let outer_start = base_pts.len();
    base_pts.extend_from_slice(&outer);
    ring_ranges.push((outer_start, outer.len()));

    let mut normalized_holes: Vec<Vec<Vec2>> = Vec::new();
    for h in &poly.holes {
        if h.len() < 3 {
            continue;
        }
        let mut hr = h.clone();
        if ring_signed_area(&hr) > 0.0 {
            hr.reverse();
        }
        let start = base_pts.len();
        base_pts.extend_from_slice(&hr);
        ring_ranges.push((start, hr.len()));
        normalized_holes.push(hr);
    }

    let pts_per_slice = base_pts.len();
    let cap_tris = triangulate_polygon_2d(&outer, &normalized_holes);
    if cap_tris.is_empty() {
        return TriangleMesh::empty();
    }

    let top_collapsed = scale_end[0] <= 1e-9 || scale_end[1] <= 1e-9;

    let mut vertices = Vec::with_capacity(pts_per_slice * (slices + 1));
    for k in 0..=slices {
        let t = (k as f64) / (slices as f64);
        let z = z0 + t * height;
        let sx = 1.0 + (scale_end[0] - 1.0) * t;
        let sy = 1.0 + (scale_end[1] - 1.0) * t;
        // OpenSCAD twist is clockwise around +Z as z increases, applied BEFORE non-uniform scale.
        let angle = -deg_to_rad(twist_deg * t);
        let (sa, ca) = angle.sin_cos();

        for &p in &base_pts {
            let rx = p.0 * ca - p.1 * sa;
            let ry = p.0 * sa + p.1 * ca;
            vertices.push(Vec3(rx * sx, ry * sy, z));
        }
    }

    let mut triangles = Vec::new();

    // Bottom cap (at slice 0): flip to face -Z.
    for &[a, b, c] in &cap_tris {
        triangles.push([a, c, b]);
    }

    // Side walls between slice k and k+1.
    // Match upstream OpenSCAD quad diagonal choice: flips with twist sign AND for CW hole rings
    // so both outer and hole walls follow the same helical ruling direction.
    let base_flip_diag = twist_deg < 0.0;
    for k in 0..slices {
        let off0 = k * pts_per_slice;
        let off1 = (k + 1) * pts_per_slice;
        for (ring_idx, &(start, len)) in ring_ranges.iter().enumerate() {
            let is_hole = ring_idx > 0;
            let flip_diag = base_flip_diag ^ is_hole;
            for i in 0..len {
                let next = (i + 1) % len;
                let u0 = off0 + start + i;
                let v0 = off0 + start + next;
                let u1 = off1 + start + i;
                let v1 = off1 + start + next;
                if flip_diag {
                    triangles.push([u0, v0, u1]);
                    triangles.push([v0, v1, u1]);
                } else {
                    triangles.push([u0, v0, v1]);
                    triangles.push([u0, v1, u1]);
                }
            }
        }
    }

    // Top cap (at slice `slices`): faces +Z (omit if scaled to zero).
    if !top_collapsed {
        let top_off = slices * pts_per_slice;
        for &[a, b, c] in &cap_tris {
            triangles.push([top_off + a, top_off + b, top_off + c]);
        }
    }

    let mesh = TriangleMesh {
        vertices,
        triangles,
        triangle_colors: Vec::new(),
    };
    if top_collapsed {
        weld_mesh(&mesh)
    } else {
        mesh
    }
}

/// Revolve 2D geometry around the Z axis (`rotate_extrude(angle, $fn, $fa, $fs)`).
///
/// Maps 2D `(x, y)` to 3D `(x * cos(theta), x * sin(theta), y)`. Supports full 360-degree
/// revolutions as well as partial angles (e.g. `angle=180` or `angle=270`) with watertight end caps.
pub fn rotate_extrude(
    geom: &Geometry2D,
    angle_deg: f64,
    fn_val: f64,
    fa: f64,
    fs: f64,
) -> TriangleMesh {
    if geom.is_empty() || !angle_deg.is_finite() || angle_deg.abs() < 1e-9 {
        return TriangleMesh::empty();
    }

    let clamped_angle = angle_deg.clamp(-360.0, 360.0);
    let is_full = clamped_angle.abs() >= 360.0 - 1e-7;

    let mut max_r = 0.0f64;
    for poly in &geom.polygons {
        for p in &poly.outer {
            max_r = max_r.max(p.0.abs());
        }
        for h in &poly.holes {
            for p in h {
                max_r = max_r.max(p.0.abs());
            }
        }
    }
    if max_r <= 1e-9 {
        return TriangleMesh::empty();
    }

    let full_seg = fragments_for_radius(max_r, fn_val, fa, fs);
    let steps = if is_full {
        full_seg
    } else {
        ((full_seg as f64) * clamped_angle.abs() / 360.0)
            .ceil()
            .clamp(1.0, 512.0) as usize
    };

    let mut parts = Vec::with_capacity(geom.polygons.len());
    for poly in &geom.polygons {
        let part = revolve_single_polygon(poly, clamped_angle, is_full, steps);
        if !part.is_empty() {
            parts.push(part);
        }
    }
    merge_many_meshes(parts)
}

fn revolve_single_polygon(
    poly: &Polygon2D,
    angle_deg: f64,
    is_full: bool,
    steps: usize,
) -> TriangleMesh {
    if poly.outer.len() < 3 {
        return TriangleMesh::empty();
    }

    // OpenSCAD requires all points of a revolved polygon to lie on one side of the Y axis (x >= 0 or x <= 0).
    let mut has_pos = false;
    let mut has_neg = false;
    let mut touches_axis = false;
    for &p in poly
        .outer
        .iter()
        .chain(poly.holes.iter().flat_map(|h| h.iter()))
    {
        if p.0 > 1e-9 {
            has_pos = true;
        } else if p.0 < -1e-9 {
            has_neg = true;
        } else {
            touches_axis = true;
        }
    }
    if has_pos && has_neg {
        return TriangleMesh::empty();
    }

    let mut base_pts: Vec<Vec2> = Vec::new();
    let mut ring_ranges: Vec<(usize, usize)> = Vec::new();

    let mut outer = poly.outer.clone();
    if ring_signed_area(&outer) < 0.0 {
        outer.reverse();
    }
    let outer_start = base_pts.len();
    base_pts.extend_from_slice(&outer);
    ring_ranges.push((outer_start, outer.len()));

    let mut normalized_holes: Vec<Vec<Vec2>> = Vec::new();
    for h in &poly.holes {
        if h.len() < 3 {
            continue;
        }
        let mut hr = h.clone();
        if ring_signed_area(&hr) > 0.0 {
            hr.reverse();
        }
        let start = base_pts.len();
        base_pts.extend_from_slice(&hr);
        ring_ranges.push((start, hr.len()));
        normalized_holes.push(hr);
    }

    let pts_per_slice = base_pts.len();
    let slice_count = if is_full { steps } else { steps + 1 };

    let mut vertices = Vec::with_capacity(pts_per_slice * slice_count);
    for k in 0..slice_count {
        let theta = if is_full {
            deg_to_rad(360.0 * (k as f64) / (steps as f64))
        } else {
            deg_to_rad(angle_deg * (k as f64) / (steps as f64))
        };
        let (st, ct) = theta.sin_cos();
        for &p in &base_pts {
            let x = if p.0.abs() < 1e-9 { 0.0 } else { p.0 };
            vertices.push(Vec3(x * ct, x * st, p.1));
        }
    }

    let mut triangles = Vec::with_capacity(pts_per_slice * steps * 2 + pts_per_slice * 2);

    // Side surfaces between angular slice k and next_k.
    for k in 0..steps {
        let next_k = if is_full { (k + 1) % steps } else { k + 1 };
        let off0 = k * pts_per_slice;
        let off1 = next_k * pts_per_slice;
        for &(start, len) in &ring_ranges {
            for i in 0..len {
                let next = (i + 1) % len;
                let u0 = off0 + start + i;
                let v0 = off0 + start + next;
                let u1 = off1 + start + i;
                let v1 = off1 + start + next;
                triangles.push([u0, u1, v1]);
                triangles.push([u0, v1, v0]);
            }
        }
    }

    // End caps for partial revolutions.
    if !is_full {
        let cap_tris = triangulate_polygon_2d(&outer, &normalized_holes);
        let end_off = steps * pts_per_slice;
        for &[a, b, c] in &cap_tris {
            // Start cap at theta = 0 (outward normal -Y for x >= 0, angle > 0)
            triangles.push([a, b, c]);
            // End cap at theta = angle (outward normal +T_theta)
            triangles.push([end_off + a, end_off + c, end_off + b]);
        }
    }

    let mut mesh = TriangleMesh {
        vertices,
        triangles,
        triangle_colors: Vec::new(),
    };
    if touches_axis {
        mesh = weld_mesh(&mesh);
    }
    if mesh.signed_volume() < 0.0 {
        mesh.invert();
    }
    mesh
}
