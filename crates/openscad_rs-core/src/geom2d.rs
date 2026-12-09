use crate::math::Vec2;
use crate::mesh::TriangleMesh;
use crate::primitives::{fragments_for_radius, ring_signed_area, Geometry2D, Polygon2D};
use std::collections::BTreeMap;
use std::f64::consts::PI;

const WELD2_SCALE: f64 = 1_000_000.0;

type PtKey2 = (i64, i64);
type EdgeKey2 = (PtKey2, PtKey2);

#[inline]
fn quantize_vec2(p: Vec2) -> (i64, i64) {
    let q = |x: f64| -> i64 {
        let val = if x.abs() < 1e-11 { 0.0 } else { x };
        (val * WELD2_SCALE).round().clamp(-9e15, 9e15) as i64
    };
    (q(p.0), q(p.1))
}

#[inline]
fn orient2d(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

fn line_intersection_2d(p1: Vec2, d1: Vec2, p2: Vec2, d2: Vec2) -> Option<Vec2> {
    let denom = d1.0 * d2.1 - d1.1 * d2.0;
    if denom.abs() < 1e-12 {
        return None;
    }
    let diff = Vec2(p2.0 - p1.0, p2.1 - p1.1);
    let t = (diff.0 * d2.1 - diff.1 * d2.0) / denom;
    Some(Vec2(p1.0 + d1.0 * t, p1.1 + d1.1 * t))
}

/// Offset a 2D geometry outward (positive) or inward (negative).
///
/// Matches OpenSCAD `offset(r = ...)` (rounded corners) and `offset(delta = ..., chamfer = ...)`.
pub fn offset_2d(
    geom: &Geometry2D,
    r: Option<f64>,
    delta: Option<f64>,
    chamfer: bool,
    fn_val: f64,
    fa: f64,
    fs: f64,
) -> Geometry2D {
    let (dist, round_corners, use_chamfer) = if let Some(rv) = r {
        (rv, true, false)
    } else if let Some(dv) = delta {
        (dv, false, chamfer)
    } else {
        return geom.clone();
    };

    if !dist.is_finite() || dist.abs() < 1e-12 {
        return geom.clone();
    }

    let arc_segs_full = fragments_for_radius(dist.abs(), fn_val, fa, fs);
    let mut out_polys = Vec::with_capacity(geom.polygons.len());

    for poly in &geom.polygons {
        let mut outer = poly.outer.clone();
        if ring_signed_area(&outer) < 0.0 {
            outer.reverse();
        }
        let Some(new_outer) = offset_ring(
            &outer,
            dist,
            round_corners,
            use_chamfer,
            arc_segs_full,
            true,
        ) else {
            continue;
        };

        let mut new_holes = Vec::new();
        for h in &poly.holes {
            let mut hr = h.clone();
            if ring_signed_area(&hr) > 0.0 {
                hr.reverse();
            }
            if let Some(nh) =
                offset_ring(&hr, dist, round_corners, use_chamfer, arc_segs_full, false)
            {
                new_holes.push(nh);
            }
        }

        out_polys.push(Polygon2D {
            outer: new_outer,
            holes: new_holes,
        });
    }

    Geometry2D {
        polygons: out_polys,
    }
}

fn offset_ring(
    ring: &[Vec2],
    dist: f64,
    round_corners: bool,
    chamfer: bool,
    arc_segs_full: usize,
    expect_positive_area: bool,
) -> Option<Vec<Vec2>> {
    // Remove consecutive duplicate vertices first.
    let mut pts: Vec<Vec2> = Vec::with_capacity(ring.len());
    for &p in ring {
        if let Some(&last) = pts.last() {
            if (p.0 - last.0).abs() < 1e-10 && (p.1 - last.1).abs() < 1e-10 {
                continue;
            }
        }
        pts.push(p);
    }
    while pts.len() >= 2 {
        if let (Some(&first), Some(&last)) = (pts.first(), pts.last()) {
            if (first.0 - last.0).abs() < 1e-10 && (first.1 - last.1).abs() < 1e-10 {
                pts.pop();
                continue;
            }
        }
        break;
    }
    let n = pts.len();
    if n < 3 {
        return None;
    }

    // Compute unit directions and right-hand (outward for CCW, inward-into-hole for CW) normals.
    let mut dirs = Vec::with_capacity(n);
    let mut normals = Vec::with_capacity(n);
    for i in 0..n {
        let a = *pts.get(i)?;
        let b = *pts.get((i + 1) % n)?;
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-12 {
            return None;
        }
        let ux = dx / len;
        let uy = dy / len;
        dirs.push(Vec2(ux, uy));
        normals.push(Vec2(uy, -ux));
    }

    let mut out: Vec<Vec2> = Vec::with_capacity(n * 4);
    for i in 0..n {
        let prev = (i + n - 1) % n;
        let v = *pts.get(i)?;
        let d_prev = *dirs.get(prev)?;
        let d_curr = *dirs.get(i)?;
        let n_prev = *normals.get(prev)?;
        let n_curr = *normals.get(i)?;

        let p_prev_end = Vec2(v.0 + n_prev.0 * dist, v.1 + n_prev.1 * dist);
        let p_curr_start = Vec2(v.0 + n_curr.0 * dist, v.1 + n_curr.1 * dist);

        // Positive cross means turning left (convex for CCW outer ring).
        let turn = d_prev.0 * d_curr.1 - d_prev.1 * d_curr.0;
        let is_outer_corner = (dist > 0.0 && turn > 1e-9) || (dist < 0.0 && turn < -1e-9);

        if is_outer_corner {
            if round_corners {
                // Sweep circular arc from p_prev_end to p_curr_start around `v` with radius |dist|.
                let a0 = (p_prev_end.1 - v.1).atan2(p_prev_end.0 - v.0);
                let a1 = (p_curr_start.1 - v.1).atan2(p_curr_start.0 - v.0);
                let mut delta_a = a1 - a0;
                if dist > 0.0 {
                    while delta_a <= 0.0 {
                        delta_a += 2.0 * PI;
                    }
                } else {
                    while delta_a >= 0.0 {
                        delta_a -= 2.0 * PI;
                    }
                }
                let steps = ((arc_segs_full as f64) * delta_a.abs() / (2.0 * PI))
                    .ceil()
                    .max(1.0) as usize;
                let rad = dist.abs();
                for s in 0..=steps {
                    let ang = a0 + delta_a * (s as f64) / (steps as f64);
                    let (sa, ca) = ang.sin_cos();
                    push_2d_dedup(&mut out, Vec2(v.0 + rad * ca, v.1 + rad * sa));
                }
            } else if chamfer {
                // OpenSCAD / Clipper jtSquare chamfer: cut corner by line tangent to circle of
                // radius |dist| at the angle bisector `b`.
                let bx = n_prev.0 + n_curr.0;
                let by = n_prev.1 + n_curr.1;
                let blen = bx.hypot(by);
                if blen > 1e-9 {
                    let b = Vec2(bx / blen, by / blen);
                    let cut_pt = Vec2(v.0 + b.0 * dist, v.1 + b.1 * dist);
                    let cut_dir = Vec2(-b.1, b.0);
                    let c1 = line_intersection_2d(p_prev_end, d_prev, cut_pt, cut_dir)
                        .unwrap_or(p_prev_end);
                    let c2 = line_intersection_2d(p_curr_start, d_curr, cut_pt, cut_dir)
                        .unwrap_or(p_curr_start);
                    push_2d_dedup(&mut out, c1);
                    push_2d_dedup(&mut out, c2);
                } else {
                    push_2d_dedup(&mut out, p_prev_end);
                    push_2d_dedup(&mut out, p_curr_start);
                }
            } else {
                // Sharp miter join (with safety limit for near-parallel edges).
                if let Some(miter) = line_intersection_2d(p_prev_end, d_prev, p_curr_start, d_curr)
                {
                    push_2d_dedup(&mut out, miter);
                } else {
                    push_2d_dedup(&mut out, p_prev_end);
                    push_2d_dedup(&mut out, p_curr_start);
                }
            }
        } else {
            // Concave / inward corner or collinear: miter intersection.
            if let Some(miter) = line_intersection_2d(p_prev_end, d_prev, p_curr_start, d_curr) {
                push_2d_dedup(&mut out, miter);
            } else {
                push_2d_dedup(&mut out, p_curr_start);
            }
        }
    }

    // Close clean deduplication between last and first point.
    while out.len() >= 2 {
        if let (Some(&first), Some(&last)) = (out.first(), out.last()) {
            if (first.0 - last.0).abs() < 1e-9 && (first.1 - last.1).abs() < 1e-9 {
                out.pop();
                continue;
            }
        }
        break;
    }

    if out.len() < 3 {
        return None;
    }
    let area = ring_signed_area(&out);
    if expect_positive_area && area <= 1e-9 {
        return None;
    }
    if !expect_positive_area && area >= -1e-9 {
        return None;
    }
    Some(out)
}

#[inline]
fn push_2d_dedup(pts: &mut Vec<Vec2>, p: Vec2) {
    if let Some(&last) = pts.last() {
        if (last.0 - p.0).abs() < 1e-9 && (last.1 - p.1).abs() < 1e-9 {
            return;
        }
    }
    pts.push(p);
}

/// Project a 3D mesh into a 2D [`Geometry2D`] (`projection(cut=true|false)`).
///
/// - `cut = true`: cross-section slice of the solid at the `z = 0` plane.
/// - `cut = false`: orthographic shadow/silhouette projection onto the XY plane.
pub fn project_mesh_to_2d(mesh: &TriangleMesh, cut: bool) -> Geometry2D {
    if mesh.is_empty() {
        return Geometry2D::empty();
    }
    if cut {
        let mut geom = slice_mesh_at_z(mesh, 1e-7);
        if geom.is_empty() {
            geom = slice_mesh_at_z(mesh, -1e-7);
        }
        geom
    } else {
        silhouette_project_xy(mesh)
    }
}

/// Slice a closed 3D mesh with horizontal plane `z = z_plane`, returning CCW outer + CW hole rings.
fn slice_mesh_at_z(mesh: &TriangleMesh, z_plane: f64) -> Geometry2D {
    let mut segments: Vec<(Vec2, Vec2)> = Vec::new();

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

        let verts = [a, b, c];
        let dists = [da, db, dc];

        // Find the crossing segment on the triangle boundary.
        // Consistent orientation: edge crossing from below -> above gives start point,
        // edge crossing from above -> below gives end point!
        // Wait: check direction for a vertical wall facing +X:
        // Triangle CCW from outside (+X): (0,0,0) -> (0,1,0) -> (0,1,1).
        // Edge (0,0,0)->(0,1,0) below; (0,1,0)->(0,1,1) below->above at (0,1); (0,1,1)->(0,0,0) above->below at (0,0.5).
        // From (0,0.5) to (0,1) goes +Y (CCW around solid interior in -X!).
        // So directed segment is: (above->below intersection) -> (below->above intersection)!
        let mut pt_ab_to_bl: Option<Vec2> = None;
        let mut pt_bl_to_ab: Option<Vec2> = None;

        for e in 0..3 {
            let next = (e + 1) % 3;
            let u_up = above[e];
            let v_up = above[next];
            if u_up == v_up {
                continue;
            }
            let du = dists[e];
            let dv = dists[next];
            let denom = du - dv;
            if denom.abs() < 1e-15 {
                continue;
            }
            let t = (du / denom).clamp(0.0, 1.0);
            let p = verts[e].lerp(verts[next], t);
            let p2 = Vec2(p.0, p.1);
            if u_up && !v_up {
                pt_ab_to_bl = Some(p2);
            } else {
                pt_bl_to_ab = Some(p2);
            }
        }

        if let (Some(p0), Some(p1)) = (pt_ab_to_bl, pt_bl_to_ab) {
            if (p1.0 - p0.0).hypot(p1.1 - p0.1) > 1e-9 {
                segments.push((p0, p1));
            }
        }
    }

    if segments.is_empty() {
        return Geometry2D::empty();
    }

    let rings = stitch_directed_segments(&segments);
    classify_rings_to_geometry(rings)
}

/// Orthographic silhouette projection onto XY (`projection(cut=false)`).
fn silhouette_project_xy(mesh: &TriangleMesh) -> Geometry2D {
    // Extract all upward-facing triangles projected to XY.
    let mut up_tris: Vec<[Vec2; 3]> = Vec::new();
    let mut directed_edges: BTreeMap<EdgeKey2, (Vec2, Vec2, usize)> = BTreeMap::new();

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };
        let n = (b - a).cross(c - a);
        if n.2 <= 1e-11 {
            continue;
        }
        let p0 = Vec2(a.0, a.1);
        let p1 = Vec2(b.0, b.1);
        let p2 = Vec2(c.0, c.1);
        if orient2d(p0, p1, p2) <= 1e-11 {
            continue;
        }
        up_tris.push([p0, p1, p2]);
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

    if up_tris.is_empty() {
        return Geometry2D::empty();
    }

    let raw_segs: Vec<(Vec2, Vec2)> = directed_edges
        .into_values()
        .filter(|(_, _, cnt)| *cnt > 0)
        .map(|(u, v, _)| (u, v))
        .collect();

    extract_union_boundary(&raw_segs, &up_tris)
}

/// Compute the 2D boolean union of arbitrary polygons (splitting intersecting boundaries).
pub fn union_2d_polygons(geom: &Geometry2D) -> Geometry2D {
    if geom.polygons.len() <= 1 {
        return geom.clone();
    }
    let mut tris: Vec<[Vec2; 3]> = Vec::new();
    let mut segs: Vec<(Vec2, Vec2)> = Vec::new();
    for poly in &geom.polygons {
        let mut all_pts = poly.outer.clone();
        for h in &poly.holes {
            all_pts.extend_from_slice(h);
        }
        let tri_idx = crate::extrude::triangulate_polygon_2d(&poly.outer, &poly.holes);
        for [ia, ib, ic] in tri_idx {
            if let (Some(&a), Some(&b), Some(&c)) =
                (all_pts.get(ia), all_pts.get(ib), all_pts.get(ic))
            {
                if orient2d(a, b, c) > 1e-11 {
                    tris.push([a, b, c]);
                }
            }
        }
        for i in 0..poly.outer.len() {
            if let (Some(&a), Some(&b)) = (
                poly.outer.get(i),
                poly.outer.get((i + 1) % poly.outer.len()),
            ) {
                segs.push((a, b));
            }
        }
        for h in &poly.holes {
            for i in 0..h.len() {
                if let (Some(&a), Some(&b)) = (h.get(i), h.get((i + 1) % h.len())) {
                    segs.push((a, b));
                }
            }
        }
    }
    extract_union_boundary(&segs, &tris)
}

/// Split candidate boundary segments at all pairwise intersections and keep exterior/hole boundaries.
fn extract_union_boundary(raw_segs: &[(Vec2, Vec2)], cover_tris: &[[Vec2; 3]]) -> Geometry2D {
    let m = raw_segs.len();
    if m == 0 {
        return Geometry2D::empty();
    }

    // 1. Collect split parameters t in [0, 1] for each segment from all pairwise intersections.
    let mut split_ts: Vec<Vec<f64>> = vec![vec![0.0, 1.0]; m];

    for i in 0..m {
        let Some(&(a0, a1)) = raw_segs.get(i) else {
            continue;
        };
        let da = Vec2(a1.0 - a0.0, a1.1 - a0.1);
        let len_a_sq = da.0 * da.0 + da.1 * da.1;
        if len_a_sq < 1e-18 {
            continue;
        }

        for j in (i + 1)..m {
            let Some(&(b0, b1)) = raw_segs.get(j) else {
                continue;
            };
            let db = Vec2(b1.0 - b0.0, b1.1 - b0.1);
            let denom = da.0 * db.1 - da.1 * db.0;

            if denom.abs() > 1e-11 {
                let diff = Vec2(b0.0 - a0.0, b0.1 - a0.1);
                let ta = (diff.0 * db.1 - diff.1 * db.0) / denom;
                let tb = (diff.0 * da.1 - diff.1 * da.0) / denom;
                if (-1e-7..=1.0 + 1e-7).contains(&ta) && (-1e-7..=1.0 + 1e-7).contains(&tb) {
                    let ta_c = ta.clamp(0.0, 1.0);
                    let tb_c = tb.clamp(0.0, 1.0);
                    if ta_c > 1e-7 && ta_c < 1.0 - 1e-7 {
                        if let Some(v) = split_ts.get_mut(i) {
                            v.push(ta_c);
                        }
                    }
                    if tb_c > 1e-7 && tb_c < 1.0 - 1e-7 {
                        if let Some(v) = split_ts.get_mut(j) {
                            v.push(tb_c);
                        }
                    }
                }
            } else {
                // Collinear overlap: project endpoints onto each other.
                let cross_col = (b0.0 - a0.0) * da.1 - (b0.1 - a0.1) * da.0;
                if cross_col * cross_col < 1e-12 * len_a_sq {
                    for pt in [b0, b1] {
                        let t = ((pt.0 - a0.0) * da.0 + (pt.1 - a0.1) * da.1) / len_a_sq;
                        if t > 1e-7 && t < 1.0 - 1e-7 {
                            if let Some(v) = split_ts.get_mut(i) {
                                v.push(t);
                            }
                        }
                    }
                    let len_b_sq = db.0 * db.0 + db.1 * db.1;
                    if len_b_sq > 1e-18 {
                        for pt in [a0, a1] {
                            let t = ((pt.0 - b0.0) * db.0 + (pt.1 - b0.1) * db.1) / len_b_sq;
                            if t > 1e-7 && t < 1.0 - 1e-7 {
                                if let Some(v) = split_ts.get_mut(j) {
                                    v.push(t);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    // 2. Keep only sub-segments that lie on the true boundary (inside on left, outside on right).
    let mut kept_map: BTreeMap<EdgeKey2, (Vec2, Vec2)> = BTreeMap::new();

    for (i, &(a0, a1)) in raw_segs.iter().enumerate() {
        let Some(ts) = split_ts.get_mut(i) else {
            continue;
        };
        ts.sort_by(f64::total_cmp);

        for w in ts.windows(2) {
            let (Some(&t0), Some(&t1)) = (w.first(), w.get(1)) else {
                continue;
            };
            if t1 - t0 < 1e-7 {
                continue;
            }
            let p0 = Vec2(a0.0 + (a1.0 - a0.0) * t0, a0.1 + (a1.1 - a0.1) * t0);
            let p1 = Vec2(a0.0 + (a1.0 - a0.0) * t1, a0.1 + (a1.1 - a0.1) * t1);
            let dx = p1.0 - p0.0;
            let dy = p1.1 - p0.1;
            let len = dx.hypot(dy);
            if len < 1e-8 {
                continue;
            }
            let mid = Vec2(0.5 * (p0.0 + p1.0), 0.5 * (p0.1 + p1.1));
            // Probe slightly to the right (exterior) and slightly to the left (interior).
            let probe_dist = (len * 0.01).clamp(1e-5, 1e-3);
            let right_normal = Vec2(dy / len, -dx / len);
            let probe_right = Vec2(
                mid.0 + right_normal.0 * probe_dist,
                mid.1 + right_normal.1 * probe_dist,
            );
            let probe_left = Vec2(
                mid.0 - right_normal.0 * probe_dist,
                mid.1 - right_normal.1 * probe_dist,
            );

            let right_inside = point_in_any_tri(probe_right, cover_tris);
            let left_inside = point_in_any_tri(probe_left, cover_tris);

            if left_inside && !right_inside {
                let k0 = quantize_vec2(p0);
                let k1 = quantize_vec2(p1);
                if k0 != k1 {
                    kept_map.entry((k0, k1)).or_insert((p0, p1));
                }
            }
        }
    }

    let kept_segs: Vec<(Vec2, Vec2)> = kept_map.into_values().collect();
    let rings = stitch_directed_segments(&kept_segs);
    classify_rings_to_geometry(rings)
}

fn point_in_any_tri(p: Vec2, tris: &[[Vec2; 3]]) -> bool {
    for &[a, b, c] in tris {
        // Fast AABB reject
        let min_x = a.0.min(b.0).min(c.0);
        let max_x = a.0.max(b.0).max(c.0);
        if p.0 < min_x - 1e-9 || p.0 > max_x + 1e-9 {
            continue;
        }
        let min_y = a.1.min(b.1).min(c.1);
        let max_y = a.1.max(b.1).max(c.1);
        if p.1 < min_y - 1e-9 || p.1 > max_y + 1e-9 {
            continue;
        }
        if orient2d(a, b, p) >= -1e-9 && orient2d(b, c, p) >= -1e-9 && orient2d(c, a, p) >= -1e-9 {
            return true;
        }
    }
    false
}

/// Stitch directed 2D segments into closed simplified polygon rings.
fn stitch_directed_segments(segments: &[(Vec2, Vec2)]) -> Vec<Vec<Vec2>> {
    let mut outgoing: BTreeMap<(i64, i64), Vec<usize>> = BTreeMap::new();
    for (idx, &(a, _)) in segments.iter().enumerate() {
        outgoing.entry(quantize_vec2(a)).or_default().push(idx);
    }

    let mut used = vec![false; segments.len()];
    let mut rings: Vec<Vec<Vec2>> = Vec::new();

    for start_idx in 0..segments.len() {
        if used.get(start_idx).copied().unwrap_or(true) {
            continue;
        }
        let Some(&(start_a, mut cur_b)) = segments.get(start_idx) else {
            continue;
        };
        if let Some(slot) = used.get_mut(start_idx) {
            *slot = true;
        }
        let start_key = quantize_vec2(start_a);
        let mut ring = vec![start_a];
        let mut cur_dir = Vec2(cur_b.0 - start_a.0, cur_b.1 - start_a.1);

        let max_steps = segments.len() + 2;
        for _ in 0..max_steps {
            let cur_key = quantize_vec2(cur_b);
            if cur_key == start_key {
                break;
            }
            ring.push(cur_b);

            let Some(cands) = outgoing.get(&cur_key) else {
                break;
            };
            // Pick unused outgoing edge with sharpest right turn (or deterministic first if unique).
            let mut chosen: Option<usize> = None;
            let mut best_angle = f64::INFINITY;
            let in_angle = cur_dir.1.atan2(cur_dir.0);

            for &ci in cands {
                if used.get(ci).copied().unwrap_or(true) {
                    continue;
                }
                let Some(&(ca, cb)) = segments.get(ci) else {
                    continue;
                };
                let out_angle = (cb.1 - ca.1).atan2(cb.0 - ca.0);
                let mut turn = out_angle - in_angle;
                while turn <= -PI {
                    turn += 2.0 * PI;
                }
                while turn > PI {
                    turn -= 2.0 * PI;
                }
                if turn < best_angle {
                    best_angle = turn;
                    chosen = Some(ci);
                }
            }

            let Some(next_idx) = chosen else {
                break;
            };
            if let Some(slot) = used.get_mut(next_idx) {
                *slot = true;
            }
            if let Some(&(na, nb)) = segments.get(next_idx) {
                cur_dir = Vec2(nb.0 - na.0, nb.1 - na.1);
                cur_b = nb;
            } else {
                break;
            }
        }

        let simplified = simplify_collinear_ring(&ring);
        if simplified.len() >= 3 && ring_signed_area(&simplified).abs() > 1e-9 {
            rings.push(simplified);
        }
    }

    rings
}

/// Remove redundant collinear vertices on straight segments.
fn simplify_collinear_ring(ring: &[Vec2]) -> Vec<Vec2> {
    let n = ring.len();
    if n < 3 {
        return ring.to_vec();
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = (i + n - 1) % n;
        let next = (i + 1) % n;
        let (Some(&a), Some(&b), Some(&c)) = (ring.get(prev), ring.get(i), ring.get(next)) else {
            continue;
        };
        let ab = Vec2(b.0 - a.0, b.1 - a.1);
        let bc = Vec2(c.0 - b.0, c.1 - b.1);
        let lab = ab.0.hypot(ab.1);
        let lbc = bc.0.hypot(bc.1);
        if lab < 1e-10 || lbc < 1e-10 {
            continue;
        }
        let cross = (ab.0 * bc.1 - ab.1 * bc.0).abs();
        let dot = ab.0 * bc.0 + ab.1 * bc.1;
        // Skip middle vertex if strictly collinear in same direction.
        if cross < 1e-9 * lab * lbc && dot > 0.0 {
            continue;
        }
        out.push(b);
    }
    out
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

/// Classify CCW outer rings and CW hole rings into [`Geometry2D`].
fn classify_rings_to_geometry(rings: Vec<Vec<Vec2>>) -> Geometry2D {
    let mut outers: Vec<(f64, Polygon2D)> = Vec::new();
    let mut holes: Vec<Vec<Vec2>> = Vec::new();

    for ring in rings {
        let area = ring_signed_area(&ring);
        if area > 1e-9 {
            outers.push((
                area,
                Polygon2D {
                    outer: ring,
                    holes: Vec::new(),
                },
            ));
        } else if area < -1e-9 {
            holes.push(ring);
        }
    }

    // Sort outer rings by ascending area so each hole attaches to its innermost enclosing outer ring.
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

    Geometry2D {
        polygons: outers.into_iter().map(|(_, p)| p).collect(),
    }
}
