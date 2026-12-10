use crate::extrude::triangulate_polygon_2d;
use crate::geom2d::offset_2d;
use crate::math::{Vec2, Vec3};
use crate::mesh::{analyze_mesh, heal_mesh, merge_many_meshes, weld_mesh, TriangleMesh};
use crate::primitives::{ring_signed_area, Geometry2D, Polygon2D};
use std::collections::BTreeMap;

/// Roof generation method matching OpenSCAD's `roof(method = ...)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RoofMethod {
    /// Constant-slope 45° straight skeleton (exact polygonal ridges).
    Straight,
    /// Constant-slope 45° Voronoi / medial-axis roof (identical to straight skeleton on convex shapes).
    Voronoi,
}

const POS_QUANT: f64 = 1e6;
const SNAP_EPS: f64 = 1e-5;
const MAX_WAVEFRONT_STEPS: usize = 512;

#[inline]
fn q2(p: Vec2) -> (i64, i64) {
    let qx = (p.0 * POS_QUANT).round();
    let qy = (p.1 * POS_QUANT).round();
    (qx as i64, qy as i64)
}

#[inline]
fn dist2(a: Vec2, b: Vec2) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// Extrude 2D geometry into a 3D watertight 45°-pitched roof solid (`roof()`).
///
/// Every boundary edge rises inward at 45° (`dz / d_in = 1.0`) from `z = 0` up to the
/// medial ridge or apex. Supports convex polygons, rectangles, circles, concave polygons
/// (L-shapes, T-shapes, crosses), and polygons with holes (annuli, hollow frames).
pub fn roof_extrude(geom: &Geometry2D, method: RoofMethod) -> TriangleMesh {
    if geom.is_empty() {
        return TriangleMesh::empty();
    }
    let _ = method; // Both "voronoi" and "straight" follow exact 45° inward slope.

    let mut parts = Vec::with_capacity(geom.polygons.len());
    for poly in &geom.polygons {
        let part = roof_single_polygon(poly);
        if !part.is_empty() {
            parts.push(part);
        }
    }
    merge_many_meshes(parts)
}

fn clean_ring_2d(pts: &[Vec2]) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = Vec::with_capacity(pts.len());
    for &p in pts {
        if !p.0.is_finite() || !p.1.is_finite() {
            continue;
        }
        if let Some(&last) = out.last() {
            if dist2(last, p) < 1e-8 {
                continue;
            }
        }
        out.push(p);
    }
    while out.len() >= 2 {
        let same = match (out.first(), out.last()) {
            (Some(&a), Some(&b)) => dist2(a, b) < 1e-8,
            _ => false,
        };
        if same {
            out.pop();
        } else {
            break;
        }
    }
    // Remove strictly collinear intermediate vertices (180° straight edges).
    let mut changed = true;
    while changed && out.len() >= 3 {
        changed = false;
        let n = out.len();
        let mut next = Vec::with_capacity(n);
        for i in 0..n {
            let (Some(&prev), Some(&curr), Some(&nxt)) =
                (out.get((i + n - 1) % n), out.get(i), out.get((i + 1) % n))
            else {
                continue;
            };
            let d0 = curr - prev;
            let d1 = nxt - curr;
            let l0 = d0.0.hypot(d0.1);
            let l1 = d1.0.hypot(d1.1);
            if l0 < 1e-9 || l1 < 1e-9 {
                changed = true;
                continue;
            }
            let cross = (d0.0 * d1.1 - d0.1 * d1.0) / (l0 * l1);
            let dot = (d0.0 * d1.0 + d0.1 * d1.1) / (l0 * l1);
            if cross.abs() < 1e-9 && dot > 0.0 {
                changed = true;
                continue;
            }
            next.push(curr);
        }
        out = next;
    }
    out
}

fn roof_single_polygon(poly: &Polygon2D) -> TriangleMesh {
    let mut outer = clean_ring_2d(&poly.outer);
    if outer.len() < 3 {
        return TriangleMesh::empty();
    }
    if ring_signed_area(&outer) < 0.0 {
        outer.reverse();
    }
    if ring_signed_area(&outer) <= 1e-10 {
        return TriangleMesh::empty();
    }

    let mut holes: Vec<Vec<Vec2>> = Vec::new();
    for h in &poly.holes {
        let mut hr = clean_ring_2d(h);
        if hr.len() < 3 {
            continue;
        }
        if ring_signed_area(&hr) > 0.0 {
            hr.reverse();
        }
        if ring_signed_area(&hr).abs() > 1e-10 {
            holes.push(hr);
        }
    }

    if let Some(mesh) = straight_skeleton_roof(&outer, &holes) {
        let metrics = analyze_mesh(&mesh);
        if metrics.is_watertight && metrics.is_outward_winding && metrics.volume > 1e-9 {
            return mesh;
        }
    }

    // Guaranteed-watertight stepped erosion fallback for degenerate / near-singular concave shapes.
    stepped_erosion_roof(&outer, &holes)
}

#[derive(Debug, Clone)]
struct LoopKinematics {
    pts: Vec<Vec2>,
    dirs: Vec<Vec2>,
    normals: Vec<Vec2>,
    lens: Vec<f64>,
    vels: Vec<Vec2>,
    is_reflex: Vec<bool>,
}

fn compute_loop_kinematics(pts: &[Vec2]) -> Option<LoopKinematics> {
    let n = pts.len();
    if n < 3 {
        return None;
    }
    let mut dirs = Vec::with_capacity(n);
    let mut normals = Vec::with_capacity(n);
    let mut lens = Vec::with_capacity(n);
    for i in 0..n {
        let a = *pts.get(i)?;
        let b = *pts.get((i + 1) % n)?;
        let d = b - a;
        let len = d.0.hypot(d.1);
        if len < 1e-10 {
            return None;
        }
        let dir = Vec2(d.0 / len, d.1 / len);
        // Interior is always to the left of directed edge (both CCW outer and CW holes).
        let normal = Vec2(-dir.1, dir.0);
        dirs.push(dir);
        normals.push(normal);
        lens.push(len);
    }

    let mut vels = Vec::with_capacity(n);
    let mut is_reflex = Vec::with_capacity(n);
    for i in 0..n {
        let prev = (i + n - 1) % n;
        let n_prev = *normals.get(prev)?;
        let n_curr = *normals.get(i)?;
        let d_prev = *dirs.get(prev)?;
        let d_curr = *dirs.get(i)?;
        let turn = d_prev.0 * d_curr.1 - d_prev.1 * d_curr.0;
        is_reflex.push(turn < -1e-9);

        let det = n_prev.0 * n_curr.1 - n_prev.1 * n_curr.0;
        let vel = if det.abs() > 1e-9 {
            Vec2((n_curr.1 - n_prev.1) / det, (n_prev.0 - n_curr.0) / det)
        } else {
            // Nearly collinear edges: move along average normal with unit projection.
            let avg = Vec2(n_prev.0 + n_curr.0, n_prev.1 + n_curr.1);
            let denom = avg.0 * n_curr.0 + avg.1 * n_curr.1;
            if denom.abs() > 1e-9 {
                Vec2(avg.0 / denom, avg.1 / denom)
            } else {
                n_curr
            }
        };
        if !vel.0.is_finite() || !vel.1.is_finite() || vel.0.hypot(vel.1) > 1e4 {
            return None;
        }
        vels.push(vel);
    }

    Some(LoopKinematics {
        pts: pts.to_vec(),
        dirs,
        normals,
        lens,
        vels,
        is_reflex,
    })
}

fn straight_skeleton_roof(outer: &[Vec2], holes: &[Vec<Vec2>]) -> Option<TriangleMesh> {
    // 1. Emit bottom cap at z = 0 (outward normal -Z).
    let mut base_pts: Vec<Vec2> = Vec::new();
    base_pts.extend_from_slice(outer);
    for h in holes {
        base_pts.extend_from_slice(h);
    }
    let cap_tris = triangulate_polygon_2d(outer, holes);
    if cap_tris.is_empty() {
        return None;
    }

    let mut vertices: Vec<Vec3> = Vec::new();
    let mut triangles: Vec<[usize; 3]> = Vec::new();

    let push_tri =
        |verts: &mut Vec<Vec3>, tris: &mut Vec<[usize; 3]>, a: Vec3, b: Vec3, c: Vec3| {
            if (b - a).cross(c - a).length_sq() > 1e-18 {
                let base = verts.len();
                verts.push(a);
                verts.push(b);
                verts.push(c);
                tris.push([base, base + 1, base + 2]);
            }
        };

    for &[ia, ib, ic] in &cap_tris {
        let (Some(&a), Some(&b), Some(&c)) = (base_pts.get(ia), base_pts.get(ib), base_pts.get(ic))
        else {
            continue;
        };
        // Flip winding so bottom cap faces -Z.
        push_tri(
            &mut vertices,
            &mut triangles,
            Vec3(a.0, a.1, 0.0),
            Vec3(c.0, c.1, 0.0),
            Vec3(b.0, b.1, 0.0),
        );
    }

    // 2. Active wavefront loops (CCW outer + CW holes).
    let mut active_loops: Vec<Vec<Vec2>> = Vec::with_capacity(1 + holes.len());
    active_loops.push(outer.to_vec());
    for h in holes {
        active_loops.push(h.clone());
    }

    let mut z = 0.0f64;

    for _step in 0..MAX_WAVEFRONT_STEPS {
        if active_loops.is_empty() {
            break;
        }

        let mut kins: Vec<LoopKinematics> = Vec::with_capacity(active_loops.len());
        for lp in &active_loops {
            let cleaned = clean_ring_2d(lp);
            if cleaned.len() < 3 {
                continue;
            }
            let kin = compute_loop_kinematics(&cleaned)?;
            kins.push(kin);
        }
        if kins.is_empty() {
            break;
        }

        // Find minimum positive event time across:
        // (a) Edge collapse events
        // (b) Split / inter-loop collision events
        let mut min_dt = f64::INFINITY;

        // (a) Edge collapse events
        for kin in &kins {
            let n = kin.pts.len();
            for i in 0..n {
                let next = (i + 1) % n;
                let dv = *kin.vels.get(next)? - *kin.vels.get(i)?;
                let dir = *kin.dirs.get(i)?;
                let len = *kin.lens.get(i)?;
                let rate = -(dv.0 * dir.0 + dv.1 * dir.1);
                if rate > 1e-11 {
                    let dt = len / rate;
                    if dt > 1e-11 && dt < min_dt {
                        min_dt = dt;
                    }
                }
            }
        }

        // (b) Split / collision events (reflex vertex in same loop OR any vertex against another loop)
        for (li, kin_i) in kins.iter().enumerate() {
            let ni = kin_i.pts.len();
            for vi in 0..ni {
                let p = *kin_i.pts.get(vi)?;
                let vel = *kin_i.vels.get(vi)?;
                let reflex = *kin_i.is_reflex.get(vi)?;

                for (lj, kin_j) in kins.iter().enumerate() {
                    if li == lj && !reflex {
                        continue;
                    }
                    let nj = kin_j.pts.len();
                    for ej in 0..nj {
                        let ej_next = (ej + 1) % nj;
                        if li == lj && (ej == vi || ej_next == vi) {
                            continue;
                        }
                        let a = *kin_j.pts.get(ej)?;
                        let b = *kin_j.pts.get(ej_next)?;
                        let n_e = *kin_j.normals.get(ej)?;
                        let d_e = *kin_j.dirs.get(ej)?;

                        let signed_d = (p.0 - a.0) * n_e.0 + (p.1 - a.1) * n_e.1;
                        if signed_d <= 1e-9 {
                            continue;
                        }
                        let closing_rate = 1.0 - (vel.0 * n_e.0 + vel.1 * n_e.1);
                        if closing_rate <= 1e-11 {
                            continue;
                        }
                        let dt = signed_d / closing_rate;
                        if dt <= 1e-11 || dt >= min_dt + 1e-9 {
                            continue;
                        }

                        // Verify intersection point lies on the moved edge [a', b'] at time dt.
                        let va = *kin_j.vels.get(ej)?;
                        let vb = *kin_j.vels.get(ej_next)?;
                        let a_new = Vec2(a.0 + va.0 * dt, a.1 + va.1 * dt);
                        let b_new = Vec2(b.0 + vb.0 * dt, b.1 + vb.1 * dt);
                        let p_new = Vec2(p.0 + vel.0 * dt, p.1 + vel.1 * dt);

                        let edge_len_new =
                            (b_new.0 - a_new.0) * d_e.0 + (b_new.1 - a_new.1) * d_e.1;
                        if edge_len_new < -1e-7 {
                            continue;
                        }
                        let proj = (p_new.0 - a_new.0) * d_e.0 + (p_new.1 - a_new.1) * d_e.1;
                        let tol = SNAP_EPS.max(edge_len_new.abs() * 1e-5);
                        if proj >= -tol && proj <= edge_len_new.max(0.0) + tol && dt < min_dt {
                            min_dt = dt;
                        }
                    }
                }
            }
        }

        if !min_dt.is_finite() || min_dt <= 1e-11 {
            return None;
        }

        let z_next = z + min_dt;

        // Compute moved vertices for all loops and cluster near-coincident points into exact reps.
        let mut raw_next: Vec<Vec<Vec2>> = Vec::with_capacity(kins.len());
        let mut all_moved: Vec<Vec2> = Vec::new();
        for kin in &kins {
            let mut moved = Vec::with_capacity(kin.pts.len());
            for (p, v) in kin.pts.iter().zip(kin.vels.iter()) {
                let mp = Vec2(p.0 + v.0 * min_dt, p.1 + v.1 * min_dt);
                moved.push(mp);
                all_moved.push(mp);
            }
            raw_next.push(moved);
        }

        // Deterministic spatial clustering so collapsed / colliding vertices share exact coordinates.
        let mut clusters: Vec<(Vec2, usize)> = Vec::new();
        for mp in &all_moved {
            let mut matched = false;
            for (center, cnt) in &mut clusters {
                if dist2(*center, *mp) <= SNAP_EPS {
                    let c_f = *cnt as f64;
                    center.0 = (center.0 * c_f + mp.0) / (c_f + 1.0);
                    center.1 = (center.1 * c_f + mp.1) / (c_f + 1.0);
                    *cnt += 1;
                    matched = true;
                    break;
                }
            }
            if !matched {
                clusters.push((*mp, 1));
            }
        }
        let cluster_pts: Vec<Vec2> = clusters.iter().map(|(c, _)| *c).collect();

        let snap_point = |p: Vec2| -> Vec2 {
            let mut best = p;
            let mut best_d = f64::INFINITY;
            for &c in &cluster_pts {
                let d = dist2(p, c);
                if d < best_d {
                    best_d = d;
                    best = c;
                }
            }
            if best_d <= SNAP_EPS * 2.0 {
                best
            } else {
                p
            }
        };

        let snapped_next: Vec<Vec<Vec2>> = raw_next
            .iter()
            .map(|lp| lp.iter().map(|&p| snap_point(p)).collect())
            .collect();

        // Collect all unique top vertices for splitting any edge that contains a split vertex.
        let mut unique_top_pts: Vec<Vec2> = Vec::new();
        for lp in &snapped_next {
            for &p in lp {
                if !unique_top_pts.iter().any(|&q| dist2(p, q) <= SNAP_EPS) {
                    unique_top_pts.push(p);
                }
            }
        }

        // Emit side faces (conformally split at any interior top vertex!) and collect top edges.
        let mut top_edges: Vec<(Vec2, Vec2)> = Vec::new();

        for (kin, next_lp) in kins.iter().zip(snapped_next.iter()) {
            let n = kin.pts.len();
            for i in 0..n {
                let next = (i + 1) % n;
                let a0_2d = *kin.pts.get(i)?;
                let b0_2d = *kin.pts.get(next)?;
                let a1_2d = *next_lp.get(i)?;
                let b1_2d = *next_lp.get(next)?;

                let a0 = Vec3(a0_2d.0, a0_2d.1, z);
                let b0 = Vec3(b0_2d.0, b0_2d.1, z);
                let a1 = Vec3(a1_2d.0, a1_2d.1, z_next);
                let b1 = Vec3(b1_2d.0, b1_2d.1, z_next);

                let top_len = dist2(a1_2d, b1_2d);
                if top_len <= SNAP_EPS {
                    // Collapsed edge: emit single triangle [a0, b0, m]
                    let m = Vec3(0.5 * (a1.0 + b1.0), 0.5 * (a1.1 + b1.1), z_next);
                    push_tri(&mut vertices, &mut triangles, a0, b0, m);
                    continue;
                }

                // Check if any top vertex lies strictly on the segment a1_2d -> b1_2d.
                let seg = b1_2d - a1_2d;
                let seg_len_sq = seg.0 * seg.0 + seg.1 * seg.1;
                let mut splits: Vec<(f64, Vec2)> = Vec::new();
                for &pt in &unique_top_pts {
                    if dist2(pt, a1_2d) <= SNAP_EPS || dist2(pt, b1_2d) <= SNAP_EPS {
                        continue;
                    }
                    let t = ((pt.0 - a1_2d.0) * seg.0 + (pt.1 - a1_2d.1) * seg.1) / seg_len_sq;
                    if t > 1e-6 && t < 1.0 - 1e-6 {
                        let proj = Vec2(a1_2d.0 + seg.0 * t, a1_2d.1 + seg.1 * t);
                        if dist2(pt, proj) <= SNAP_EPS * 2.0 {
                            splits.push((t, pt));
                        }
                    }
                }
                splits.sort_by(|x, y| x.0.total_cmp(&y.0));

                if splits.is_empty() {
                    push_tri(&mut vertices, &mut triangles, a0, b0, b1);
                    push_tri(&mut vertices, &mut triangles, a0, b1, a1);
                    top_edges.push((a1_2d, b1_2d));
                } else {
                    // Conformal fan from a0 & b0 across the split top chain: zero T-junctions!
                    let mut chain: Vec<Vec2> = Vec::with_capacity(splits.len() + 2);
                    chain.push(a1_2d);
                    for (_, pt) in splits {
                        chain.push(pt);
                    }
                    chain.push(b1_2d);

                    // Emit bottom triangle [a0, b0, chain_last_mid] and fan triangles to a0 / b0.
                    // Specifically: connect a0 to chain[0..k] and b0 to chain[k..end],
                    // with [a0, b0, chain[1]] bridging cleanly.
                    let first_mid = *chain.get(1)?;
                    let first_mid_3 = Vec3(first_mid.0, first_mid.1, z_next);
                    push_tri(&mut vertices, &mut triangles, a0, b0, first_mid_3);
                    push_tri(&mut vertices, &mut triangles, a0, first_mid_3, a1);
                    for k in 1..(chain.len().saturating_sub(1)) {
                        let p_k = *chain.get(k)?;
                        let p_n = *chain.get(k + 1)?;
                        push_tri(
                            &mut vertices,
                            &mut triangles,
                            b0,
                            Vec3(p_n.0, p_n.1, z_next),
                            Vec3(p_k.0, p_k.1, z_next),
                        );
                    }
                    for k in 0..(chain.len().saturating_sub(1)) {
                        top_edges.push((*chain.get(k)?, *chain.get(k + 1)?));
                    }
                }
            }
        }

        // Cancel exact opposite top directed edges (ridge lines & merged hole collisions!).
        type EdgeKey2D = ((i64, i64), (i64, i64));
        let mut edge_counts: BTreeMap<EdgeKey2D, (usize, Vec2, Vec2)> = BTreeMap::new();
        for (u, v) in top_edges {
            let ku = q2(u);
            let kv = q2(v);
            if ku == kv {
                continue;
            }
            if let Some(rev) = edge_counts.get_mut(&(kv, ku)) {
                if rev.0 > 1 {
                    rev.0 -= 1;
                } else {
                    edge_counts.remove(&(kv, ku));
                }
            } else {
                let entry = edge_counts.entry((ku, kv)).or_insert((0, u, v));
                entry.0 += 1;
            }
        }

        let mut remaining_edges: Vec<(Vec2, Vec2)> = Vec::new();
        for (_, (cnt, u, v)) in edge_counts {
            for _ in 0..cnt {
                remaining_edges.push((u, v));
            }
        }

        z = z_next;
        if remaining_edges.is_empty() {
            break;
        }

        // Extract simple closed loops from remaining directed edges (smallest CW turn from back).
        active_loops = extract_loops_from_edges(&remaining_edges)?;
    }

    let mesh = weld_mesh(&TriangleMesh {
        vertices,
        triangles,
        triangle_colors: Vec::new(),
    });
    Some(heal_mesh(mesh))
}

fn extract_loops_from_edges(edges: &[(Vec2, Vec2)]) -> Option<Vec<Vec<Vec2>>> {
    type OutEdge = (usize, Vec2, Vec2);
    let mut adj: BTreeMap<(i64, i64), Vec<OutEdge>> = BTreeMap::new();
    for (ei, &(u, v)) in edges.iter().enumerate() {
        adj.entry(q2(u)).or_default().push((ei, u, v));
    }

    let mut used = vec![false; edges.len()];
    let mut loops: Vec<Vec<Vec2>> = Vec::new();

    for start_idx in 0..edges.len() {
        if *used.get(start_idx)? {
            continue;
        }
        let (start_u, start_v) = *edges.get(start_idx)?;
        let start_key = q2(start_u);
        if let Some(slot) = used.get_mut(start_idx) {
            *slot = true;
        }

        let mut ring = vec![start_u];
        let mut prev = start_u;
        let mut curr = start_v;
        let mut guard = 0usize;

        while q2(curr) != start_key && guard <= edges.len() + 2 {
            guard += 1;
            ring.push(curr);
            let curr_key = q2(curr);
            let cands = adj.get(&curr_key)?;

            let back = prev - curr;
            let back_ang = back.1.atan2(back.0);
            let mut best: Option<(f64, usize, Vec2)> = None;

            for &(ei, _, nxt) in cands {
                if used.get(ei).copied().unwrap_or(true) {
                    continue;
                }
                let out = nxt - curr;
                let out_ang = out.1.atan2(out.0);
                // Smallest positive CW angle from backward vector keeps interior on the left.
                let mut cw = (back_ang - out_ang).rem_euclid(std::f64::consts::TAU);
                if cw < 1e-12 {
                    cw = std::f64::consts::TAU;
                }
                let better = match best {
                    None => true,
                    Some((best_cw, _, _)) => cw < best_cw,
                };
                if better {
                    best = Some((cw, ei, nxt));
                }
            }

            let (_, chosen_ei, chosen_nxt) = best?;
            if let Some(slot) = used.get_mut(chosen_ei) {
                *slot = true;
            }
            prev = curr;
            curr = chosen_nxt;
        }

        if q2(curr) != start_key {
            return None;
        }
        let cleaned = clean_ring_2d(&ring);
        if cleaned.len() >= 3 {
            loops.push(cleaned);
        }
    }

    Some(loops)
}

/// Stepped 45° erosion fallback when a degenerate polygon triggers singular wavefront events.
fn stepped_erosion_roof(outer: &[Vec2], holes: &[Vec<Vec2>]) -> TriangleMesh {
    let base_geom = Geometry2D {
        polygons: vec![Polygon2D {
            outer: outer.to_vec(),
            holes: holes.to_vec(),
        }],
    };
    let Some((min_x, min_y, max_x, max_y)) = base_geom.bbox() else {
        return TriangleMesh::empty();
    };
    let max_span = (max_x - min_x).min(max_y - min_y) * 0.5;
    if !max_span.is_finite() || max_span <= 1e-6 {
        return TriangleMesh::empty();
    }

    let steps = 16usize;
    let dz = max_span / (steps as f64);
    let mut slices: Vec<TriangleMesh> = Vec::new();
    for k in 0..steps {
        let z0 = (k as f64) * dz;
        let eroded = if k == 0 {
            base_geom.clone()
        } else {
            offset_2d(&base_geom, None, Some(-z0), false, 0.0, 12.0, 2.0)
        };
        if eroded.is_empty() {
            break;
        }
        let mut slab = crate::extrude::linear_extrude(&eroded, dz, false, 0.0, [1.0, 1.0], 1);
        if !slab.is_empty() {
            slab.transform(&crate::math::Mat4::translate(0.0, 0.0, z0));
            slices.push(slab);
        }
    }
    crate::csg::csg_union_many(slices)
}
