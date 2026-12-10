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

fn clean_ring(ring: &[Vec2]) -> Vec<Vec2> {
    let mut pts: Vec<Vec2> = Vec::with_capacity(ring.len());
    for &p in ring {
        if !p.is_finite() {
            continue;
        }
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
    pts
}

fn segments_properly_intersect_2d(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let max_ax = a.0.max(b.0);
    let min_ax = a.0.min(b.0);
    let max_cx = c.0.max(d.0);
    let min_cx = c.0.min(d.0);
    if max_ax < min_cx - 1e-9 || max_cx < min_ax - 1e-9 {
        return false;
    }
    let max_ay = a.1.max(b.1);
    let min_ay = a.1.min(b.1);
    let max_cy = c.1.max(d.1);
    let min_cy = c.1.min(d.1);
    if max_ay < min_cy - 1e-9 || max_cy < min_ay - 1e-9 {
        return false;
    }
    let o1 = orient2d(a, b, c);
    let o2 = orient2d(a, b, d);
    let o3 = orient2d(c, d, a);
    let o4 = orient2d(c, d, b);
    const EPS: f64 = 1e-9;
    ((o1 > EPS && o2 < -EPS) || (o1 < -EPS && o2 > EPS))
        && ((o3 > EPS && o4 < -EPS) || (o3 < -EPS && o4 > EPS))
}

fn is_ring_simple(ring: &[Vec2]) -> bool {
    let n = ring.len();
    if n < 3 {
        return false;
    }
    for i in 0..n {
        let (Some(&a0), Some(&a1)) = (ring.get(i), ring.get((i + 1) % n)) else {
            return false;
        };
        for j in (i + 2)..n {
            if i == 0 && j + 1 == n {
                continue;
            }
            let (Some(&b0), Some(&b1)) = (ring.get(j), ring.get((j + 1) % n)) else {
                return false;
            };
            if segments_properly_intersect_2d(a0, a1, b0, b1) {
                return false;
            }
        }
    }
    true
}

fn is_ring_convex_ccw(ring: &[Vec2]) -> bool {
    let n = ring.len();
    if n < 3 {
        return false;
    }
    for i in 0..n {
        let (Some(&a), Some(&b), Some(&c)) =
            (ring.get(i), ring.get((i + 1) % n), ring.get((i + 2) % n))
        else {
            return false;
        };
        if orient2d(a, b, c) < -1e-9 {
            return false;
        }
    }
    true
}

/// Offset a 2D geometry outward (positive) or inward (negative).
///
/// Matches OpenSCAD `offset(r = ...)` (rounded corners) and `offset(delta = ..., chamfer = ...)`,
/// handling both positive outward expansion and negative inward inset cleanly without
/// self-intersection inversion (including edge collapse, pinch-off splitting, and holes).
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

    if !dist.is_finite() || dist.abs() < 1e-12 || geom.is_empty() {
        return geom.clone();
    }

    // Normalize overlapping input polygons first so offset acts on the true 2D union.
    let normalized = union_2d_if_overlapping(geom);
    if normalized.is_empty() {
        return Geometry2D::empty();
    }

    let arc_segs_full = fragments_for_radius(dist.abs(), fn_val, fa, fs);

    // Fast exact path for a single convex hole-free polygon with positive offset.
    if dist > 0.0 && normalized.polygons.len() == 1 {
        if let Some(poly) = normalized.polygons.first() {
            if poly.holes.is_empty() {
                let mut outer = clean_ring(&poly.outer);
                if ring_signed_area(&outer) < 0.0 {
                    outer.reverse();
                }
                if is_ring_convex_ccw(&outer) {
                    if let Some(new_outer) = offset_ring_direct(
                        &outer,
                        dist,
                        round_corners,
                        use_chamfer,
                        arc_segs_full,
                        true,
                    ) {
                        if is_ring_simple(&new_outer) {
                            return Geometry2D {
                                polygons: vec![Polygon2D {
                                    outer: new_outer,
                                    holes: Vec::new(),
                                }],
                            };
                        }
                    }
                }
            }
        }
    }

    if dist > 0.0 {
        offset_positive_exact(&normalized, dist, round_corners, use_chamfer, arc_segs_full)
    } else {
        offset_negative_exact(
            &normalized,
            -dist,
            round_corners,
            use_chamfer,
            arc_segs_full,
        )
    }
}

/// Exact positive outward offset (`P ⊕ B(dist)`) via planar arrangement union of original
/// geometry + edge offset strips + convex corner caps.
fn offset_positive_exact(
    geom: &Geometry2D,
    dist: f64,
    round_corners: bool,
    chamfer: bool,
    arc_segs_full: usize,
) -> Geometry2D {
    let mut pieces: Vec<Polygon2D> = Vec::new();
    let pad = (dist * 1e-3).clamp(1e-4, 1e-2);

    for poly in &geom.polygons {
        pieces.push(poly.clone());

        let mut outer = clean_ring(&poly.outer);
        if outer.len() >= 3 {
            if ring_signed_area(&outer) < 0.0 {
                outer.reverse();
            }
            add_positive_ring_sweeps(
                &outer,
                dist,
                pad,
                round_corners,
                chamfer,
                arc_segs_full,
                &mut pieces,
            );
        }

        for h in &poly.holes {
            let mut hr = clean_ring(h);
            if hr.len() >= 3 {
                if ring_signed_area(&hr) > 0.0 {
                    hr.reverse();
                }
                add_positive_ring_sweeps(
                    &hr,
                    dist,
                    pad,
                    round_corners,
                    chamfer,
                    arc_segs_full,
                    &mut pieces,
                );
            }
        }
    }

    union_2d_polygons(&Geometry2D { polygons: pieces })
}

fn add_positive_ring_sweeps(
    ring: &[Vec2],
    dist: f64,
    pad: f64,
    round_corners: bool,
    chamfer: bool,
    arc_segs_full: usize,
    out_pieces: &mut Vec<Polygon2D>,
) {
    let n = ring.len();
    if n < 3 {
        return;
    }
    let mut dirs = Vec::with_capacity(n);
    let mut normals = Vec::with_capacity(n);
    for i in 0..n {
        let (Some(&a), Some(&b)) = (ring.get(i), ring.get((i + 1) % n)) else {
            return;
        };
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = dx.hypot(dy);
        if len < 1e-12 {
            return;
        }
        let ux = dx / len;
        let uy = dy / len;
        dirs.push(Vec2(ux, uy));
        // Right-hand normal: outward for CCW outer ring, into-hole for CW hole ring.
        normals.push(Vec2(uy, -ux));
    }

    // Edge rectangles extruded outward by `dist` (slightly overlapping interior by `pad` to avoid
    // numerical cracks along the original ring edges).
    for i in 0..n {
        let (Some(&a), Some(&b), Some(&nrm)) = (ring.get(i), ring.get((i + 1) % n), normals.get(i))
        else {
            continue;
        };
        let rect = vec![
            Vec2(a.0 - nrm.0 * pad, a.1 - nrm.1 * pad),
            Vec2(a.0 + nrm.0 * dist, a.1 + nrm.1 * dist),
            Vec2(b.0 + nrm.0 * dist, b.1 + nrm.1 * dist),
            Vec2(b.0 - nrm.0 * pad, b.1 - nrm.1 * pad),
        ];
        if ring_signed_area(&rect) > 1e-12 {
            out_pieces.push(Polygon2D {
                outer: rect,
                holes: Vec::new(),
            });
        }
    }

    // Convex corner caps (where turning left: `d_prev x d_curr > 0`).
    for i in 0..n {
        let prev = (i + n - 1) % n;
        let (Some(&v), Some(&d_prev), Some(&d_curr), Some(&n_prev), Some(&n_curr)) = (
            ring.get(i),
            dirs.get(prev),
            dirs.get(i),
            normals.get(prev),
            normals.get(i),
        ) else {
            continue;
        };

        let turn = d_prev.0 * d_curr.1 - d_prev.1 * d_curr.0;
        if turn <= 1e-9 {
            continue;
        }

        let p_prev_end = Vec2(v.0 + n_prev.0 * dist, v.1 + n_prev.1 * dist);
        let p_curr_start = Vec2(v.0 + n_curr.0 * dist, v.1 + n_curr.1 * dist);

        let mut cap: Vec<Vec2> = Vec::new();
        push_2d_dedup(&mut cap, v);

        if round_corners {
            let a0 = (p_prev_end.1 - v.1).atan2(p_prev_end.0 - v.0);
            let a1 = (p_curr_start.1 - v.1).atan2(p_curr_start.0 - v.0);
            let mut delta_a = a1 - a0;
            while delta_a <= 0.0 {
                delta_a += 2.0 * PI;
            }
            let steps = (((arc_segs_full as f64) * delta_a / (2.0 * PI)) - 1e-9)
                .ceil()
                .max(1.0) as usize;
            for s in 0..=steps {
                let ang = a0 + delta_a * (s as f64) / (steps as f64);
                let (sa, ca) = ang.sin_cos();
                push_2d_dedup(&mut cap, Vec2(v.0 + dist * ca, v.1 + dist * sa));
            }
        } else if chamfer {
            let bx = n_prev.0 + n_curr.0;
            let by = n_prev.1 + n_curr.1;
            let blen = bx.hypot(by);
            let b = if blen > 1e-9 {
                Vec2(bx / blen, by / blen)
            } else {
                d_prev
            };
            let cut_pt = Vec2(v.0 + b.0 * dist, v.1 + b.1 * dist);
            let cut_dir = Vec2(-b.1, b.0);
            let c1 =
                line_intersection_2d(p_prev_end, d_prev, cut_pt, cut_dir).unwrap_or(p_prev_end);
            let c2 =
                line_intersection_2d(p_curr_start, d_curr, cut_pt, cut_dir).unwrap_or(p_curr_start);
            push_2d_dedup(&mut cap, p_prev_end);
            push_2d_dedup(&mut cap, c1);
            push_2d_dedup(&mut cap, c2);
            push_2d_dedup(&mut cap, p_curr_start);
        } else {
            push_2d_dedup(&mut cap, p_prev_end);
            if let Some(miter) = line_intersection_2d(p_prev_end, d_prev, p_curr_start, d_curr) {
                let miter_dist = (miter.0 - v.0).hypot(miter.1 - v.1);
                if miter_dist.is_finite() && miter_dist <= dist * 1e4 {
                    push_2d_dedup(&mut cap, miter);
                }
            }
            push_2d_dedup(&mut cap, p_curr_start);
        }

        let cap = clean_ring(&cap);
        if cap.len() >= 3 && ring_signed_area(&cap) > 1e-12 {
            out_pieces.push(Polygon2D {
                outer: cap,
                holes: Vec::new(),
            });
        }
    }
}

/// Exact negative inward offset (`P ⊖ B(d) = P \ (∂P ⊕_in B(d))`) via Minkowski erosion duality.
///
/// Automatically handles edge collapse, rounded-corner shrinking, narrow-bridge splitting,
/// concave corner rounding/chamfering, and hole expansion/breakthrough with zero self-intersection.
fn offset_negative_exact(
    geom: &Geometry2D,
    d: f64,
    round_corners: bool,
    chamfer: bool,
    arc_segs_full: usize,
) -> Geometry2D {
    let mut erosion_pieces: Vec<Polygon2D> = Vec::new();
    let pad = (d * 1e-3).clamp(1e-4, 1e-2);

    for poly in &geom.polygons {
        let mut outer = clean_ring(&poly.outer);
        if outer.len() >= 3 {
            if ring_signed_area(&outer) < 0.0 {
                outer.reverse();
            }
            add_negative_ring_erosions(
                &outer,
                d,
                pad,
                round_corners,
                chamfer,
                arc_segs_full,
                &mut erosion_pieces,
            );
        }

        for h in &poly.holes {
            let mut hr = clean_ring(h);
            if hr.len() >= 3 {
                if ring_signed_area(&hr) > 0.0 {
                    hr.reverse();
                }
                add_negative_ring_erosions(
                    &hr,
                    d,
                    pad,
                    round_corners,
                    chamfer,
                    arc_segs_full,
                    &mut erosion_pieces,
                );
            }
        }
    }

    if erosion_pieces.is_empty() {
        return Geometry2D::empty();
    }

    let erosion_geom = Geometry2D {
        polygons: erosion_pieces,
    };
    difference_2d_polygons(geom, &[erosion_geom])
}

fn add_negative_ring_erosions(
    ring: &[Vec2],
    d: f64,
    pad: f64,
    round_corners: bool,
    chamfer: bool,
    arc_segs_full: usize,
    out_pieces: &mut Vec<Polygon2D>,
) {
    let n = ring.len();
    if n < 3 {
        return;
    }
    let mut dirs = Vec::with_capacity(n);
    let mut normals = Vec::with_capacity(n);
    for i in 0..n {
        let (Some(&a), Some(&b)) = (ring.get(i), ring.get((i + 1) % n)) else {
            return;
        };
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = dx.hypot(dy);
        if len < 1e-12 {
            return;
        }
        let ux = dx / len;
        let uy = dy / len;
        dirs.push(Vec2(ux, uy));
        // Outward normal (exterior side). Inward erosion goes along `-nrm`.
        normals.push(Vec2(uy, -ux));
    }

    // Inward erosion strip for every edge: extends `d` into the solid (`-nrm * d`)
    // and slightly (`+nrm * pad`) into the exterior to eliminate collinear boundary slivers.
    for i in 0..n {
        let (Some(&a), Some(&b), Some(&nrm)) = (ring.get(i), ring.get((i + 1) % n), normals.get(i))
        else {
            continue;
        };
        let strip = vec![
            Vec2(a.0 + nrm.0 * pad, a.1 + nrm.1 * pad),
            Vec2(b.0 + nrm.0 * pad, b.1 + nrm.1 * pad),
            Vec2(b.0 - nrm.0 * d, b.1 - nrm.1 * d),
            Vec2(a.0 - nrm.0 * d, a.1 - nrm.1 * d),
        ];
        if ring_signed_area(&strip) > 1e-12 {
            out_pieces.push(Polygon2D {
                outer: strip,
                holes: Vec::new(),
            });
        }
    }

    // Concave corner caps (where exterior intrudes into solid: `d_prev x d_curr < 0`).
    // Covers reflex vertices of outer rings AND convex vertices of CW hole rings.
    for i in 0..n {
        let prev = (i + n - 1) % n;
        let (Some(&v), Some(&d_prev), Some(&d_curr), Some(&n_prev), Some(&n_curr)) = (
            ring.get(i),
            dirs.get(prev),
            dirs.get(i),
            normals.get(prev),
            normals.get(i),
        ) else {
            continue;
        };

        let turn = d_prev.0 * d_curr.1 - d_prev.1 * d_curr.0;
        if turn >= -1e-9 {
            continue;
        }

        let p_prev_in = Vec2(v.0 - n_prev.0 * d, v.1 - n_prev.1 * d);
        let p_curr_in = Vec2(v.0 - n_curr.0 * d, v.1 - n_curr.1 * d);

        let mut cap: Vec<Vec2> = Vec::new();
        push_2d_dedup(&mut cap, v);

        if round_corners {
            // Sweep CCW from p_curr_in to p_prev_in inside the solid around vertex `v`.
            let a0 = (p_curr_in.1 - v.1).atan2(p_curr_in.0 - v.0);
            let a1 = (p_prev_in.1 - v.1).atan2(p_prev_in.0 - v.0);
            let mut delta_a = a1 - a0;
            while delta_a <= 0.0 {
                delta_a += 2.0 * PI;
            }
            let steps = (((arc_segs_full as f64) * delta_a / (2.0 * PI)) - 1e-9)
                .ceil()
                .max(1.0) as usize;
            for s in 0..=steps {
                let ang = a0 + delta_a * (s as f64) / (steps as f64);
                let (sa, ca) = ang.sin_cos();
                push_2d_dedup(&mut cap, Vec2(v.0 + d * ca, v.1 + d * sa));
            }
        } else if chamfer {
            let bx = -n_prev.0 - n_curr.0;
            let by = -n_prev.1 - n_curr.1;
            let blen = bx.hypot(by);
            let b_in = if blen > 1e-9 {
                Vec2(bx / blen, by / blen)
            } else {
                Vec2(-d_prev.0, -d_prev.1)
            };
            let cut_pt = Vec2(v.0 + b_in.0 * d, v.1 + b_in.1 * d);
            let cut_dir = Vec2(-b_in.1, b_in.0);
            let c_curr =
                line_intersection_2d(p_curr_in, d_curr, cut_pt, cut_dir).unwrap_or(p_curr_in);
            let c_prev =
                line_intersection_2d(p_prev_in, d_prev, cut_pt, cut_dir).unwrap_or(p_prev_in);
            push_2d_dedup(&mut cap, p_curr_in);
            push_2d_dedup(&mut cap, c_curr);
            push_2d_dedup(&mut cap, c_prev);
            push_2d_dedup(&mut cap, p_prev_in);
        } else {
            push_2d_dedup(&mut cap, p_curr_in);
            if let Some(miter) = line_intersection_2d(p_prev_in, d_prev, p_curr_in, d_curr) {
                let miter_dist = (miter.0 - v.0).hypot(miter.1 - v.1);
                if miter_dist.is_finite() && miter_dist <= d * 1e4 {
                    push_2d_dedup(&mut cap, miter);
                }
            }
            push_2d_dedup(&mut cap, p_prev_in);
        }

        let cap = clean_ring(&cap);
        if cap.len() >= 3 && ring_signed_area(&cap) > 1e-12 {
            out_pieces.push(Polygon2D {
                outer: cap,
                holes: Vec::new(),
            });
        }
    }
}

fn offset_ring_direct(
    ring: &[Vec2],
    dist: f64,
    round_corners: bool,
    chamfer: bool,
    arc_segs_full: usize,
    expect_positive_area: bool,
) -> Option<Vec<Vec2>> {
    let pts = clean_ring(ring);
    let n = pts.len();
    if n < 3 {
        return None;
    }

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

        let turn = d_prev.0 * d_curr.1 - d_prev.1 * d_curr.0;
        let is_outer_corner = (dist > 0.0 && turn > 1e-9) || (dist < 0.0 && turn < -1e-9);

        if is_outer_corner {
            if round_corners {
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
                let steps = (((arc_segs_full as f64) * delta_a.abs() / (2.0 * PI)) - 1e-9)
                    .ceil()
                    .max(1.0) as usize;
                let rad = dist.abs();
                for s in 0..=steps {
                    let ang = a0 + delta_a * (s as f64) / (steps as f64);
                    let (sa, ca) = ang.sin_cos();
                    push_2d_dedup(&mut out, Vec2(v.0 + rad * ca, v.1 + rad * sa));
                }
            } else if chamfer {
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
            } else if let Some(miter) =
                line_intersection_2d(p_prev_end, d_prev, p_curr_start, d_curr)
            {
                let miter_dist = (miter.0 - v.0).hypot(miter.1 - v.1);
                if miter_dist.is_finite() && miter_dist <= dist.abs() * 1e4 {
                    push_2d_dedup(&mut out, miter);
                } else {
                    push_2d_dedup(&mut out, p_prev_end);
                    push_2d_dedup(&mut out, p_curr_start);
                }
            } else {
                push_2d_dedup(&mut out, p_prev_end);
                push_2d_dedup(&mut out, p_curr_start);
            }
        } else if let Some(miter) = line_intersection_2d(p_prev_end, d_prev, p_curr_start, d_curr) {
            push_2d_dedup(&mut out, miter);
        } else {
            push_2d_dedup(&mut out, p_curr_start);
        }
    }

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
/// - `cut = true`: exact cross-section slice of the solid at the `z = 0` plane (including
///   coplanar faces resting on `z = 0` from either above or below, matching OpenSCAD/CGAL).
/// - `cut = false`: exact orthographic shadow/silhouette projection onto the XY plane.
pub fn project_mesh_to_2d(mesh: &TriangleMesh, cut: bool) -> Geometry2D {
    if mesh.is_empty() {
        return Geometry2D::empty();
    }
    if cut {
        let has_coplanar_z0 = mesh.triangles.iter().any(|&[i0, i1, i2]| {
            if let (Some(&a), Some(&b), Some(&c)) = (
                mesh.vertices.get(i0),
                mesh.vertices.get(i1),
                mesh.vertices.get(i2),
            ) {
                a.2.abs() < 1e-6 && b.2.abs() < 1e-6 && c.2.abs() < 1e-6
            } else {
                false
            }
        });
        if has_coplanar_z0 {
            let pos = slice_mesh_at_z(mesh, 1e-7);
            let neg = slice_mesh_at_z(mesh, -1e-7);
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
                let pos = slice_mesh_at_z(mesh, 1e-7);
                if !pos.is_empty() {
                    pos
                } else {
                    slice_mesh_at_z(mesh, -1e-7)
                }
            }
        }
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

        let vert_ids = [i0, i1, i2];
        let verts = [a, b, c];
        let dists = [da, db, dc];

        let mut pt_ab_to_bl: Option<Vec2> = None;
        let mut pt_bl_to_ab: Option<Vec2> = None;

        for e in 0..3 {
            let next = (e + 1) % 3;
            let u_up = above[e];
            let v_up = above[next];
            if u_up == v_up {
                continue;
            }
            let (p_start, d_start, p_end, d_end) = if vert_ids[e] <= vert_ids[next] {
                (verts[e], dists[e], verts[next], dists[next])
            } else {
                (verts[next], dists[next], verts[e], dists[e])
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
                segments.push((p0, p1));
            }
        }
    }

    if segments.is_empty() {
        return Geometry2D::empty();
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

/// Orthographic silhouette projection onto XY (`projection(cut=false)`).
fn silhouette_project_xy(mesh: &TriangleMesh) -> Geometry2D {
    let mut up_tris: Vec<PreparedTri2D> = Vec::new();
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

    if up_tris.is_empty() {
        return Geometry2D::empty();
    }

    let raw_segs: Vec<(Vec2, Vec2)> = directed_edges
        .into_values()
        .filter(|(_, _, cnt)| *cnt > 0)
        .map(|(u, v, _)| (u, v))
        .collect();

    extract_boolean_boundary(&raw_segs, |p| point_in_any_tri(p, &up_tris))
}

struct PreparedPoly2D<'a> {
    poly: &'a Polygon2D,
    bbox: (f64, f64, f64, f64),
}

impl<'a> PreparedPoly2D<'a> {
    fn from_poly(poly: &'a Polygon2D) -> Option<Self> {
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for &p in &poly.outer {
            min_x = min_x.min(p.0);
            min_y = min_y.min(p.1);
            max_x = max_x.max(p.0);
            max_y = max_y.max(p.1);
        }
        if !min_x.is_finite() || poly.outer.len() < 3 {
            return None;
        }
        Some(Self {
            poly,
            bbox: (min_x, min_y, max_x, max_y),
        })
    }

    #[inline]
    fn contains(&self, p: Vec2) -> bool {
        if p.0 < self.bbox.0 - 1e-9
            || p.0 > self.bbox.2 + 1e-9
            || p.1 < self.bbox.1 - 1e-9
            || p.1 > self.bbox.3 + 1e-9
        {
            return false;
        }
        if !point_in_ring(p, &self.poly.outer) {
            return false;
        }
        for h in &self.poly.holes {
            if point_in_ring(p, h) {
                return false;
            }
        }
        true
    }
}

fn prepare_geometry_2d(geom: &Geometry2D) -> Vec<PreparedPoly2D<'_>> {
    geom.polygons
        .iter()
        .filter_map(PreparedPoly2D::from_poly)
        .collect()
}

#[inline]
fn point_in_prepared_geom(p: Vec2, polys: &[PreparedPoly2D<'_>]) -> bool {
    polys.iter().any(|poly| poly.contains(p))
}

fn collect_geometry_segments(geom: &Geometry2D, segs: &mut Vec<(Vec2, Vec2)>) {
    for poly in &geom.polygons {
        for i in 0..poly.outer.len() {
            if let (Some(&a), Some(&b)) = (
                poly.outer.get(i),
                poly.outer.get((i + 1) % poly.outer.len()),
            ) {
                if (b.0 - a.0).hypot(b.1 - a.1) > 1e-10 {
                    segs.push((a, b));
                }
            }
        }
        for h in &poly.holes {
            for i in 0..h.len() {
                if let (Some(&a), Some(&b)) = (h.get(i), h.get((i + 1) % h.len())) {
                    if (b.0 - a.0).hypot(b.1 - a.1) > 1e-10 {
                        segs.push((a, b));
                    }
                }
            }
        }
    }
}

fn bboxes_overlap_2d(a: (f64, f64, f64, f64), b: (f64, f64, f64, f64)) -> bool {
    !(a.2 < b.0 - 1e-7 || b.2 < a.0 - 1e-7 || a.3 < b.1 - 1e-7 || b.3 < a.1 - 1e-7)
}

/// Union 2D polygons only if multiple polygons have overlapping AABBs (fast path for disjoint shapes).
pub fn union_2d_if_overlapping(geom: &Geometry2D) -> Geometry2D {
    if geom.polygons.len() <= 1 {
        return geom.clone();
    }
    let preps = prepare_geometry_2d(geom);
    let mut any_overlap = false;
    'outer: for i in 0..preps.len() {
        for j in (i + 1)..preps.len() {
            if let (Some(a), Some(b)) = (preps.get(i), preps.get(j)) {
                if bboxes_overlap_2d(a.bbox, b.bbox) {
                    any_overlap = true;
                    break 'outer;
                }
            }
        }
    }
    if any_overlap {
        union_2d_polygons(geom)
    } else {
        geom.clone()
    }
}

/// Compute the exact 2D boolean union of arbitrary polygons (splitting intersecting boundaries).
pub fn union_2d_polygons(geom: &Geometry2D) -> Geometry2D {
    if geom.polygons.len() <= 1 {
        return geom.clone();
    }
    let preps = prepare_geometry_2d(geom);
    if preps.is_empty() {
        return Geometry2D::empty();
    }
    let mut segs: Vec<(Vec2, Vec2)> = Vec::new();
    collect_geometry_segments(geom, &mut segs);
    extract_boolean_boundary(&segs, |p| point_in_prepared_geom(p, &preps))
}

/// Compute the exact 2D boolean difference `base \ (cutouts[0] ∪ cutouts[1] ∪ ...)`.
pub fn difference_2d_polygons(base: &Geometry2D, cutouts: &[Geometry2D]) -> Geometry2D {
    if base.is_empty() {
        return Geometry2D::empty();
    }
    let base_clean = union_2d_if_overlapping(base);
    let base_preps = prepare_geometry_2d(&base_clean);
    if base_preps.is_empty() {
        return Geometry2D::empty();
    }

    let mut base_bbox = (
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    );
    for p in &base_preps {
        base_bbox.0 = base_bbox.0.min(p.bbox.0);
        base_bbox.1 = base_bbox.1.min(p.bbox.1);
        base_bbox.2 = base_bbox.2.max(p.bbox.2);
        base_bbox.3 = base_bbox.3.max(p.bbox.3);
    }

    let mut active_cut_polys: Vec<PreparedPoly2D<'_>> = Vec::new();
    let mut segs: Vec<(Vec2, Vec2)> = Vec::new();
    collect_geometry_segments(&base_clean, &mut segs);

    for cut in cutouts {
        for poly in &cut.polygons {
            if let Some(prep) = PreparedPoly2D::from_poly(poly) {
                if bboxes_overlap_2d(base_bbox, prep.bbox) {
                    active_cut_polys.push(prep);
                    for i in 0..poly.outer.len() {
                        if let (Some(&a), Some(&b)) = (
                            poly.outer.get(i),
                            poly.outer.get((i + 1) % poly.outer.len()),
                        ) {
                            if (b.0 - a.0).hypot(b.1 - a.1) > 1e-10 {
                                segs.push((a, b));
                            }
                        }
                    }
                    for h in &poly.holes {
                        for i in 0..h.len() {
                            if let (Some(&a), Some(&b)) = (h.get(i), h.get((i + 1) % h.len())) {
                                if (b.0 - a.0).hypot(b.1 - a.1) > 1e-10 {
                                    segs.push((a, b));
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    if active_cut_polys.is_empty() {
        return base_clean;
    }

    extract_boolean_boundary(&segs, |p| {
        point_in_prepared_geom(p, &base_preps) && !point_in_prepared_geom(p, &active_cut_polys)
    })
}

/// Compute the exact 2D boolean intersection `shapes[0] ∩ shapes[1] ∩ ...`.
pub fn intersection_2d_polygons(shapes: &[Geometry2D]) -> Geometry2D {
    if shapes.is_empty() {
        return Geometry2D::empty();
    }
    if shapes.len() == 1 {
        return shapes
            .first()
            .map(union_2d_if_overlapping)
            .unwrap_or_else(Geometry2D::empty);
    }
    let cleaned: Vec<Geometry2D> = shapes.iter().map(union_2d_if_overlapping).collect();
    if cleaned.iter().any(Geometry2D::is_empty) {
        return Geometry2D::empty();
    }
    let prepared: Vec<Vec<PreparedPoly2D<'_>>> = cleaned.iter().map(prepare_geometry_2d).collect();
    if prepared.iter().any(Vec::is_empty) {
        return Geometry2D::empty();
    }

    let mut segs: Vec<(Vec2, Vec2)> = Vec::new();
    for g in &cleaned {
        collect_geometry_segments(g, &mut segs);
    }

    extract_boolean_boundary(&segs, |p| {
        prepared.iter().all(|g| point_in_prepared_geom(p, g))
    })
}

/// Split candidate boundary segments at all pairwise intersections and keep edges separating
/// inside from outside under `in_result` (oriented with interior strictly on the left).
fn extract_boolean_boundary<F>(raw_segs: &[(Vec2, Vec2)], in_result: F) -> Geometry2D
where
    F: Fn(Vec2) -> bool,
{
    let m = raw_segs.len();
    if m == 0 {
        return Geometry2D::empty();
    }

    // Precompute segment AABBs for O(1) pairwise rejection.
    let seg_bboxes: Vec<(f64, f64, f64, f64)> = raw_segs
        .iter()
        .map(|&(a, b)| (a.0.min(b.0), a.1.min(b.1), a.0.max(b.0), a.1.max(b.1)))
        .collect();

    // 1. Collect split parameters t in [0, 1] for each segment from all pairwise intersections.
    let mut split_ts: Vec<Vec<f64>> = vec![vec![0.0, 1.0]; m];

    for i in 0..m {
        let (Some(&(a0, a1)), Some(&ba)) = (raw_segs.get(i), seg_bboxes.get(i)) else {
            continue;
        };
        let da = Vec2(a1.0 - a0.0, a1.1 - a0.1);
        let len_a_sq = da.0 * da.0 + da.1 * da.1;
        if len_a_sq < 1e-18 {
            continue;
        }

        for j in (i + 1)..m {
            let Some(&bb) = seg_bboxes.get(j) else {
                continue;
            };
            if ba.2 < bb.0 - 1e-7 || bb.2 < ba.0 - 1e-7 || ba.3 < bb.1 - 1e-7 || bb.3 < ba.1 - 1e-7
            {
                continue;
            }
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

    // 2. Keep only sub-segments separating interior from exterior (oriented with interior on left).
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
            let probe_dist = (len * 0.01).clamp(1e-7, 1e-4);
            let right_normal = Vec2(dy / len, -dx / len);
            let probe_right = Vec2(
                mid.0 + right_normal.0 * probe_dist,
                mid.1 + right_normal.1 * probe_dist,
            );
            let probe_left = Vec2(
                mid.0 - right_normal.0 * probe_dist,
                mid.1 - right_normal.1 * probe_dist,
            );

            let right_inside = in_result(probe_right);
            let left_inside = in_result(probe_left);

            if left_inside && !right_inside {
                let k0 = quantize_vec2(p0);
                let k1 = quantize_vec2(p1);
                if k0 != k1 {
                    kept_map.entry((k0, k1)).or_insert((p0, p1));
                }
            } else if !left_inside && right_inside {
                let k0 = quantize_vec2(p0);
                let k1 = quantize_vec2(p1);
                if k0 != k1 {
                    kept_map.entry((k1, k0)).or_insert((p1, p0));
                }
            }
        }
    }

    let kept_segs: Vec<(Vec2, Vec2)> = kept_map.into_values().collect();
    let rings = stitch_directed_segments(&kept_segs);
    classify_rings_to_geometry(rings)
}

fn point_in_any_tri(p: Vec2, tris: &[PreparedTri2D]) -> bool {
    for tri in tris {
        if p.0 < tri.min_x - 1e-9
            || p.0 > tri.max_x + 1e-9
            || p.1 < tri.min_y - 1e-9
            || p.1 > tri.max_y + 1e-9
        {
            continue;
        }
        if orient2d(tri.a, tri.b, p) >= tri.ab_tol
            && orient2d(tri.b, tri.c, p) >= tri.bc_tol
            && orient2d(tri.c, tri.a, p) >= tri.ca_tol
        {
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
        if (a.1 > p.1) != (b.1 > p.1) {
            let x_int = a.0 + (p.1 - a.1) * (b.0 - a.0) / (b.1 - a.1);
            if p.0 < x_int {
                inside = !inside;
            }
        }
    }
    inside
}

/// Find a sample point strictly inside a CW hole ring (robust even if a hole vertex touches outer).
fn sample_point_inside_hole(hole: &[Vec2]) -> Option<Vec2> {
    let n = hole.len();
    if n < 3 {
        return None;
    }
    // Try nudging midpoint of first valid edge slightly to the right (inside the CW hole).
    for i in 0..n {
        let (Some(&a), Some(&b)) = (hole.get(i), hole.get((i + 1) % n)) else {
            continue;
        };
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = dx.hypot(dy);
        if len < 1e-8 {
            continue;
        }
        let mid = Vec2(0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1));
        let step = (len * 1e-2).clamp(1e-6, 1e-3);
        let cand = Vec2(mid.0 + (dy / len) * step, mid.1 - (dx / len) * step);
        if point_in_ring(cand, hole) {
            return Some(cand);
        }
    }
    hole.first().copied()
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
        let Some(sample) = sample_point_inside_hole(&hole) else {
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
