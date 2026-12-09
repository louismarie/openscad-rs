use crate::math::{quantize_vec3, Vec2, Vec3};
use crate::mesh::{compact_mesh, weld_mesh, TriangleMesh};
use crate::primitives::{ring_signed_area, Geometry2D, Polygon2D};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone)]
struct HullFace {
    v: [usize; 3],
    normal: Vec3,
    d: f64,
    alive: bool,
}

impl HullFace {
    fn new(pts: &[Vec3], v0: usize, v1: usize, v2: usize, interior: Vec3) -> Option<Self> {
        let a = *pts.get(v0)?;
        let b = *pts.get(v1)?;
        let c = *pts.get(v2)?;
        let mut n = (b - a).cross(c - a).normalize()?;
        let mut verts = [v0, v1, v2];
        if n.dot(a - interior) < 0.0 {
            n = -n;
            verts.swap(1, 2);
        }
        let d = n.dot(a);
        Some(Self {
            v: verts,
            normal: n,
            d,
            alive: true,
        })
    }

    #[inline]
    fn signed_dist(&self, p: Vec3) -> f64 {
        self.normal.dot(p) - self.d
    }
}

/// Exact 3D convex hull of one or more meshes using deterministic furthest-point Quickhull.
///
/// Produces a closed, watertight, outward-oriented 2-manifold (`chi = 2`).
pub fn convex_hull_3d(meshes: &[TriangleMesh]) -> TriangleMesh {
    // 1. Collect unique finite vertices deterministically.
    let mut seen: BTreeMap<(i64, i64, i64), Vec3> = BTreeMap::new();
    for mesh in meshes {
        for &v in &mesh.vertices {
            if v.is_finite() {
                seen.entry(quantize_vec3(v)).or_insert(v);
            }
        }
    }
    let pts: Vec<Vec3> = seen.into_values().collect();
    if pts.len() < 4 {
        return TriangleMesh::empty();
    }

    // 2. Build a non-degenerate initial tetrahedron (p0, p1, p2, p3).
    let Some((i0, i1, i2, i3)) = find_initial_tetrahedron(&pts) else {
        return TriangleMesh::empty();
    };
    let (Some(&p0), Some(&p1), Some(&p2), Some(&p3)) =
        (pts.get(i0), pts.get(i1), pts.get(i2), pts.get(i3))
    else {
        return TriangleMesh::empty();
    };
    let interior = (p0 + p1 + p2 + p3).scale(0.25);

    let mut faces: Vec<HullFace> = Vec::with_capacity(64);
    for [a, b, c] in [[i0, i1, i2], [i0, i1, i3], [i0, i2, i3], [i1, i2, i3]] {
        if let Some(f) = HullFace::new(&pts, a, b, c, interior) {
            faces.push(f);
        }
    }
    if faces.len() != 4 {
        return TriangleMesh::empty();
    }

    let mut used = vec![false; pts.len()];
    for idx in [i0, i1, i2, i3] {
        if let Some(slot) = used.get_mut(idx) {
            *slot = true;
        }
    }

    let mut pending: Vec<usize> = (0..pts.len())
        .filter(|&i| !used.get(i).copied().unwrap_or(true))
        .collect();

    const VIS_EPS: f64 = 1e-8;
    const ADD_EPS: f64 = 1e-7;
    const COPLANAR_EPS: f64 = 1e-8;

    let max_iters = pts.len().saturating_mul(2).max(16);
    for _ in 0..max_iters {
        // Find furthest outside point and prune points strictly inside.
        let mut best_pt: Option<usize> = None;
        let mut best_dist = ADD_EPS;
        let mut next_pending: Vec<usize> = Vec::with_capacity(pending.len());

        for &pi in &pending {
            let Some(&p) = pts.get(pi) else {
                continue;
            };
            let mut max_d = f64::NEG_INFINITY;
            for f in &faces {
                if f.alive {
                    let d = f.signed_dist(p);
                    if d > max_d {
                        max_d = d;
                    }
                }
            }
            if max_d > ADD_EPS {
                next_pending.push(pi);
                if max_d > best_dist {
                    best_dist = max_d;
                    best_pt = Some(pi);
                }
            }
        }
        pending = next_pending;

        let Some(p_idx) = best_pt else {
            break;
        };
        pending.retain(|&idx| idx != p_idx);
        let Some(&p) = pts.get(p_idx) else {
            break;
        };

        // Build half-edge -> face index map for alive faces.
        let mut edge_to_face: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for (fi, f) in faces.iter().enumerate() {
            if !f.alive {
                continue;
            }
            edge_to_face.insert((f.v[0], f.v[1]), fi);
            edge_to_face.insert((f.v[1], f.v[2]), fi);
            edge_to_face.insert((f.v[2], f.v[0]), fi);
        }

        // Initial visible set: all alive faces strictly facing `p`.
        let mut visible = vec![false; faces.len()];
        let mut any_visible = false;
        for (fi, f) in faces.iter().enumerate() {
            if f.alive && f.signed_dist(p) > VIS_EPS {
                if let Some(slot) = visible.get_mut(fi) {
                    *slot = true;
                    any_visible = true;
                }
            }
        }
        if !any_visible {
            continue;
        }

        // Expand visible set across coplanar / degenerate horizon edges until horizon is clean.
        for _ in 0..faces.len() {
            let mut changed = false;
            let current_vis: Vec<usize> = visible
                .iter()
                .enumerate()
                .filter_map(|(fi, &v)| v.then_some(fi))
                .collect();

            for fi in current_vis {
                let Some(f) = faces.get(fi) else {
                    continue;
                };
                for &(u, v) in &[(f.v[0], f.v[1]), (f.v[1], f.v[2]), (f.v[2], f.v[0])] {
                    let Some(&twin_fi) = edge_to_face.get(&(v, u)) else {
                        continue;
                    };
                    if visible.get(twin_fi).copied().unwrap_or(true) {
                        continue;
                    }
                    let (Some(&pu), Some(&pv), Some(twin)) =
                        (pts.get(u), pts.get(v), faces.get(twin_fi))
                    else {
                        continue;
                    };
                    let n_new = (pv - pu).cross(p - pu);
                    let vol = n_new.dot(pu - interior);
                    let d_twin = twin.signed_dist(p);
                    if d_twin > -COPLANAR_EPS
                        && (n_new.length_sq() <= 1e-16
                            || vol <= 1e-12
                            || (d_twin > -1e-10 && twin.normal.dot(n_new) < 0.0))
                    {
                        if let Some(slot) = visible.get_mut(twin_fi) {
                            *slot = true;
                            changed = true;
                        }
                    }
                }
            }

            // Also ensure every horizon vertex has out-degree == 1 (simple cycle, no pinch).
            if !changed {
                let mut out_deg: BTreeMap<usize, usize> = BTreeMap::new();
                for (fi, f) in faces.iter().enumerate() {
                    if !visible.get(fi).copied().unwrap_or(false) {
                        continue;
                    }
                    for &(u, v) in &[(f.v[0], f.v[1]), (f.v[1], f.v[2]), (f.v[2], f.v[0])] {
                        if let Some(&twin_fi) = edge_to_face.get(&(v, u)) {
                            if !visible.get(twin_fi).copied().unwrap_or(false) {
                                *out_deg.entry(u).or_insert(0) += 1;
                            }
                        }
                    }
                }
                let pinched: BTreeSet<usize> = out_deg
                    .into_iter()
                    .filter_map(|(v, deg)| (deg > 1).then_some(v))
                    .collect();
                if !pinched.is_empty() {
                    let mut best_extra: Option<(usize, f64)> = None;
                    for (fi, f) in faces.iter().enumerate() {
                        if !f.alive || visible.get(fi).copied().unwrap_or(false) {
                            continue;
                        }
                        if f.v.iter().any(|v| pinched.contains(v)) {
                            let d = f.signed_dist(p);
                            if best_extra.is_none_or(|(_, bd)| d > bd) {
                                best_extra = Some((fi, d));
                            }
                        }
                    }
                    if let Some((extra_fi, _)) = best_extra {
                        if let Some(slot) = visible.get_mut(extra_fi) {
                            *slot = true;
                            changed = true;
                        }
                    }
                }
            }

            if !changed {
                break;
            }
        }

        // Collect horizon edges (u, v) in CCW order around visible cap.
        let mut horizon: Vec<(usize, usize)> = Vec::new();
        for (fi, f) in faces.iter().enumerate() {
            if !visible.get(fi).copied().unwrap_or(false) {
                continue;
            }
            for &(u, v) in &[(f.v[0], f.v[1]), (f.v[1], f.v[2]), (f.v[2], f.v[0])] {
                let twin_vis = edge_to_face
                    .get(&(v, u))
                    .and_then(|&tfi| visible.get(tfi).copied())
                    .unwrap_or(false);
                if !twin_vis {
                    horizon.push((u, v));
                }
            }
        }

        if horizon.len() < 3 {
            continue;
        }

        // Verify all new faces are valid before mutating.
        let mut new_faces: Vec<HullFace> = Vec::with_capacity(horizon.len());
        let mut all_valid = true;
        for &(u, v) in &horizon {
            if let Some(nf) = HullFace::new(&pts, u, v, p_idx, interior) {
                new_faces.push(nf);
            } else {
                all_valid = false;
                break;
            }
        }
        if !all_valid {
            continue;
        }

        for (fi, &is_vis) in visible.iter().enumerate() {
            if is_vis {
                if let Some(f) = faces.get_mut(fi) {
                    f.alive = false;
                }
            }
        }
        faces.retain(|f| f.alive);
        faces.extend(new_faces);
    }

    let triangles: Vec<[usize; 3]> = faces.into_iter().filter(|f| f.alive).map(|f| f.v).collect();
    let mut mesh = compact_mesh(&weld_mesh(&TriangleMesh {
        vertices: pts,
        triangles,
        triangle_colors: Vec::new(),
    }));
    if mesh.signed_volume() < 0.0 {
        mesh.invert();
    }
    mesh
}

fn find_initial_tetrahedron(pts: &[Vec3]) -> Option<(usize, usize, usize, usize)> {
    // p0: extremal min-X point
    let mut i0 = 0usize;
    let mut best0 = *pts.first()?;
    for (i, &p) in pts.iter().enumerate().skip(1) {
        if (p.0, p.1, p.2) < (best0.0, best0.1, best0.2) {
            best0 = p;
            i0 = i;
        }
    }

    // p1: farthest from p0
    let mut i1 = i0;
    let mut best_d1 = 0.0f64;
    for (i, &p) in pts.iter().enumerate() {
        let d = (p - best0).length_sq();
        if d > best_d1 {
            best_d1 = d;
            i1 = i;
        }
    }
    if best_d1 <= 1e-16 || i1 == i0 {
        return None;
    }
    let p1 = *pts.get(i1)?;
    let dir01 = (p1 - best0).normalize()?;

    // p2: farthest from line p0-p1
    let mut i2 = i0;
    let mut best_d2 = 0.0f64;
    for (i, &p) in pts.iter().enumerate() {
        let v = p - best0;
        let perp = v - dir01.scale(v.dot(dir01));
        let d = perp.length_sq();
        if d > best_d2 {
            best_d2 = d;
            i2 = i;
        }
    }
    if best_d2 <= 1e-16 || i2 == i0 || i2 == i1 {
        return None;
    }
    let p2 = *pts.get(i2)?;
    let plane_n = (p1 - best0).cross(p2 - best0).normalize()?;

    // p3: farthest from plane (p0, p1, p2)
    let mut i3 = i0;
    let mut best_d3 = 0.0f64;
    for (i, &p) in pts.iter().enumerate() {
        let d = (p - best0).dot(plane_n).abs();
        if d > best_d3 {
            best_d3 = d;
            i3 = i;
        }
    }
    if best_d3 <= 1e-9 || i3 == i0 || i3 == i1 || i3 == i2 {
        return None;
    }

    Some((i0, i1, i2, i3))
}

/// Exact 2D convex hull of one or more 2D shapes via Andrew's Monotone Chain.
pub fn convex_hull_2d(geoms: &[Geometry2D]) -> Geometry2D {
    let mut pts: Vec<Vec2> = Vec::new();
    for g in geoms {
        for poly in &g.polygons {
            for &p in &poly.outer {
                if p.is_finite() {
                    pts.push(p);
                }
            }
        }
    }
    if pts.len() < 3 {
        return Geometry2D::empty();
    }

    pts.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
    let mut unique: Vec<Vec2> = Vec::with_capacity(pts.len());
    for p in pts {
        if let Some(&last) = unique.last() {
            if (p.0 - last.0).abs() < 1e-9 && (p.1 - last.1).abs() < 1e-9 {
                continue;
            }
        }
        unique.push(p);
    }
    if unique.len() < 3 {
        return Geometry2D::empty();
    }

    let cross2d = |o: Vec2, a: Vec2, b: Vec2| (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0);

    let mut lower: Vec<Vec2> = Vec::new();
    for &p in &unique {
        while lower.len() >= 2 {
            let n = lower.len();
            if let (Some(&o), Some(&a)) = (lower.get(n - 2), lower.get(n - 1)) {
                if cross2d(o, a, p) <= 1e-11 {
                    lower.pop();
                    continue;
                }
            }
            break;
        }
        lower.push(p);
    }

    let mut upper: Vec<Vec2> = Vec::new();
    for &p in unique.iter().rev() {
        while upper.len() >= 2 {
            let n = upper.len();
            if let (Some(&o), Some(&a)) = (upper.get(n - 2), upper.get(n - 1)) {
                if cross2d(o, a, p) <= 1e-11 {
                    upper.pop();
                    continue;
                }
            }
            break;
        }
        upper.push(p);
    }

    lower.pop();
    upper.pop();
    lower.extend(upper);

    if lower.len() < 3 || ring_signed_area(&lower).abs() < 1e-12 {
        return Geometry2D::empty();
    }
    if ring_signed_area(&lower) < 0.0 {
        lower.reverse();
    }
    Geometry2D {
        polygons: vec![Polygon2D {
            outer: lower,
            holes: Vec::new(),
        }],
    }
}
