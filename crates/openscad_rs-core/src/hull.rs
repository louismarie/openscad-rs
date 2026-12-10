use crate::math::{quantize_vec3, Vec2, Vec3};
use crate::mesh::{analyze_mesh, compact_mesh, fix_t_junctions, weld_mesh, TriangleMesh};
use crate::primitives::{ring_signed_area, Geometry2D, Polygon2D};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone)]
struct HullFace {
    v: [usize; 3],
    normal: Vec3,
    d: f64,
    alive: bool,
    outside: Vec<usize>,
    furthest_pt: Option<usize>,
    furthest_dist: f64,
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
            outside: Vec::new(),
            furthest_pt: None,
            furthest_dist: 0.0,
        })
    }

    #[inline]
    fn signed_dist(&self, p: Vec3) -> f64 {
        self.normal.dot(p) - self.d
    }

    #[inline]
    fn push_outside(&mut self, pt_idx: usize, dist: f64) {
        self.outside.push(pt_idx);
        if dist > self.furthest_dist
            || (dist == self.furthest_dist && self.furthest_pt.is_none_or(|cur| pt_idx < cur))
        {
            self.furthest_dist = dist;
            self.furthest_pt = Some(pt_idx);
        }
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

    const VIS_EPS: f64 = 1e-8;
    const ADD_EPS: f64 = 1e-7;
    const COPLANAR_EPS: f64 = 1e-8;

    // Assign each remaining point to its furthest strictly-visible initial tetrahedron face.
    for (pi, &p) in pts.iter().enumerate() {
        if used.get(pi).copied().unwrap_or(true) {
            continue;
        }
        let mut best_fi: Option<usize> = None;
        let mut best_d = ADD_EPS;
        for (fi, f) in faces.iter().enumerate() {
            let d = f.signed_dist(p);
            if d > best_d {
                best_d = d;
                best_fi = Some(fi);
            }
        }
        if let Some(fi) = best_fi {
            if let Some(f) = faces.get_mut(fi) {
                f.push_outside(pi, best_d);
            }
        }
    }

    let max_iters = pts.len().saturating_mul(2).max(16);
    for _ in 0..max_iters {
        // Pick the furthest outside point across all alive faces in O(F).
        let mut best_pt: Option<usize> = None;
        let mut best_dist = ADD_EPS;
        let mut owner_fi: Option<usize> = None;

        for (fi, f) in faces.iter().enumerate() {
            if !f.alive {
                continue;
            }
            if let Some(pi) = f.furthest_pt {
                if f.furthest_dist > best_dist
                    || (f.furthest_dist == best_dist && best_pt.is_none_or(|cur| pi < cur))
                {
                    best_dist = f.furthest_dist;
                    best_pt = Some(pi);
                    owner_fi = Some(fi);
                }
            }
        }

        let Some(p_idx) = best_pt else {
            break;
        };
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
            if let Some(ofi) = owner_fi {
                if let Some(f) = faces.get_mut(ofi) {
                    f.outside.retain(|&idx| idx != p_idx);
                    f.furthest_pt = None;
                    f.furthest_dist = 0.0;
                    for &pi in &f.outside {
                        if let Some(&q) = pts.get(pi) {
                            let d = f.signed_dist(q);
                            if d > f.furthest_dist {
                                f.furthest_dist = d;
                                f.furthest_pt = Some(pi);
                            }
                        }
                    }
                }
            }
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
            if let Some(ofi) = owner_fi {
                if let Some(f) = faces.get_mut(ofi) {
                    f.outside.retain(|&idx| idx != p_idx);
                    f.furthest_pt = None;
                    f.furthest_dist = 0.0;
                    for &pi in &f.outside {
                        if let Some(&q) = pts.get(pi) {
                            let d = f.signed_dist(q);
                            if d > f.furthest_dist {
                                f.furthest_dist = d;
                                f.furthest_pt = Some(pi);
                            }
                        }
                    }
                }
            }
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
            if let Some(ofi) = owner_fi {
                if let Some(f) = faces.get_mut(ofi) {
                    f.outside.retain(|&idx| idx != p_idx);
                    f.furthest_pt = None;
                    f.furthest_dist = 0.0;
                    for &pi in &f.outside {
                        if let Some(&q) = pts.get(pi) {
                            let d = f.signed_dist(q);
                            if d > f.furthest_dist {
                                f.furthest_dist = d;
                                f.furthest_pt = Some(pi);
                            }
                        }
                    }
                }
            }
            continue;
        }

        // Reclaim outside points from killed faces and reassign only to newly created faces.
        let mut orphans: Vec<usize> = Vec::new();
        for (fi, &is_vis) in visible.iter().enumerate() {
            if is_vis {
                if let Some(f) = faces.get_mut(fi) {
                    f.alive = false;
                    orphans.append(&mut f.outside);
                }
            }
        }
        for pi in orphans {
            if pi == p_idx {
                continue;
            }
            let Some(&q) = pts.get(pi) else {
                continue;
            };
            let mut best_nfi: Option<usize> = None;
            let mut best_d = ADD_EPS;
            for (nfi, nf) in new_faces.iter().enumerate() {
                let d = nf.signed_dist(q);
                if d > best_d {
                    best_d = d;
                    best_nfi = Some(nfi);
                }
            }
            if let Some(nfi) = best_nfi {
                if let Some(nf) = new_faces.get_mut(nfi) {
                    nf.push_outside(pi, best_d);
                }
            }
        }

        faces.retain(|f| f.alive);
        faces.extend(new_faces);
    }

    let alive_faces: Vec<HullFace> = faces.into_iter().filter(|f| f.alive).collect();
    let raw_triangles: Vec<[usize; 3]> = alive_faces.iter().map(|f| f.v).collect();
    let mut raw_mesh = compact_mesh(&weld_mesh(&TriangleMesh {
        vertices: pts.clone(),
        triangles: raw_triangles,
        triangle_colors: Vec::new(),
    }));
    if raw_mesh.signed_volume() < 0.0 {
        raw_mesh.invert();
    }

    // Merge coplanar faces into minimal clean convex facets and verify manifold Euler invariant (chi == 2).
    if let Some(merged) = merge_coplanar_hull_faces(&pts, &alive_faces) {
        let m = analyze_mesh(&merged);
        if m.is_watertight && m.euler_characteristic == 2 && m.is_outward_winding {
            return merged;
        }
        let repaired = fix_t_junctions(merged);
        let mr = analyze_mesh(&repaired);
        if mr.is_watertight && mr.euler_characteristic == 2 && mr.is_outward_winding {
            return repaired;
        }
    }

    let raw_m = analyze_mesh(&raw_mesh);
    if !raw_m.is_watertight {
        let repaired = fix_t_junctions(raw_mesh);
        return repaired;
    }
    raw_mesh
}

/// Merge adjacent coplanar Quickhull triangles into clean convex polygonal faces,
/// simplifying redundant collinear vertices symmetrically while preserving all 3D corners.
fn merge_coplanar_hull_faces(pts: &[Vec3], faces: &[HullFace]) -> Option<TriangleMesh> {
    let nf = faces.len();
    if nf < 4 {
        return None;
    }

    // Map directed half-edge (u, v) -> face index.
    let mut edge_to_face: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for (fi, f) in faces.iter().enumerate() {
        edge_to_face.insert((f.v[0], f.v[1]), fi);
        edge_to_face.insert((f.v[1], f.v[2]), fi);
        edge_to_face.insert((f.v[2], f.v[0]), fi);
    }

    const NORMAL_DOT_MIN: f64 = 1.0 - 1e-7;
    const PLANE_DIST_MAX: f64 = 1e-6;

    // 1. Flood-fill coplanar connected components.
    let mut comp_of: Vec<Option<usize>> = vec![None; nf];
    let mut components: Vec<(Vec<usize>, Vec3)> = Vec::new();

    for seed in 0..nf {
        if comp_of.get(seed).copied().flatten().is_some() {
            continue;
        }
        let Some(seed_face) = faces.get(seed) else {
            continue;
        };
        let cid = components.len();
        let mut stack = vec![seed];
        if let Some(slot) = comp_of.get_mut(seed) {
            *slot = Some(cid);
        }
        let mut members = Vec::new();

        while let Some(fi) = stack.pop() {
            members.push(fi);
            let Some(f) = faces.get(fi) else {
                continue;
            };
            for &(u, v) in &[(f.v[0], f.v[1]), (f.v[1], f.v[2]), (f.v[2], f.v[0])] {
                let Some(&twin_fi) = edge_to_face.get(&(v, u)) else {
                    continue;
                };
                if comp_of.get(twin_fi).copied().flatten().is_some() {
                    continue;
                }
                let Some(tf) = faces.get(twin_fi) else {
                    continue;
                };
                if seed_face.normal.dot(tf.normal) < NORMAL_DOT_MIN {
                    continue;
                }
                let all_on_plane = tf.v.iter().all(|&vi| {
                    pts.get(vi)
                        .is_some_and(|&p| seed_face.signed_dist(p).abs() <= PLANE_DIST_MAX)
                }) && seed_face.v.iter().all(|&vi| {
                    pts.get(vi)
                        .is_some_and(|&p| tf.signed_dist(p).abs() <= PLANE_DIST_MAX)
                });
                if all_on_plane {
                    if let Some(slot) = comp_of.get_mut(twin_fi) {
                        *slot = Some(cid);
                    }
                    stack.push(twin_fi);
                }
            }
        }
        components.push((members, seed_face.normal));
    }

    // 2. Extract the CCW boundary loop of each coplanar component.
    let mut comp_loops: Vec<(Vec<usize>, Vec3)> = Vec::with_capacity(components.len());
    let mut vert_comp_count: BTreeMap<usize, usize> = BTreeMap::new();

    for (cid, (members, normal)) in components.iter().enumerate() {
        if members.len() == 1 {
            if let Some(f) = members.first().and_then(|&fi| faces.get(fi)) {
                let ring = vec![f.v[0], f.v[1], f.v[2]];
                for &vi in &ring {
                    *vert_comp_count.entry(vi).or_insert(0) += 1;
                }
                comp_loops.push((ring, *normal));
            }
            continue;
        }

        // Keep boundary edges whose twin belongs to a different coplanar component.
        let mut next_edge: BTreeMap<usize, usize> = BTreeMap::new();
        let mut boundary_count = 0usize;
        for &fi in members {
            let Some(f) = faces.get(fi) else {
                continue;
            };
            for &(u, v) in &[(f.v[0], f.v[1]), (f.v[1], f.v[2]), (f.v[2], f.v[0])] {
                let twin_same = edge_to_face
                    .get(&(v, u))
                    .and_then(|&tfi| comp_of.get(tfi).copied().flatten())
                    == Some(cid);
                if !twin_same {
                    if next_edge.insert(u, v).is_some() {
                        // Non-simple boundary loop (pinch vertex): abort merge safely.
                        return None;
                    }
                    boundary_count += 1;
                }
            }
        }

        let &start = next_edge.keys().next()?;
        let mut ring = Vec::with_capacity(boundary_count);
        let mut curr = start;
        for _ in 0..=boundary_count {
            ring.push(curr);
            let &nxt = next_edge.get(&curr)?;
            curr = nxt;
            if curr == start {
                break;
            }
        }
        if ring.len() != boundary_count || curr != start || ring.len() < 3 {
            return None;
        }
        for &vi in &ring {
            *vert_comp_count.entry(vi).or_insert(0) += 1;
        }
        comp_loops.push((ring, *normal));
    }

    // 3. Simplify collinear boundary vertices symmetrically (only vertices shared by <= 2 components)
    //    and fan-triangulate each clean convex facet.
    let mut triangles: Vec<[usize; 3]> = Vec::new();
    for (ring, normal) in comp_loops {
        let mut clean: Vec<usize> = Vec::with_capacity(ring.len());
        let n = ring.len();
        for i in 0..n {
            let Some(&vi) = ring.get(i) else {
                continue;
            };
            let comp_deg = vert_comp_count.get(&vi).copied().unwrap_or(0);
            if comp_deg <= 2 && n > 3 {
                let (Some(&prev_i), Some(&next_i)) =
                    (ring.get((i + n - 1) % n), ring.get((i + 1) % n))
                else {
                    clean.push(vi);
                    continue;
                };
                if let (Some(&a), Some(&b), Some(&c)) =
                    (pts.get(prev_i), pts.get(vi), pts.get(next_i))
                {
                    let ab = b - a;
                    let bc = c - b;
                    let lab = ab.length();
                    let lbc = bc.length();
                    if lab > 1e-12 && lbc > 1e-12 {
                        let cross = ab.cross(bc).length();
                        let dot = ab.dot(bc);
                        if cross <= 1e-7 * lab * lbc && dot > 0.0 {
                            continue;
                        }
                    }
                }
            }
            clean.push(vi);
        }

        if clean.len() < 3 {
            return None;
        }
        let &v0 = clean.first()?;
        for i in 1..(clean.len() - 1) {
            let (Some(&v1), Some(&v2)) = (clean.get(i), clean.get(i + 1)) else {
                continue;
            };
            if let (Some(&p0), Some(&p1), Some(&p2)) = (pts.get(v0), pts.get(v1), pts.get(v2)) {
                let tri_n = (p1 - p0).cross(p2 - p0);
                if tri_n.length_sq() > 1e-18 {
                    if tri_n.dot(normal) >= 0.0 {
                        triangles.push([v0, v1, v2]);
                    } else {
                        triangles.push([v0, v2, v1]);
                    }
                }
            }
        }
    }

    let mut mesh = compact_mesh(&weld_mesh(&TriangleMesh {
        vertices: pts.to_vec(),
        triangles,
        triangle_colors: Vec::new(),
    }));
    if mesh.signed_volume() < 0.0 {
        mesh.invert();
    }
    Some(mesh)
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
    let mut seen: BTreeMap<(i64, i64), Vec2> = BTreeMap::new();
    for g in geoms {
        for poly in &g.polygons {
            for &p in &poly.outer {
                if p.is_finite() {
                    let qx = if p.0.abs() < 1e-11 { 0.0 } else { p.0 };
                    let qy = if p.1.abs() < 1e-11 { 0.0 } else { p.1 };
                    let key = (
                        (qx * 1_000_000.0).round().clamp(-9e15, 9e15) as i64,
                        (qy * 1_000_000.0).round().clamp(-9e15, 9e15) as i64,
                    );
                    seen.entry(key).or_insert(p);
                }
            }
        }
    }
    if seen.len() < 3 {
        return Geometry2D::empty();
    }

    let mut unique: Vec<Vec2> = seen.into_values().collect();
    unique.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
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
