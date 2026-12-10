use crate::error::{ScadError, ScadResult};
use crate::math::Vec3;
use crate::mesh::{analyze_mesh, compact_mesh, weld_mesh, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

/// Configuration for watertight Garland-Heckbert Quadric Error Metric (QEM) mesh decimation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SimplifyOptions {
    /// Target fraction of triangles to keep in `(0.0, 1.0]` (default: `0.5`).
    /// Ignored when `target_triangles` is `Some(_)`.
    pub target_ratio: f64,
    /// Optional explicit target triangle count (overrides `target_ratio` when `Some`).
    pub target_triangles: Option<usize>,
    /// Optional upper bound on quadric error per accepted collapse.
    pub max_error: Option<f64>,
    /// Minimum cosine similarity between pre- and post-collapse triangle normals
    /// (default: `0.25`, rejecting face fold-overs and normal flips).
    pub min_normal_dot: f64,
    /// Enable local Lindstrom-Turk linear volume-preservation KKT vertex placement (default: `true`).
    pub preserve_volume: bool,
    /// Lock open boundary vertices/edges so boundary topology cannot break (default: `true`).
    pub preserve_boundary: bool,
}

impl Default for SimplifyOptions {
    fn default() -> Self {
        Self {
            target_ratio: 0.5,
            target_triangles: None,
            max_error: None,
            min_normal_dot: 0.25,
            preserve_volume: true,
            preserve_boundary: true,
        }
    }
}

/// Quantitative geometry, topology, and decimation summary returned by [`simplify_mesh`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SimplifyReport {
    pub original_vertices: usize,
    pub original_triangles: usize,
    pub original_volume: f64,
    pub original_surface_area: f64,
    pub original_watertight: bool,
    pub original_manifold: bool,
    pub original_euler: i64,
    pub simplified_vertices: usize,
    pub simplified_triangles: usize,
    pub simplified_volume: f64,
    pub simplified_surface_area: f64,
    pub simplified_watertight: bool,
    pub simplified_manifold: bool,
    pub simplified_euler: i64,
    pub achieved_ratio: f64,
    pub reduction_pct: f64,
    pub volume_error_pct: f64,
    pub collapses_applied: usize,
    pub collapses_rejected_topology: usize,
    pub collapses_rejected_normal: usize,
    pub max_applied_error: f64,
}

/// Simplified mesh paired with its before/after geometric and topological [`SimplifyReport`].
#[derive(Debug, Clone)]
pub struct SimplifyResult {
    pub mesh: TriangleMesh,
    pub report: SimplifyReport,
}

/// Symmetric 4x4 Garland-Heckbert fundamental error quadric stored as 10 upper-triangular scalars:
/// `[q00, q01, q02, q03, q11, q12, q13, q22, q23, q33]`.
#[derive(Debug, Clone, Copy, Default)]
struct Quadric([f64; 10]);

impl Quadric {
    fn from_plane(n: Vec3, d: f64) -> Self {
        let (a, b, c) = (n.0, n.1, n.2);
        Self([
            a * a,
            a * b,
            a * c,
            a * d,
            b * b,
            b * c,
            b * d,
            c * c,
            c * d,
            d * d,
        ])
    }

    fn scale(self, s: f64) -> Self {
        let mut out = [0.0; 10];
        for i in 0..10 {
            if let (Some(dst), Some(&src)) = (out.get_mut(i), self.0.get(i)) {
                *dst = src * s;
            }
        }
        Self(out)
    }

    fn add(self, other: Self) -> Self {
        let mut out = [0.0; 10];
        for i in 0..10 {
            if let (Some(dst), Some(&a), Some(&b)) = (out.get_mut(i), self.0.get(i), other.0.get(i))
            {
                *dst = a + b;
            }
        }
        Self(out)
    }

    fn evaluate(self, p: Vec3) -> f64 {
        let q = self.0;
        let (x, y, z) = (p.0, p.1, p.2);
        q[0] * x * x
            + 2.0 * q[1] * x * y
            + 2.0 * q[2] * x * z
            + 2.0 * q[3] * x
            + q[4] * y * y
            + 2.0 * q[5] * y * z
            + 2.0 * q[6] * y
            + q[7] * z * z
            + 2.0 * q[8] * z
            + q[9]
    }

    fn trace3(self) -> f64 {
        self.0[0] + self.0[4] + self.0[7]
    }

    /// Compute `A * p + b` (half-gradient of the quadratic form at `p`).
    fn grad_half(self, p: Vec3) -> Vec3 {
        let q = self.0;
        Vec3(
            q[0] * p.0 + q[1] * p.1 + q[2] * p.2 + q[3],
            q[1] * p.0 + q[4] * p.1 + q[5] * p.2 + q[6],
            q[2] * p.0 + q[5] * p.1 + q[7] * p.2 + q[8],
        )
    }
}

/// Solve a 3x3 linear system `M * x = rhs` via Gaussian elimination with partial pivoting.
fn solve_3x3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let mut pivot_row = col;
        let mut max_abs = a[col][col].abs();
        for (r, row) in a.iter().enumerate().skip(col + 1) {
            let val = row[col].abs();
            if val > max_abs {
                max_abs = val;
                pivot_row = r;
            }
        }
        if !max_abs.is_finite() || max_abs < 1e-14 {
            return None;
        }
        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }
        let piv = a[col][col];
        for r in (col + 1)..3 {
            let factor = a[r][col] / piv;
            for c in col..3 {
                a[r][c] -= factor * a[col][c];
            }
            b[r] -= factor * b[col];
        }
    }
    let mut x = [0.0; 3];
    for i in (0..3).rev() {
        let mut sum = b[i];
        for c in (i + 1)..3 {
            sum -= a[i][c] * x[c];
        }
        let diag = a[i][i];
        if diag.abs() < 1e-14 {
            return None;
        }
        let val = sum / diag;
        if !val.is_finite() {
            return None;
        }
        x[i] = val;
    }
    Some(x)
}

/// Solve a 4x4 linear system `M * x = rhs` via Gaussian elimination with partial pivoting.
fn solve_4x4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> Option<[f64; 4]> {
    for col in 0..4 {
        let mut pivot_row = col;
        let mut max_abs = a[col][col].abs();
        for (r, row) in a.iter().enumerate().skip(col + 1) {
            let val = row[col].abs();
            if val > max_abs {
                max_abs = val;
                pivot_row = r;
            }
        }
        if !max_abs.is_finite() || max_abs < 1e-14 {
            return None;
        }
        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }
        let piv = a[col][col];
        for r in (col + 1)..4 {
            let factor = a[r][col] / piv;
            for c in col..4 {
                a[r][c] -= factor * a[col][c];
            }
            b[r] -= factor * b[col];
        }
    }
    let mut x = [0.0; 4];
    for i in (0..4).rev() {
        let mut sum = b[i];
        for c in (i + 1)..4 {
            sum -= a[i][c] * x[c];
        }
        let diag = a[i][i];
        if diag.abs() < 1e-14 {
            return None;
        }
        let val = sum / diag;
        if !val.is_finite() {
            return None;
        }
        x[i] = val;
    }
    Some(x)
}

#[derive(Debug, Clone)]
struct CollapseCandidate {
    /// Priority key (quadric error + tiny deterministic edge-length tie-breaker).
    priority: f64,
    /// Pure Garland-Heckbert quadric error at `target_pos`.
    quadric_error: f64,
    u: usize,
    v: usize,
    ver_u: u32,
    ver_v: u32,
    target_pos: Vec3,
}

impl PartialEq for CollapseCandidate {
    fn eq(&self, other: &Self) -> bool {
        self.priority.to_bits() == other.priority.to_bits()
            && self.u == other.u
            && self.v == other.v
            && self.ver_u == other.ver_u
            && self.ver_v == other.ver_v
    }
}

impl Eq for CollapseCandidate {}

impl PartialOrd for CollapseCandidate {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for CollapseCandidate {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reversed ordering for min-heap behavior in Rust's max-BinaryHeap,
        // with deterministic index tie-breaking.
        other
            .priority
            .total_cmp(&self.priority)
            .then_with(|| other.u.cmp(&self.u))
            .then_with(|| other.v.cmp(&self.v))
            .then_with(|| other.ver_u.cmp(&self.ver_u))
            .then_with(|| other.ver_v.cmp(&self.ver_v))
    }
}

struct TopologyCheck {
    shared_tris: [usize; 2],
    w1: usize,
    w2: usize,
}

struct QemState {
    verts: Vec<Vec3>,
    vert_alive: Vec<bool>,
    vert_locked: Vec<bool>,
    vert_quadrics: Vec<Quadric>,
    vert_version: Vec<u32>,
    vert_tris: Vec<Vec<usize>>,
    tris: Vec<[usize; 3]>,
    tri_alive: Vec<bool>,
    tri_colors: Vec<Option<[u8; 4]>>,
    keep_colors: bool,
    active_tris: usize,
}

impl QemState {
    fn from_mesh(mesh: &TriangleMesh, preserve_boundary: bool) -> Self {
        let v_count = mesh.vertices.len();
        let t_count = mesh.triangles.len();
        let keep_colors = mesh.has_colors();
        let mut vert_tris: Vec<Vec<usize>> = vec![Vec::new(); v_count];
        let mut vert_quadrics: Vec<Quadric> = vec![Quadric::default(); v_count];
        let mut edge_faces: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
        let mut half_edges: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        let mut tri_normals: Vec<Option<Vec3>> = vec![None; t_count];

        for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
            if let Some(list) = vert_tris.get_mut(i0) {
                list.push(ti);
            }
            if let Some(list) = vert_tris.get_mut(i1) {
                list.push(ti);
            }
            if let Some(list) = vert_tris.get_mut(i2) {
                list.push(ti);
            }
            for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
                let key = (a.min(b), a.max(b));
                edge_faces.entry(key).or_default().push(ti);
                *half_edges.entry((a, b)).or_insert(0) += 1;
            }
            if let (Some(&p0), Some(&p1), Some(&p2)) = (
                mesh.vertices.get(i0),
                mesh.vertices.get(i1),
                mesh.vertices.get(i2),
            ) {
                let cross = (p1 - p0).cross(p2 - p0);
                let len = cross.length();
                if len > 1e-15 {
                    let area = 0.5 * len;
                    let n = cross.scale(1.0 / len);
                    let d = -n.dot(p0);
                    let q = Quadric::from_plane(n, d).scale(area);
                    if let Some(slot) = tri_normals.get_mut(ti) {
                        *slot = Some(n);
                    }
                    for idx in [i0, i1, i2] {
                        if let Some(vq) = vert_quadrics.get_mut(idx) {
                            *vq = vq.add(q);
                        }
                    }
                }
            }
        }

        // Lock vertices on open boundaries, non-manifold edges, or non-manifold pinch fans.
        let mut vert_locked = vec![false; v_count];
        for (&(u, v), faces) in &edge_faces {
            let fwd = half_edges.get(&(u, v)).copied().unwrap_or(0);
            let rev = half_edges.get(&(v, u)).copied().unwrap_or(0);
            if faces.len() != 2 || fwd != 1 || rev != 1 {
                if preserve_boundary || faces.len() != 1 {
                    if let Some(slot) = vert_locked.get_mut(u) {
                        *slot = true;
                    }
                    if let Some(slot) = vert_locked.get_mut(v) {
                        *slot = true;
                    }
                }
                // Add strong perpendicular boundary-plane quadrics for open edges.
                if faces.len() == 1 {
                    if let (Some(&ti), Some(&pu), Some(&pv)) =
                        (faces.first(), mesh.vertices.get(u), mesh.vertices.get(v))
                    {
                        if let Some(Some(tn)) = tri_normals.get(ti) {
                            let edge = pv - pu;
                            let elen = edge.length();
                            if let Some(bn) = edge.cross(*tn).normalize() {
                                let bq = Quadric::from_plane(bn, -bn.dot(pu))
                                    .scale(1000.0 * elen * elen);
                                if let Some(qu) = vert_quadrics.get_mut(u) {
                                    *qu = qu.add(bq);
                                }
                                if let Some(qv) = vert_quadrics.get_mut(v) {
                                    *qv = qv.add(bq);
                                }
                            }
                        }
                    }
                }
            }
        }

        // Detect non-manifold pinch vertices (fan around vertex is not a single closed cycle).
        let mut vert_next: Vec<BTreeMap<usize, usize>> = vec![BTreeMap::new(); v_count];
        for &[i0, i1, i2] in &mesh.triangles {
            if let Some(m) = vert_next.get_mut(i0) {
                m.insert(i1, i2);
            }
            if let Some(m) = vert_next.get_mut(i1) {
                m.insert(i2, i0);
            }
            if let Some(m) = vert_next.get_mut(i2) {
                m.insert(i0, i1);
            }
        }
        for v in 0..v_count {
            if vert_locked.get(v).copied().unwrap_or(true) {
                continue;
            }
            let deg = vert_tris.get(v).map_or(0, Vec::len);
            let Some(next_map) = vert_next.get(v) else {
                continue;
            };
            if deg < 3 || next_map.len() != deg {
                if let Some(slot) = vert_locked.get_mut(v) {
                    *slot = true;
                }
                continue;
            }
            if let Some(&first) = next_map.keys().next() {
                let mut curr = first;
                let mut steps = 0usize;
                while steps < deg {
                    let Some(&nxt) = next_map.get(&curr) else {
                        break;
                    };
                    curr = nxt;
                    steps += 1;
                    if curr == first {
                        break;
                    }
                }
                if steps != deg || curr != first {
                    if let Some(slot) = vert_locked.get_mut(v) {
                        *slot = true;
                    }
                }
            }
        }

        let tri_colors = if keep_colors {
            (0..t_count).map(|ti| mesh.color_of(ti)).collect()
        } else {
            Vec::new()
        };

        Self {
            verts: mesh.vertices.clone(),
            vert_alive: vec![true; v_count],
            vert_locked,
            vert_quadrics,
            vert_version: vec![0; v_count],
            vert_tris,
            tris: mesh.triangles.clone(),
            tri_alive: vec![true; t_count],
            tri_colors,
            keep_colors,
            active_tris: t_count,
        }
    }

    fn alive_tri_count_of(&self, v: usize) -> usize {
        self.vert_tris.get(v).map_or(0, |list| {
            list.iter()
                .filter(|&&ti| self.tri_alive.get(ti).copied().unwrap_or(false))
                .count()
        })
    }

    fn neighbors_of(&self, v: usize) -> Vec<usize> {
        let mut nbs = Vec::with_capacity(8);
        if let Some(list) = self.vert_tris.get(v) {
            for &ti in list {
                if !self.tri_alive.get(ti).copied().unwrap_or(false) {
                    continue;
                }
                if let Some(&[i0, i1, i2]) = self.tris.get(ti) {
                    for x in [i0, i1, i2] {
                        if x != v && !nbs.contains(&x) {
                            nbs.push(x);
                        }
                    }
                }
            }
        }
        nbs.sort_unstable();
        nbs
    }

    /// Strict 2-manifold link-condition and minimum-degree check for collapsing edge `(u, v)`.
    ///
    /// Guarantees:
    /// - Exact preservation of watertightness (`boundary_edges == 0`, `non_manifold_edges == 0`).
    /// - Exact preservation of 2-manifold vertex links (zero pinch vertices).
    /// - Exact preservation of Euler characteristic `V - E + F = 2 * (C - g)` and genus `g`.
    /// - Zero degenerate duplicate faces or collapsed tetrahedra.
    fn check_topology(&self, u: usize, v: usize) -> Option<TopologyCheck> {
        if u == v
            || !self.vert_alive.get(u).copied().unwrap_or(false)
            || !self.vert_alive.get(v).copied().unwrap_or(false)
            || self.vert_locked.get(u).copied().unwrap_or(true)
            || self.vert_locked.get(v).copied().unwrap_or(true)
        {
            return None;
        }

        let u_tris = self.vert_tris.get(u)?;
        let v_tris = self.vert_tris.get(v)?;

        let mut shared_count = 0usize;
        let mut shared_tris = [0usize; 2];
        let mut nu: Vec<usize> = Vec::with_capacity(u_tris.len() + 2);
        let mut u_alive_cnt = 0usize;
        for &ti in u_tris {
            if !self.tri_alive.get(ti).copied().unwrap_or(false) {
                continue;
            }
            u_alive_cnt += 1;
            let &[i0, i1, i2] = self.tris.get(ti)?;
            let mut has_v = false;
            for x in [i0, i1, i2] {
                if x != u && !nu.contains(&x) {
                    nu.push(x);
                }
                if x == v {
                    has_v = true;
                }
            }
            if has_v {
                if shared_count >= 2 {
                    return None;
                }
                shared_tris[shared_count] = ti;
                shared_count += 1;
            }
        }

        if shared_count != 2 {
            return None;
        }

        let t0 = shared_tris[0];
        let t1 = shared_tris[1];
        let tri0 = *self.tris.get(t0)?;
        let tri1 = *self.tris.get(t1)?;

        // Verify opposite half-edge orientation across `(u, v)` and extract opposite vertices `w1, w2`.
        let dir0 = tri_has_directed_edge(tri0, u, v);
        let rev0 = tri_has_directed_edge(tri0, v, u);
        let dir1 = tri_has_directed_edge(tri1, u, v);
        let rev1 = tri_has_directed_edge(tri1, v, u);
        if !((dir0 && rev1) || (rev0 && dir1)) {
            return None;
        }

        let w1 = tri0.into_iter().find(|&x| x != u && x != v)?;
        let w2 = tri1.into_iter().find(|&x| x != u && x != v)?;
        if w1 == w2
            || !self.vert_alive.get(w1).copied().unwrap_or(false)
            || !self.vert_alive.get(w2).copied().unwrap_or(false)
        {
            return None;
        }

        // Exact link condition: `N(u) ∩ N(v) == {w1, w2}`.
        let mut common_cnt = 0usize;
        let mut saw_w1 = false;
        let mut saw_w2 = false;
        let mut nv: Vec<usize> = Vec::with_capacity(v_tris.len() + 2);
        let mut v_alive_cnt = 0usize;
        for &ti in v_tris {
            if !self.tri_alive.get(ti).copied().unwrap_or(false) {
                continue;
            }
            v_alive_cnt += 1;
            let &[i0, i1, i2] = self.tris.get(ti)?;
            for x in [i0, i1, i2] {
                if x != v && !nv.contains(&x) {
                    nv.push(x);
                }
            }
        }
        for &nb in &nv {
            if nu.contains(&nb) {
                common_cnt += 1;
                if nb == w1 {
                    saw_w1 = true;
                }
                if nb == w2 {
                    saw_w2 = true;
                }
            }
        }
        if common_cnt != 2 || !saw_w1 || !saw_w2 {
            return None;
        }

        // Minimum vertex face degree guard: `w1` and `w2` each lose 1 face so must have >= 4 faces
        // prior to collapse; merged vertex retains `(u_alive + v_alive - 4)` faces and must be >= 3.
        if self.alive_tri_count_of(w1) < 4 || self.alive_tri_count_of(w2) < 4 {
            return None;
        }
        if u_alive_cnt.saturating_add(v_alive_cnt) < 7 {
            return None;
        }

        // Ensure no surviving triangle from `F(u) \ shared` duplicates a surviving triangle from `F(v) \ shared`.
        let mut u_other_pairs: Vec<(usize, usize)> = Vec::with_capacity(u_tris.len());
        for &ti in u_tris {
            if ti == t0 || ti == t1 || !self.tri_alive.get(ti).copied().unwrap_or(false) {
                continue;
            }
            let &[i0, i1, i2] = self.tris.get(ti)?;
            let pair = other_two_sorted([i0, i1, i2], u)?;
            u_other_pairs.push(pair);
        }
        for &ti in v_tris {
            if ti == t0 || ti == t1 || !self.tri_alive.get(ti).copied().unwrap_or(false) {
                continue;
            }
            let &[i0, i1, i2] = self.tris.get(ti)?;
            let pair = other_two_sorted([i0, i1, i2], v)?;
            if u_other_pairs.contains(&pair) {
                return None;
            }
        }

        Some(TopologyCheck {
            shared_tris: [t0, t1],
            w1,
            w2,
        })
    }

    /// Check that placing the merged vertex at `pos` produces no inverted normals or degenerate slivers.
    fn check_normals(
        &self,
        u: usize,
        v: usize,
        shared: [usize; 2],
        pos: Vec3,
        min_normal_dot: f64,
    ) -> bool {
        if !pos.is_finite() {
            return false;
        }
        let check_list = |vert_idx: usize| -> bool {
            let Some(list) = self.vert_tris.get(vert_idx) else {
                return false;
            };
            for &ti in list {
                if ti == shared[0]
                    || ti == shared[1]
                    || !self.tri_alive.get(ti).copied().unwrap_or(false)
                {
                    continue;
                }
                let Some(&[i0, i1, i2]) = self.tris.get(ti) else {
                    return false;
                };
                let (Some(&p0), Some(&p1), Some(&p2)) =
                    (self.verts.get(i0), self.verts.get(i1), self.verts.get(i2))
                else {
                    return false;
                };
                let old_cross = (p1 - p0).cross(p2 - p0);
                let old_len = old_cross.length();
                if old_len <= 1e-15 {
                    continue;
                }
                let n0 = if i0 == u || i0 == v { pos } else { p0 };
                let n1 = if i1 == u || i1 == v { pos } else { p1 };
                let n2 = if i2 == u || i2 == v { pos } else { p2 };
                let new_cross = (n1 - n0).cross(n2 - n0);
                let new_len = new_cross.length();
                if !new_len.is_finite() || new_len <= 1e-12 {
                    return false;
                }
                let cos_ang = old_cross.dot(new_cross) / (old_len * new_len);
                if !cos_ang.is_finite() || cos_ang < min_normal_dot {
                    return false;
                }
            }
            true
        };

        check_list(u) && check_list(v)
    }

    /// Compute optimal target position & quadric error for collapsing edge `(u, v)`.
    fn evaluate_candidate(
        &self,
        u: usize,
        v: usize,
        opts: &SimplifyOptions,
    ) -> Option<CollapseCandidate> {
        let topo = self.check_topology(u, v)?;
        let pu = *self.verts.get(u)?;
        let pv = *self.verts.get(v)?;
        let mid = (pu + pv).scale(0.5);
        let edge_len = (pv - pu).length();
        let q = self.vert_quadrics.get(u)?.add(*self.vert_quadrics.get(v)?);

        // Local coordinates `dx = x - mid` prevent catastrophic cancellation far from origin.
        let grad_mid = q.grad_half(mid);
        let trace = q.trace3().abs();
        let reg = 1e-6 * trace.max(1e-6);
        let m3 = [
            [q.0[0] + reg, q.0[1], q.0[2]],
            [q.0[1], q.0[4] + reg, q.0[5]],
            [q.0[2], q.0[5], q.0[7] + reg],
        ];
        let rhs3 = [-grad_mid.0, -grad_mid.1, -grad_mid.2];
        let max_shift = (1.5 * edge_len).max(1e-6);

        let x_qem = solve_3x3(m3, rhs3).and_then(|dx| {
            let p = mid + Vec3(dx[0], dx[1], dx[2]);
            if p.is_finite() && (p - mid).length() <= max_shift {
                Some(p)
            } else {
                None
            }
        });

        // Lindstrom-Turk exact local volume preservation constraint:
        //   g_local . dx = c_local  =>  V_after(mid + dx) - V_before == 0.
        let vol_constraint = if opts.preserve_volume {
            self.local_volume_constraint(u, v, topo.shared_tris, mid)
        } else {
            None
        };
        let mut x_vol: Option<Vec3> = None;
        if let Some((g_local, c_local)) = vol_constraint {
            let g_norm = g_local.length();
            if g_norm > 1e-12 {
                let scale = trace.max(1.0);
                let gu = g_local.scale(scale / g_norm);
                let cu = c_local * (scale / g_norm);
                let m4 = [
                    [m3[0][0], m3[0][1], m3[0][2], gu.0],
                    [m3[1][0], m3[1][1], m3[1][2], gu.1],
                    [m3[2][0], m3[2][1], m3[2][2], gu.2],
                    [gu.0, gu.1, gu.2, 0.0],
                ];
                let rhs4 = [-grad_mid.0, -grad_mid.1, -grad_mid.2, cu];
                if let Some(sol) = solve_4x4(m4, rhs4) {
                    let p = mid + Vec3(sol[0], sol[1], sol[2]);
                    if p.is_finite() && (p - mid).length() <= max_shift {
                        x_vol = Some(p);
                    }
                }
            }
        }

        // Gather fallback placements (`x_qem`, `pu`, `pv`, `mid`) and select best valid position.
        let mut best_fallback: Option<(Vec3, f64)> = None;
        for cand in [x_qem, Some(pu), Some(pv), Some(mid)].into_iter().flatten() {
            if self.check_normals(u, v, topo.shared_tris, cand, opts.min_normal_dot) {
                let err = q.evaluate(cand).max(0.0);
                if best_fallback.is_none_or(|(_, best_e)| err < best_e) {
                    best_fallback = Some((cand, err));
                }
            }
        }

        // Also test orthogonal projection of the best fallback onto the exact volume plane.
        if x_vol.is_none() {
            if let (Some((fb_pos, _)), Some((g_local, c_local))) = (best_fallback, vol_constraint) {
                let g_sq = g_local.length_sq();
                if g_sq > 1e-18 {
                    let residual = c_local - g_local.dot(fb_pos - mid);
                    let proj = fb_pos + g_local.scale(residual / g_sq);
                    if proj.is_finite() && (proj - mid).length() <= max_shift {
                        x_vol = Some(proj);
                    }
                }
            }
        }

        let (chosen_pos, chosen_err) = if let Some(xv) = x_vol {
            if self.check_normals(u, v, topo.shared_tris, xv, opts.min_normal_dot) {
                let vol_err = q.evaluate(xv).max(0.0);
                (xv, vol_err)
            } else {
                best_fallback?
            }
        } else {
            best_fallback?
        };

        // Penalize any residual local volume drift in priority order when preserve_volume is enabled,
        // plus tiny deterministic edge-length tie-breaker to keep coplanar triangulation compact.
        let vol_penalty = if let Some((g_local, c_local)) = vol_constraint {
            let dv = (g_local.dot(chosen_pos - mid) - c_local) / 6.0;
            dv * dv
        } else {
            0.0
        };
        let priority = chosen_err + vol_penalty + 1e-12 * edge_len * edge_len;
        let (a, b) = if u < v { (u, v) } else { (v, u) };
        let ver_a = *self.vert_version.get(a)?;
        let ver_b = *self.vert_version.get(b)?;

        Some(CollapseCandidate {
            priority,
            quadric_error: chosen_err,
            u: a,
            v: b,
            ver_u: ver_a,
            ver_v: ver_b,
            target_pos: chosen_pos,
        })
    }

    /// Compute `(g_local, c_local)` such that `g_local . (x - mid) = c_local` preserves the exact
    /// signed volume of the 1-ring around `(u, v)`.
    fn local_volume_constraint(
        &self,
        u: usize,
        v: usize,
        shared: [usize; 2],
        mid: Vec3,
    ) -> Option<(Vec3, f64)> {
        let mut seen: Vec<usize> = Vec::with_capacity(16);
        let mut vol6_before = 0.0;
        let mut g = Vec3::ZERO;

        for vert in [u, v] {
            let list = self.vert_tris.get(vert)?;
            for &ti in list {
                if !self.tri_alive.get(ti).copied().unwrap_or(false) || seen.contains(&ti) {
                    continue;
                }
                seen.push(ti);
                let &[i0, i1, i2] = self.tris.get(ti)?;
                let p0 = *self.verts.get(i0)? - mid;
                let p1 = *self.verts.get(i1)? - mid;
                let p2 = *self.verts.get(i2)? - mid;
                vol6_before += p0.dot(p1.cross(p2));

                if ti == shared[0] || ti == shared[1] {
                    continue;
                }
                if i0 == u || i0 == v {
                    g = g + p1.cross(p2);
                } else if i1 == u || i1 == v {
                    g = g + p2.cross(p0);
                } else if i2 == u || i2 == v {
                    g = g + p0.cross(p1);
                }
            }
        }
        Some((g, vol6_before))
    }

    fn apply_collapse(&mut self, u: usize, v: usize, pos: Vec3, topo: &TopologyCheck) {
        let [t0, t1] = topo.shared_tris;
        if let Some(slot) = self.verts.get_mut(u) {
            *slot = pos;
        }
        if let (Some(&qu), Some(&qv)) = (self.vert_quadrics.get(u), self.vert_quadrics.get(v)) {
            if let Some(slot) = self.vert_quadrics.get_mut(u) {
                *slot = qu.add(qv);
            }
        }
        if let Some(slot) = self.vert_alive.get_mut(v) {
            *slot = false;
        }
        for dead_t in [t0, t1] {
            if let Some(alive) = self.tri_alive.get_mut(dead_t) {
                if *alive {
                    *alive = false;
                    self.active_tris = self.active_tris.saturating_sub(1);
                }
            }
        }

        // Prune dead faces from `u`, `w1`, `w2`.
        for idx in [u, topo.w1, topo.w2] {
            if let Some(list) = self.vert_tris.get_mut(idx) {
                list.retain(|&ti| {
                    ti != t0 && ti != t1 && self.tri_alive.get(ti).copied().unwrap_or(false)
                });
            }
        }

        // Re-point surviving faces from `v` to `u`.
        let v_list = self
            .vert_tris
            .get_mut(v)
            .map(std::mem::take)
            .unwrap_or_default();
        for ti in v_list {
            if ti == t0 || ti == t1 || !self.tri_alive.get(ti).copied().unwrap_or(false) {
                continue;
            }
            if let Some(tri) = self.tris.get_mut(ti) {
                for slot in tri.iter_mut() {
                    if *slot == v {
                        *slot = u;
                    }
                }
            }
            if let Some(u_list) = self.vert_tris.get_mut(u) {
                if !u_list.contains(&ti) {
                    u_list.push(ti);
                }
            }
        }

        // Bump version counters on affected vertices so stale heap entries are lazily discarded.
        for idx in [u, topo.w1, topo.w2] {
            if let Some(ver) = self.vert_version.get_mut(idx) {
                *ver = ver.wrapping_add(1);
            }
        }
    }

    fn to_mesh(&self) -> TriangleMesh {
        let mut triangles = Vec::with_capacity(self.active_tris);
        let mut triangle_colors = if self.keep_colors {
            Vec::with_capacity(self.active_tris)
        } else {
            Vec::new()
        };
        for (ti, &tri) in self.tris.iter().enumerate() {
            if !self.tri_alive.get(ti).copied().unwrap_or(false) {
                continue;
            }
            if tri[0] == tri[1] || tri[1] == tri[2] || tri[2] == tri[0] {
                continue;
            }
            triangles.push(tri);
            if self.keep_colors {
                triangle_colors.push(self.tri_colors.get(ti).copied().flatten());
            }
        }
        compact_mesh(&TriangleMesh {
            vertices: self.verts.clone(),
            triangles,
            triangle_colors,
        })
    }
}

#[inline]
fn tri_has_directed_edge(tri: [usize; 3], a: usize, b: usize) -> bool {
    (tri[0] == a && tri[1] == b) || (tri[1] == a && tri[2] == b) || (tri[2] == a && tri[0] == b)
}

#[inline]
fn other_two_sorted(tri: [usize; 3], exclude: usize) -> Option<(usize, usize)> {
    let (a, b) = if tri[0] == exclude {
        (tri[1], tri[2])
    } else if tri[1] == exclude {
        (tri[0], tri[2])
    } else if tri[2] == exclude {
        (tri[0], tri[1])
    } else {
        return None;
    };
    Some((a.min(b), a.max(b)))
}

/// Simplify a [`TriangleMesh`] using Garland-Heckbert Quadric Error Metric (QEM) edge-collapse
/// decimation with strict manifold link-condition, normal-flip, and volume-preservation guards.
///
/// Guarantees deterministic output, zero `unsafe`, and preservation of watertightness and Euler
/// characteristic `V - E + F = 2 * (C - g)` on closed manifold inputs.
pub fn simplify_mesh(mesh: &TriangleMesh, opts: &SimplifyOptions) -> ScadResult<SimplifyResult> {
    if opts.target_triangles.is_none()
        && (!opts.target_ratio.is_finite() || opts.target_ratio <= 0.0 || opts.target_ratio > 1.0)
    {
        return Err(ScadError::GeometryError(format!(
            "simplify target_ratio must be finite and in (0.0, 1.0], got {}",
            opts.target_ratio
        )));
    }
    if !opts.min_normal_dot.is_finite() || opts.min_normal_dot < -1.0 || opts.min_normal_dot > 1.0 {
        return Err(ScadError::GeometryError(format!(
            "simplify min_normal_dot must be in [-1.0, 1.0], got {}",
            opts.min_normal_dot
        )));
    }
    if let Some(me) = opts.max_error {
        if !me.is_finite() || me < 0.0 {
            return Err(ScadError::GeometryError(format!(
                "simplify max_error must be finite and >= 0.0, got {me}"
            )));
        }
    }

    let orig_metrics = analyze_mesh(mesh);
    if mesh.is_empty() || orig_metrics.triangle_count <= 4 {
        let report = build_report(&orig_metrics, &orig_metrics, 0, 0, 0, 0.0);
        return Ok(SimplifyResult {
            mesh: mesh.clone(),
            report,
        });
    }

    let welded = weld_mesh(mesh);
    let base_tris = welded.triangles.len();
    let target_tris = match opts.target_triangles {
        Some(t) => t.max(4),
        None => ((base_tris as f64) * opts.target_ratio).round().max(4.0) as usize,
    };

    if base_tris <= target_tris {
        let simp_metrics = analyze_mesh(&welded);
        let report = build_report(&orig_metrics, &simp_metrics, 0, 0, 0, 0.0);
        return Ok(SimplifyResult {
            mesh: welded,
            report,
        });
    }

    let mut state = QemState::from_mesh(&welded, opts.preserve_boundary);

    // Seed initial candidate min-heap deterministically across all unique undirected edges.
    let mut unique_edges: BTreeSet<(usize, usize)> = BTreeSet::new();
    for &[i0, i1, i2] in &state.tris {
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            unique_edges.insert((a.min(b), a.max(b)));
        }
    }

    let mut heap: BinaryHeap<CollapseCandidate> = BinaryHeap::with_capacity(unique_edges.len());
    for (u, v) in unique_edges {
        if let Some(cand) = state.evaluate_candidate(u, v, opts) {
            heap.push(cand);
        }
    }

    let mut collapses_applied = 0usize;
    let mut collapses_rejected_topology = 0usize;
    let mut collapses_rejected_normal = 0usize;
    let mut max_applied_error = 0.0f64;

    while state.active_tris > target_tris {
        let Some(cand) = heap.pop() else {
            break;
        };

        // Lazy staleness check.
        let alive_u = state.vert_alive.get(cand.u).copied().unwrap_or(false);
        let alive_v = state.vert_alive.get(cand.v).copied().unwrap_or(false);
        let cur_ver_u = state.vert_version.get(cand.u).copied().unwrap_or(u32::MAX);
        let cur_ver_v = state.vert_version.get(cand.v).copied().unwrap_or(u32::MAX);
        if !alive_u || !alive_v || cur_ver_u != cand.ver_u || cur_ver_v != cand.ver_v {
            continue;
        }

        if let Some(max_err) = opts.max_error {
            if cand.quadric_error > max_err {
                break;
            }
        }

        // Re-validate strict topology + fresh exact placement at execution time (handles
        // 1-ring neighbor vertex shifts without stale volume/normal targets).
        let Some(topo) = state.check_topology(cand.u, cand.v) else {
            collapses_rejected_topology += 1;
            continue;
        };
        let Some(fresh) = state.evaluate_candidate(cand.u, cand.v, opts) else {
            collapses_rejected_normal += 1;
            continue;
        };
        if let Some(max_err) = opts.max_error {
            if fresh.quadric_error > max_err {
                if heap.peek().is_some_and(|nxt| nxt.priority < fresh.priority) {
                    heap.push(fresh);
                    continue;
                }
                break;
            }
        }
        if fresh.priority > cand.priority + 1e-9
            && heap.peek().is_some_and(|nxt| nxt.priority < fresh.priority)
        {
            heap.push(fresh);
            continue;
        }
        if !state.check_normals(
            cand.u,
            cand.v,
            topo.shared_tris,
            fresh.target_pos,
            opts.min_normal_dot,
        ) {
            collapses_rejected_normal += 1;
            continue;
        }

        state.apply_collapse(cand.u, cand.v, fresh.target_pos, &topo);
        collapses_applied += 1;
        if fresh.quadric_error > max_applied_error {
            max_applied_error = fresh.quadric_error;
        }

        // Re-evaluate edges incident to the merged vertex and its two opposite wing vertices.
        let mut dirty_edges: BTreeSet<(usize, usize)> = BTreeSet::new();
        for pivot in [cand.u, topo.w1, topo.w2] {
            if !state.vert_alive.get(pivot).copied().unwrap_or(false) {
                continue;
            }
            for nb in state.neighbors_of(pivot) {
                dirty_edges.insert((pivot.min(nb), pivot.max(nb)));
            }
        }
        for (a, b) in dirty_edges {
            if let Some(next_cand) = state.evaluate_candidate(a, b, opts) {
                heap.push(next_cand);
            }
        }
    }

    let simplified = state.to_mesh();
    let simp_metrics = analyze_mesh(&simplified);
    let report = build_report(
        &orig_metrics,
        &simp_metrics,
        collapses_applied,
        collapses_rejected_topology,
        collapses_rejected_normal,
        max_applied_error,
    );

    Ok(SimplifyResult {
        mesh: simplified,
        report,
    })
}

fn build_report(
    orig: &crate::mesh::MeshMetrics,
    simp: &crate::mesh::MeshMetrics,
    collapses_applied: usize,
    collapses_rejected_topology: usize,
    collapses_rejected_normal: usize,
    max_applied_error: f64,
) -> SimplifyReport {
    let achieved_ratio = if orig.triangle_count > 0 {
        (simp.triangle_count as f64) / (orig.triangle_count as f64)
    } else {
        1.0
    };
    let reduction_pct = ((1.0 - achieved_ratio) * 100.0).max(0.0);
    let volume_error_pct = if orig.volume > 1e-12 {
        ((simp.volume - orig.volume).abs() / orig.volume) * 100.0
    } else {
        0.0
    };
    SimplifyReport {
        original_vertices: orig.vertex_count,
        original_triangles: orig.triangle_count,
        original_volume: orig.volume,
        original_surface_area: orig.surface_area,
        original_watertight: orig.is_watertight,
        original_manifold: orig.is_manifold,
        original_euler: orig.euler_characteristic,
        simplified_vertices: simp.vertex_count,
        simplified_triangles: simp.triangle_count,
        simplified_volume: simp.volume,
        simplified_surface_area: simp.surface_area,
        simplified_watertight: simp.is_watertight,
        simplified_manifold: simp.is_manifold,
        simplified_euler: simp.euler_characteristic,
        achieved_ratio,
        reduction_pct,
        volume_error_pct,
        collapses_applied,
        collapses_rejected_topology,
        collapses_rejected_normal,
        max_applied_error,
    }
}
