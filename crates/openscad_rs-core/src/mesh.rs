use crate::math::{quantize_vec3, Aabb, Mat4, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// Indexed triangle mesh in 3D space (CCW winding viewed from outside).
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct TriangleMesh {
    pub vertices: Vec<Vec3>,
    pub triangles: Vec<[usize; 3]>,
    /// Optional per-triangle RGBA color (`[r, g, b, a]` in `0..=255`). Empty when uncolored.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub triangle_colors: Vec<Option<[u8; 4]>>,
}

/// Geometric and topological metrics of a [`TriangleMesh`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshMetrics {
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub edge_count: usize,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub signed_volume: f64,
    pub volume: f64,
    pub surface_area: f64,
    pub is_watertight: bool,
    pub is_manifold: bool,
    pub connected_components: usize,
    /// Total topological genus `g` satisfying `V - E + F = 2 * (C - g)` (or `2 * (1 - g)` for `C = 1`).
    pub genus: Option<i64>,
    pub boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub euler_characteristic: i64,
    pub all_vertices_finite: bool,
    pub is_outward_winding: bool,
}

impl TriangleMesh {
    pub fn empty() -> Self {
        Self {
            vertices: Vec::new(),
            triangles: Vec::new(),
            triangle_colors: Vec::new(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }

    /// Return true if at least one triangle carries an explicit RGBA color.
    pub fn has_colors(&self) -> bool {
        self.triangle_colors.iter().any(Option::is_some)
    }

    /// Look up the optional RGBA color of triangle `tri_idx`.
    pub fn color_of(&self, tri_idx: usize) -> Option<[u8; 4]> {
        self.triangle_colors.get(tri_idx).copied().flatten()
    }

    /// Apply an RGBA color to all triangles that do not already have an inner color set.
    pub fn apply_color(&mut self, rgba: [u8; 4]) {
        if self.triangles.is_empty() {
            return;
        }
        if self.triangle_colors.len() < self.triangles.len() {
            self.triangle_colors.resize(self.triangles.len(), None);
        }
        for slot in &mut self.triangle_colors {
            if slot.is_none() {
                *slot = Some(rgba);
            }
        }
    }

    pub fn aabb(&self) -> Aabb {
        let mut aabb = Aabb::empty();
        for tri in &self.triangles {
            for &idx in tri {
                if let Some(&v) = self.vertices.get(idx) {
                    aabb.expand_point(v);
                }
            }
        }
        aabb
    }

    /// Flip winding order of all triangles (inverting surface normals).
    pub fn invert(&mut self) {
        for tri in &mut self.triangles {
            tri.swap(1, 2);
        }
    }

    /// Transform all vertices by a 4x4 affine matrix, flipping winding when `det3 < 0`.
    pub fn transform(&mut self, mat: &Mat4) {
        for v in &mut self.vertices {
            *v = mat.transform_point(*v);
        }
        if mat.det3() < 0.0 {
            self.invert();
        }
    }

    /// Compute signed volume of the mesh.
    pub fn signed_volume(&self) -> f64 {
        let mut vol6 = 0.0;
        for &[i0, i1, i2] in &self.triangles {
            if let (Some(&a), Some(&b), Some(&c)) = (
                self.vertices.get(i0),
                self.vertices.get(i1),
                self.vertices.get(i2),
            ) {
                vol6 += a.dot(b.cross(c));
            }
        }
        vol6 / 6.0
    }
}

/// Concatenate two meshes without boolean splitting (exact when disjoint).
pub fn merge_meshes(mut a: TriangleMesh, b: TriangleMesh) -> TriangleMesh {
    if a.is_empty() {
        return b;
    }
    if b.is_empty() {
        return a;
    }
    let any_colors = a.has_colors() || b.has_colors();
    let a_tris = a.triangles.len();
    let b_tris = b.triangles.len();
    let offset = a.vertices.len();
    a.vertices.extend(b.vertices);
    a.triangles.reserve(b_tris);
    for [i0, i1, i2] in b.triangles {
        a.triangles.push([i0 + offset, i1 + offset, i2 + offset]);
    }
    if any_colors {
        a.triangle_colors.resize(a_tris, None);
        if b.triangle_colors.len() == b_tris {
            a.triangle_colors.extend(b.triangle_colors);
        } else {
            a.triangle_colors.resize(a_tris + b_tris, None);
        }
    }
    a
}

/// Merge multiple meshes directly (disjoint union fast path).
pub fn merge_many_meshes(meshes: Vec<TriangleMesh>) -> TriangleMesh {
    let total_verts: usize = meshes.iter().map(|m| m.vertices.len()).sum();
    let total_tris: usize = meshes.iter().map(|m| m.triangles.len()).sum();
    let any_colors = meshes.iter().any(TriangleMesh::has_colors);
    let mut vertices = Vec::with_capacity(total_verts);
    let mut triangles = Vec::with_capacity(total_tris);
    let mut triangle_colors = if any_colors {
        Vec::with_capacity(total_tris)
    } else {
        Vec::new()
    };
    for m in meshes {
        if m.is_empty() {
            continue;
        }
        let offset = vertices.len();
        let m_tris = m.triangles.len();
        vertices.extend(m.vertices);
        for [i0, i1, i2] in m.triangles {
            triangles.push([i0 + offset, i1 + offset, i2 + offset]);
        }
        if any_colors {
            if m.triangle_colors.len() == m_tris {
                triangle_colors.extend(m.triangle_colors);
            } else {
                triangle_colors.resize(triangles.len(), None);
            }
        }
    }
    TriangleMesh {
        vertices,
        triangles,
        triangle_colors,
    }
}

/// Weld coincident vertices deterministically and remove degenerate triangles.
pub fn weld_mesh(mesh: &TriangleMesh) -> TriangleMesh {
    let mut key_to_idx: BTreeMap<(i64, i64, i64), usize> = BTreeMap::new();
    let mut new_verts: Vec<Vec3> = Vec::with_capacity(mesh.vertices.len());
    let mut remap: Vec<usize> = Vec::with_capacity(mesh.vertices.len());

    for &v in &mesh.vertices {
        let key = quantize_vec3(v);
        if let Some(&idx) = key_to_idx.get(&key) {
            remap.push(idx);
        } else {
            let idx = new_verts.len();
            key_to_idx.insert(key, idx);
            new_verts.push(v);
            remap.push(idx);
        }
    }

    let keep_colors = mesh.has_colors();
    let mut new_tris: Vec<[usize; 3]> = Vec::with_capacity(mesh.triangles.len());
    let mut new_colors: Vec<Option<[u8; 4]>> = if keep_colors {
        Vec::with_capacity(mesh.triangles.len())
    } else {
        Vec::new()
    };
    for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        let (Some(&n0), Some(&n1), Some(&n2)) = (remap.get(i0), remap.get(i1), remap.get(i2))
        else {
            continue;
        };
        if n0 == n1 || n1 == n2 || n2 == n0 {
            continue;
        }
        if let (Some(&a), Some(&b), Some(&c)) =
            (new_verts.get(n0), new_verts.get(n1), new_verts.get(n2))
        {
            if (b - a).cross(c - a).length_sq() > 1e-18 {
                new_tris.push([n0, n1, n2]);
                if keep_colors {
                    new_colors.push(mesh.color_of(ti));
                }
            }
        }
    }

    // Compact unused vertices deterministically
    compact_mesh(&TriangleMesh {
        vertices: new_verts,
        triangles: new_tris,
        triangle_colors: new_colors,
    })
}

/// Remove unreferenced vertices while preserving deterministic order.
pub fn compact_mesh(mesh: &TriangleMesh) -> TriangleMesh {
    let mut remap: BTreeMap<usize, usize> = BTreeMap::new();
    let mut vertices = Vec::new();
    let mut triangles = Vec::with_capacity(mesh.triangles.len());
    let keep_colors = mesh.has_colors();
    let mut triangle_colors = if keep_colors {
        Vec::with_capacity(mesh.triangles.len())
    } else {
        Vec::new()
    };

    for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        let (Some(&v0), Some(&v1), Some(&v2)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };
        let n0 = *remap.entry(i0).or_insert_with(|| {
            let idx = vertices.len();
            vertices.push(v0);
            idx
        });
        let n1 = *remap.entry(i1).or_insert_with(|| {
            let idx = vertices.len();
            vertices.push(v1);
            idx
        });
        let n2 = *remap.entry(i2).or_insert_with(|| {
            let idx = vertices.len();
            vertices.push(v2);
            idx
        });
        triangles.push([n0, n1, n2]);
        if keep_colors {
            triangle_colors.push(mesh.color_of(ti));
        }
    }

    TriangleMesh {
        vertices,
        triangles,
        triangle_colors,
    }
}

/// Resolve T-junctions on unmatched half-edges so BSP outputs become watertight 2-manifolds.
pub fn fix_t_junctions(mesh: TriangleMesh) -> TriangleMesh {
    let mut current = weld_mesh(&mesh);
    if current.is_empty() {
        return current;
    }

    const MAX_PASSES: usize = 8;
    const DIST_SQ_EPS: f64 = 1e-9;
    const T_EPS: f64 = 1e-5;

    for _ in 0..MAX_PASSES {
        let mut half_edges: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for &[i0, i1, i2] in &current.triangles {
            *half_edges.entry((i0, i1)).or_insert(0) += 1;
            *half_edges.entry((i1, i2)).or_insert(0) += 1;
            *half_edges.entry((i2, i0)).or_insert(0) += 1;
        }

        let mut unmatched_edges: BTreeSet<(usize, usize)> = BTreeSet::new();
        let mut candidate_verts: BTreeSet<usize> = BTreeSet::new();
        for (&(u, v), &cnt) in &half_edges {
            let twin = half_edges.get(&(v, u)).copied().unwrap_or(0);
            if cnt != twin {
                unmatched_edges.insert((u, v));
                candidate_verts.insert(u);
                candidate_verts.insert(v);
            }
        }

        if unmatched_edges.is_empty() {
            break;
        }

        let keep_colors = current.has_colors();
        // Sort candidate vertices by X so each unmatched edge only scans vertices within its X span.
        let mut cand_by_x: Vec<(f64, usize)> = candidate_verts
            .into_iter()
            .filter_map(|w| current.vertices.get(w).map(|p| (p.0, w)))
            .collect();
        cand_by_x.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        const BOUND_EPS: f64 = 1e-4;
        let mut next_tris: Vec<[usize; 3]> = Vec::with_capacity(current.triangles.len());
        let mut next_colors: Vec<Option<[u8; 4]>> = if keep_colors {
            Vec::with_capacity(current.triangles.len())
        } else {
            Vec::new()
        };
        let mut did_split = false;

        for (ti, &[i0, i1, i2]) in current.triangles.iter().enumerate() {
            let tri_color = if keep_colors {
                current.color_of(ti)
            } else {
                None
            };
            let edges = [(i0, i1, i2), (i1, i2, i0), (i2, i0, i1)];
            let mut split_done = false;

            for &(u, v, opp) in &edges {
                if !unmatched_edges.contains(&(u, v)) {
                    continue;
                }
                let (Some(&pu), Some(&pv)) = (current.vertices.get(u), current.vertices.get(v))
                else {
                    continue;
                };
                let ab = pv - pu;
                let len_sq = ab.length_sq();
                if len_sq <= 1e-18 {
                    continue;
                }

                let min_x = pu.0.min(pv.0) - BOUND_EPS;
                let max_x = pu.0.max(pv.0) + BOUND_EPS;
                let min_y = pu.1.min(pv.1) - BOUND_EPS;
                let max_y = pu.1.max(pv.1) + BOUND_EPS;
                let min_z = pu.2.min(pv.2) - BOUND_EPS;
                let max_z = pu.2.max(pv.2) + BOUND_EPS;

                let lo = cand_by_x.partition_point(|&(x, _)| x < min_x);
                let mut splits: Vec<(f64, usize)> = Vec::new();
                for &(wx, w) in cand_by_x.get(lo..).unwrap_or(&[]) {
                    if wx > max_x {
                        break;
                    }
                    if w == u || w == v || w == opp {
                        continue;
                    }
                    let Some(&pw) = current.vertices.get(w) else {
                        continue;
                    };
                    if pw.1 < min_y || pw.1 > max_y || pw.2 < min_z || pw.2 > max_z {
                        continue;
                    }
                    let t = (pw - pu).dot(ab) / len_sq;
                    if t > T_EPS && t < 1.0 - T_EPS {
                        let proj = pu + ab.scale(t);
                        if (pw - proj).length_sq() < DIST_SQ_EPS {
                            splits.push((t, w));
                        }
                    }
                }

                if !splits.is_empty() {
                    splits.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
                    let mut prev = u;
                    for (_, w) in splits {
                        if prev != w && w != opp && prev != opp {
                            next_tris.push([prev, w, opp]);
                            if keep_colors {
                                next_colors.push(tri_color);
                            }
                            prev = w;
                        }
                    }
                    if prev != v && v != opp && prev != opp {
                        next_tris.push([prev, v, opp]);
                        if keep_colors {
                            next_colors.push(tri_color);
                        }
                    }
                    did_split = true;
                    split_done = true;
                    break;
                }
            }

            if !split_done {
                next_tris.push([i0, i1, i2]);
                if keep_colors {
                    next_colors.push(tri_color);
                }
            }
        }

        current.triangles = next_tris;
        current.triangle_colors = next_colors;
        if !did_split {
            break;
        }
    }

    compact_mesh(&current)
}

#[inline]
fn canonical_tri_indices(a: usize, b: usize, c: usize) -> [usize; 3] {
    if a <= b && a <= c {
        [a, b, c]
    } else if b <= a && b <= c {
        [b, c, a]
    } else {
        [c, a, b]
    }
}

/// Strict deterministic mesh self-healing pass:
/// 1. Drops non-finite and degenerate zero-area triangles, welds coincident vertices.
/// 2. Deduplicates identical triangles and cancels opposite-winding zero-volume fins.
/// 3. Resolves T-junctions on unmatched half-edges.
/// 4. Propagates consistent winding across each edge-connected component and enforces
///    positive outward orientation (`signed_volume > 0`) per closed shell.
/// 5. Caps simple open boundary loops (3..=64 edges) via Newell-plane 2D ear-clipping.
pub fn heal_mesh(mesh: TriangleMesh) -> TriangleMesh {
    if mesh.is_empty() {
        return TriangleMesh::empty();
    }

    // 1. Filter finite vertices & valid triangles, then weld.
    let keep_colors = mesh.has_colors();
    let mut clean_tris = Vec::with_capacity(mesh.triangles.len());
    let mut clean_colors = if keep_colors {
        Vec::with_capacity(mesh.triangles.len())
    } else {
        Vec::new()
    };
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
        if (b - a).cross(c - a).length_sq() > 1e-18 {
            clean_tris.push([i0, i1, i2]);
            if keep_colors {
                clean_colors.push(mesh.color_of(ti));
            }
        }
    }

    let mut current = weld_mesh(&TriangleMesh {
        vertices: mesh.vertices,
        triangles: clean_tris,
        triangle_colors: clean_colors,
    });
    if current.is_empty() {
        return current;
    }

    // 2. Deduplicate identical triangles & cancel exact opposite-winding pairs.
    let keep_colors = current.has_colors();
    let mut tri_counts: BTreeMap<[usize; 3], (usize, Option<[u8; 4]>)> = BTreeMap::new();
    let mut tri_order: Vec<[usize; 3]> = Vec::with_capacity(current.triangles.len());
    for (ti, &[a, b, c]) in current.triangles.iter().enumerate() {
        let key = canonical_tri_indices(a, b, c);
        let rev = canonical_tri_indices(a, c, b);
        if let Some(entry) = tri_counts.get_mut(&rev) {
            if entry.0 > 1 {
                entry.0 -= 1;
            } else {
                tri_counts.remove(&rev);
            }
        } else {
            let color = if keep_colors {
                current.color_of(ti)
            } else {
                None
            };
            let entry = tri_counts.entry(key).or_insert_with(|| {
                tri_order.push(key);
                (0, color)
            });
            // Keep at most one copy of identical coplanar triangles.
            entry.0 = 1;
        }
    }

    let mut dedup_tris = Vec::with_capacity(tri_counts.len());
    let mut dedup_colors = if keep_colors {
        Vec::with_capacity(tri_counts.len())
    } else {
        Vec::new()
    };
    for key in tri_order {
        if let Some((cnt, color)) = tri_counts.remove(&key) {
            if cnt > 0 {
                dedup_tris.push(key);
                if keep_colors {
                    dedup_colors.push(color);
                }
            }
        }
    }
    current.triangles = dedup_tris;
    current.triangle_colors = dedup_colors;

    if current.is_empty() {
        return TriangleMesh::empty();
    }

    // 3. Resolve T-junctions if any unmatched half-edges exist.
    current = fix_t_junctions(current);

    // 4. Consistent per-component BFS winding + positive outward shell orientation.
    orient_components_outward(&mut current);

    // 5. Attempt hole-loop stitching only if open boundary edges remain.
    stitch_small_holes(&mut current);

    // Re-orient if stitching added faces and closed a shell.
    orient_components_outward(&mut current);

    compact_mesh(&current)
}

fn orient_components_outward(mesh: &mut TriangleMesh) {
    let f_count = mesh.triangles.len();
    if f_count == 0 {
        return;
    }

    // Map each undirected edge (min, max) -> list of (tri_idx, directed_from_min_to_max).
    let mut edge_faces: BTreeMap<(usize, usize), Vec<(usize, bool)>> = BTreeMap::new();
    for (ti, &[a, b, c]) in mesh.triangles.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let key = (u.min(v), u.max(v));
            let fwd = u < v;
            edge_faces.entry(key).or_default().push((ti, fwd));
        }
    }

    // Build adjacency across manifold edges (edges shared by exactly 2 faces).
    let mut adj: Vec<Vec<(usize, bool)>> = vec![Vec::new(); f_count];
    for faces in edge_faces.values() {
        if faces.len() == 2 {
            if let (Some(&(t0, d0)), Some(&(t1, d1))) = (faces.first(), faces.get(1)) {
                if t0 != t1 {
                    // Consistent orientation requires opposite directions (d0 != d1).
                    let needs_flip_rel = d0 == d1;
                    if let Some(l0) = adj.get_mut(t0) {
                        l0.push((t1, needs_flip_rel));
                    }
                    if let Some(l1) = adj.get_mut(t1) {
                        l1.push((t0, needs_flip_rel));
                    }
                }
            }
        }
    }

    let mut visited = vec![false; f_count];
    let mut flip_flag = vec![false; f_count];

    for start in 0..f_count {
        if visited.get(start).copied().unwrap_or(true) {
            continue;
        }
        let mut comp = Vec::new();
        let mut queue = vec![start];
        if let Some(v) = visited.get_mut(start) {
            *v = true;
        }
        let mut head = 0usize;
        while head < queue.len() {
            let Some(&u) = queue.get(head) else {
                break;
            };
            head += 1;
            comp.push(u);
            let u_flipped = flip_flag.get(u).copied().unwrap_or(false);
            if let Some(neighbors) = adj.get(u) {
                for &(nb, same_dir) in neighbors {
                    if !visited.get(nb).copied().unwrap_or(true) {
                        if let Some(v) = visited.get_mut(nb) {
                            *v = true;
                        }
                        if let Some(fl) = flip_flag.get_mut(nb) {
                            *fl = u_flipped ^ same_dir;
                        }
                        queue.push(nb);
                    }
                }
            }
        }

        // Apply relative flips inside the component.
        for &ti in &comp {
            if flip_flag.get(ti).copied().unwrap_or(false) {
                if let Some(tri) = mesh.triangles.get_mut(ti) {
                    tri.swap(1, 2);
                }
            }
        }

        // Check component signed volume; if negative, invert the entire component.
        let mut vol6 = 0.0;
        for &ti in &comp {
            if let Some(&[i0, i1, i2]) = mesh.triangles.get(ti) {
                if let (Some(&a), Some(&b), Some(&c)) = (
                    mesh.vertices.get(i0),
                    mesh.vertices.get(i1),
                    mesh.vertices.get(i2),
                ) {
                    vol6 += a.dot(b.cross(c));
                }
            }
        }
        if vol6 < -1e-12 {
            for &ti in &comp {
                if let Some(tri) = mesh.triangles.get_mut(ti) {
                    tri.swap(1, 2);
                }
            }
        }
    }
}

fn stitch_small_holes(mesh: &mut TriangleMesh) {
    let mut half_edges: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for &[i0, i1, i2] in &mesh.triangles {
        *half_edges.entry((i0, i1)).or_insert(0) += 1;
        *half_edges.entry((i1, i2)).or_insert(0) += 1;
        *half_edges.entry((i2, i0)).or_insert(0) += 1;
    }

    // Missing twin half-edges: if (u -> v) exists once and (v -> u) does not exist,
    // the hole-cap polygon must traverse (v -> u).
    let mut next_map: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (&(u, v), &cnt) in &half_edges {
        if cnt == 1 && half_edges.get(&(v, u)).copied().unwrap_or(0) == 0 {
            next_map.entry(v).or_default().push(u);
        }
    }
    if next_map.is_empty() {
        return;
    }

    let mut used_edges: BTreeSet<(usize, usize)> = BTreeSet::new();
    let keep_colors = mesh.has_colors();
    let start_nodes: Vec<usize> = next_map.keys().copied().collect();

    for start in start_nodes {
        let Some(outs) = next_map.get(&start) else {
            continue;
        };
        if outs.len() != 1 {
            continue;
        }
        let Some(&first_next) = outs.first() else {
            continue;
        };
        if used_edges.contains(&(start, first_next)) {
            continue;
        }

        let mut loop_verts = vec![start];
        let mut curr = first_next;
        used_edges.insert((start, curr));
        let mut closed = false;

        while loop_verts.len() <= 64 {
            if curr == start {
                closed = true;
                break;
            }
            loop_verts.push(curr);
            let Some(c_outs) = next_map.get(&curr) else {
                break;
            };
            if c_outs.len() != 1 {
                break;
            }
            let Some(&nxt) = c_outs.first() else {
                break;
            };
            if !used_edges.insert((curr, nxt)) {
                break;
            }
            curr = nxt;
        }

        if !closed || loop_verts.len() < 3 || loop_verts.len() > 64 {
            continue;
        }

        if loop_verts.len() == 3 {
            if let (Some(&a), Some(&b), Some(&c)) =
                (loop_verts.first(), loop_verts.get(1), loop_verts.get(2))
            {
                if a != b && b != c && c != a {
                    mesh.triangles.push([a, b, c]);
                    if keep_colors {
                        mesh.triangle_colors.push(None);
                    }
                }
            }
        } else {
            // Newell projection + 2D ear-clipping for planar/nearly-planar hole loops.
            let n = loop_verts.len();
            let mut normal = Vec3::ZERO;
            for i in 0..n {
                if let (Some(&i0), Some(&i1)) = (loop_verts.get(i), loop_verts.get((i + 1) % n)) {
                    if let (Some(&p0), Some(&p1)) = (mesh.vertices.get(i0), mesh.vertices.get(i1)) {
                        normal.0 += (p0.1 - p1.1) * (p0.2 + p1.2);
                        normal.1 += (p0.2 - p1.2) * (p0.0 + p1.0);
                        normal.2 += (p0.0 - p1.0) * (p0.1 + p1.1);
                    }
                }
            }
            if let Some(un) = normal.normalize() {
                let ref_axis = if un.0.abs() < 0.9 {
                    Vec3(1.0, 0.0, 0.0)
                } else {
                    Vec3(0.0, 1.0, 0.0)
                };
                if let Some(u_axis) = un.cross(ref_axis).normalize() {
                    let v_axis = un.cross(u_axis);
                    let mut pts_2d = Vec::with_capacity(n);
                    for &idx in &loop_verts {
                        if let Some(&p) = mesh.vertices.get(idx) {
                            pts_2d.push(crate::math::Vec2(p.dot(u_axis), p.dot(v_axis)));
                        }
                    }
                    if pts_2d.len() == n {
                        let tris = crate::extrude::triangulate_polygon_2d(&pts_2d, &[]);
                        for [a, b, c] in tris {
                            if let (Some(&ia), Some(&ib), Some(&ic)) =
                                (loop_verts.get(a), loop_verts.get(b), loop_verts.get(c))
                            {
                                if let (Some(&pa), Some(&pb), Some(&pc)) = (
                                    mesh.vertices.get(ia),
                                    mesh.vertices.get(ib),
                                    mesh.vertices.get(ic),
                                ) {
                                    if (pb - pa).cross(pc - pa).dot(un) < 0.0 {
                                        mesh.triangles.push([ia, ic, ib]);
                                    } else {
                                        mesh.triangles.push([ia, ib, ic]);
                                    }
                                    if keep_colors {
                                        mesh.triangle_colors.push(None);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Analyze geometric and topological metrics of a triangle mesh.
pub fn analyze_mesh(mesh: &TriangleMesh) -> MeshMetrics {
    let all_vertices_finite = mesh.vertices.iter().all(|v| v.is_finite());
    if mesh.triangles.is_empty() {
        return MeshMetrics {
            vertex_count: 0,
            triangle_count: 0,
            edge_count: 0,
            bbox_min: [0.0; 3],
            bbox_max: [0.0; 3],
            signed_volume: 0.0,
            volume: 0.0,
            surface_area: 0.0,
            is_watertight: false,
            is_manifold: false,
            connected_components: 0,
            genus: None,
            boundary_edges: 0,
            non_manifold_edges: 0,
            euler_characteristic: 0,
            all_vertices_finite,
            is_outward_winding: false,
        };
    }

    let mut aabb = Aabb::empty();
    let mut vol6 = 0.0;
    let mut area = 0.0;
    let mut used_verts: BTreeSet<usize> = BTreeSet::new();
    let mut undirected_edges: BTreeSet<(usize, usize)> = BTreeSet::new();
    let mut half_edges: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut edge_to_tris: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    let mut valid_tris: Vec<[usize; 3]> = Vec::with_capacity(mesh.triangles.len());

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };
        let ti = valid_tris.len();
        valid_tris.push([i0, i1, i2]);
        aabb.expand_point(a);
        aabb.expand_point(b);
        aabb.expand_point(c);

        used_verts.insert(i0);
        used_verts.insert(i1);
        used_verts.insert(i2);

        vol6 += a.dot(b.cross(c));
        area += 0.5 * (b - a).cross(c - a).length();

        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            let ukey = (u.min(v), u.max(v));
            undirected_edges.insert(ukey);
            *half_edges.entry((u, v)).or_insert(0) += 1;
            edge_to_tris.entry(ukey).or_default().push(ti);
        }
    }

    let mut boundary_edges = 0usize;
    let mut non_manifold_edges = 0usize;
    for &(u, v) in &undirected_edges {
        let fwd = half_edges.get(&(u, v)).copied().unwrap_or(0);
        let rev = half_edges.get(&(v, u)).copied().unwrap_or(0);
        let total = fwd + rev;
        if total == 1 {
            boundary_edges += 1;
        } else if fwd != 1 || rev != 1 {
            non_manifold_edges += 1;
        }
    }

    let f_count = valid_tris.len();
    let is_watertight = f_count > 0 && boundary_edges == 0 && non_manifold_edges == 0;

    // Count edge-connected components via deterministic BFS.
    let mut visited = vec![false; f_count];
    let mut connected_components = 0usize;
    for start in 0..f_count {
        if visited.get(start).copied().unwrap_or(true) {
            continue;
        }
        connected_components += 1;
        let mut queue = vec![start];
        if let Some(v) = visited.get_mut(start) {
            *v = true;
        }
        let mut head = 0usize;
        while head < queue.len() {
            let Some(&ti) = queue.get(head) else {
                break;
            };
            head += 1;
            if let Some(&[i0, i1, i2]) = valid_tris.get(ti) {
                for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
                    let ukey = (u.min(v), u.max(v));
                    if let Some(neighbors) = edge_to_tris.get(&ukey) {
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

    // Verify vertex-link 2-manifoldness when edge-watertight: each vertex's incident faces
    // must form a single closed fan cycle (no pinch vertices joining two shells at one point).
    let is_manifold = if is_watertight {
        let mut vert_next: BTreeMap<usize, BTreeMap<usize, usize>> = BTreeMap::new();
        let mut vert_deg: BTreeMap<usize, usize> = BTreeMap::new();
        for &[i0, i1, i2] in &valid_tris {
            // Around vertex i0, triangle [i0, i1, i2] links outgoing edge i1 -> i2.
            vert_next.entry(i0).or_default().insert(i1, i2);
            *vert_deg.entry(i0).or_insert(0) += 1;
            vert_next.entry(i1).or_default().insert(i2, i0);
            *vert_deg.entry(i1).or_insert(0) += 1;
            vert_next.entry(i2).or_default().insert(i0, i1);
            *vert_deg.entry(i2).or_insert(0) += 1;
        }
        let mut all_fans_single_cycle = true;
        for (v, next_map) in &vert_next {
            let deg = vert_deg.get(v).copied().unwrap_or(0);
            if next_map.len() != deg || deg < 3 {
                all_fans_single_cycle = false;
                break;
            }
            let Some(&first) = next_map.keys().next() else {
                all_fans_single_cycle = false;
                break;
            };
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
                all_fans_single_cycle = false;
                break;
            }
        }
        all_fans_single_cycle
    } else {
        false
    };

    let v_count = used_verts.len();
    let e_count = undirected_edges.len();
    let signed_volume = vol6 / 6.0;
    let euler_characteristic = (v_count as i64) - (e_count as i64) + (f_count as i64);

    // Euler-Poincare relation for C closed oriented 2-manifold components:
    //   V - E + F = 2 * C - 2 * g  =>  g = (2 * C - chi) / 2
    let genus = if is_manifold && connected_components > 0 {
        let two_g = 2 * (connected_components as i64) - euler_characteristic;
        if two_g >= 0 && two_g % 2 == 0 {
            Some(two_g / 2)
        } else {
            None
        }
    } else {
        None
    };

    let (bbox_min, bbox_max) = if aabb.is_empty() {
        ([0.0; 3], [0.0; 3])
    } else {
        (aabb.min, aabb.max)
    };

    MeshMetrics {
        vertex_count: v_count,
        triangle_count: f_count,
        edge_count: e_count,
        bbox_min,
        bbox_max,
        signed_volume,
        volume: signed_volume.abs(),
        surface_area: area,
        is_watertight,
        is_manifold,
        connected_components,
        genus,
        boundary_edges,
        non_manifold_edges,
        euler_characteristic,
        all_vertices_finite,
        is_outward_winding: f_count > 0 && signed_volume > 0.0 && signed_volume.is_finite(),
    }
}
