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
        let cand_list: Vec<usize> = candidate_verts.into_iter().collect();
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

                let mut splits: Vec<(f64, usize)> = Vec::new();
                for &w in &cand_list {
                    if w == u || w == v || w == opp {
                        continue;
                    }
                    let Some(&pw) = current.vertices.get(w) else {
                        continue;
                    };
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
    let mut valid_tris = 0usize;

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };
        valid_tris += 1;
        aabb.expand_point(a);
        aabb.expand_point(b);
        aabb.expand_point(c);

        used_verts.insert(i0);
        used_verts.insert(i1);
        used_verts.insert(i2);

        vol6 += a.dot(b.cross(c));
        area += 0.5 * (b - a).cross(c - a).length();

        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            undirected_edges.insert((u.min(v), u.max(v)));
            *half_edges.entry((u, v)).or_insert(0) += 1;
        }
    }

    let is_watertight = valid_tris > 0
        && half_edges
            .iter()
            .all(|(&(u, v), &cnt)| cnt == 1 && half_edges.get(&(v, u)).copied() == Some(1));

    let v_count = used_verts.len();
    let e_count = undirected_edges.len();
    let f_count = valid_tris;
    let signed_volume = vol6 / 6.0;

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
        euler_characteristic: (v_count as i64) - (e_count as i64) + (f_count as i64),
        all_vertices_finite,
        is_outward_winding: valid_tris > 0 && signed_volume > 0.0 && signed_volume.is_finite(),
    }
}
