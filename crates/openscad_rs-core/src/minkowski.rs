use crate::csg::csg_union_many;
use crate::geom2d::union_2d_polygons;
use crate::hull::{convex_hull_2d, convex_hull_3d};
use crate::math::{quantize_vec3, Vec2, Vec3};
use crate::mesh::TriangleMesh;
use crate::primitives::{Geometry2D, Polygon2D};
use std::collections::{BTreeMap, BTreeSet};

/// Split a [`TriangleMesh`] into its topological connected components.
///
/// Used by `minkowski()` so multi-part / disjoint operands distribute cleanly over union:
/// `(A_1 ∪ A_2) ⊕ B = (A_1 ⊕ B) ∪ (A_2 ⊕ B)`.
pub fn split_connected_components(mesh: &TriangleMesh) -> Vec<TriangleMesh> {
    if mesh.is_empty() {
        return Vec::new();
    }
    let n_verts = mesh.vertices.len();
    let mut vert_to_tris: Vec<Vec<usize>> = vec![Vec::new(); n_verts];
    for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        for idx in [i0, i1, i2] {
            if let Some(list) = vert_to_tris.get_mut(idx) {
                list.push(ti);
            }
        }
    }

    let n_tris = mesh.triangles.len();
    let mut visited = vec![false; n_tris];
    let mut components = Vec::new();

    for start in 0..n_tris {
        if visited.get(start).copied().unwrap_or(true) {
            continue;
        }
        let mut queue = vec![start];
        if let Some(slot) = visited.get_mut(start) {
            *slot = true;
        }
        let mut comp_tris = Vec::new();
        let mut head = 0usize;
        while head < queue.len() {
            let Some(&ti) = queue.get(head) else {
                break;
            };
            head += 1;
            comp_tris.push(ti);
            if let Some(&[i0, i1, i2]) = mesh.triangles.get(ti) {
                for v in [i0, i1, i2] {
                    if let Some(neighbors) = vert_to_tris.get(v) {
                        for &nti in neighbors {
                            if !visited.get(nti).copied().unwrap_or(true) {
                                if let Some(slot) = visited.get_mut(nti) {
                                    *slot = true;
                                }
                                queue.push(nti);
                            }
                        }
                    }
                }
            }
        }
        if comp_tris.len() == n_tris {
            return vec![mesh.clone()];
        }
        comp_tris.sort_unstable();
        let mut remap: BTreeMap<usize, usize> = BTreeMap::new();
        let mut verts = Vec::new();
        let mut tris = Vec::with_capacity(comp_tris.len());
        let mut colors = Vec::new();
        let has_colors = mesh.triangle_colors.len() == mesh.triangles.len();
        for ti in comp_tris {
            if let Some(&[i0, i1, i2]) = mesh.triangles.get(ti) {
                let (Some(&v0), Some(&v1), Some(&v2)) = (
                    mesh.vertices.get(i0),
                    mesh.vertices.get(i1),
                    mesh.vertices.get(i2),
                ) else {
                    continue;
                };
                let n0 = *remap.entry(i0).or_insert_with(|| {
                    let id = verts.len();
                    verts.push(v0);
                    id
                });
                let n1 = *remap.entry(i1).or_insert_with(|| {
                    let id = verts.len();
                    verts.push(v1);
                    id
                });
                let n2 = *remap.entry(i2).or_insert_with(|| {
                    let id = verts.len();
                    verts.push(v2);
                    id
                });
                tris.push([n0, n1, n2]);
                if has_colors {
                    colors.push(mesh.triangle_colors.get(ti).copied().flatten());
                }
            }
        }
        components.push(TriangleMesh {
            vertices: verts,
            triangles: tris,
            triangle_colors: colors,
        });
    }

    components
}

fn unique_vertices_3d(mesh: &TriangleMesh) -> Vec<Vec3> {
    let mut seen: BTreeMap<(i64, i64, i64), Vec3> = BTreeMap::new();
    for &[i0, i1, i2] in &mesh.triangles {
        for idx in [i0, i1, i2] {
            if let Some(&v) = mesh.vertices.get(idx) {
                if v.is_finite() {
                    seen.entry(quantize_vec3(v)).or_insert(v);
                }
            }
        }
    }
    if seen.is_empty() {
        for &v in &mesh.vertices {
            if v.is_finite() {
                seen.entry(quantize_vec3(v)).or_insert(v);
            }
        }
    }
    seen.into_values().collect()
}

/// Minkowski sum of two convex 3D meshes via pairwise vertex sum + deterministic 3D Quickhull.
fn minkowski_pair_convex_3d(a: &TriangleMesh, b: &TriangleMesh) -> TriangleMesh {
    let va = unique_vertices_3d(a);
    let vb = unique_vertices_3d(b);
    if va.is_empty() || vb.is_empty() {
        return TriangleMesh::empty();
    }

    // Prune interior points only when pairwise cloud would be large.
    let product = va.len().saturating_mul(vb.len());
    let hull_a_verts = if product > 2048 && va.len() > 24 {
        let ha = convex_hull_3d(std::slice::from_ref(a));
        if ha.is_empty() {
            va
        } else {
            unique_vertices_3d(&ha)
        }
    } else {
        va
    };
    let hull_b_verts = if product > 2048 && vb.len() > 24 {
        let hb = convex_hull_3d(std::slice::from_ref(b));
        if hb.is_empty() {
            vb
        } else {
            unique_vertices_3d(&hb)
        }
    } else {
        vb
    };

    let mut sum_pts = Vec::with_capacity(hull_a_verts.len().saturating_mul(hull_b_verts.len()));
    let mut seen: BTreeSet<(i64, i64, i64)> = BTreeSet::new();
    for &pa in &hull_a_verts {
        for &pb in &hull_b_verts {
            let s = pa + pb;
            if seen.insert(quantize_vec3(s)) {
                sum_pts.push(s);
            }
        }
    }

    let cloud = TriangleMesh {
        vertices: sum_pts,
        triangles: Vec::new(),
        triangle_colors: Vec::new(),
    };
    convex_hull_3d(&[cloud])
}

/// Compute the 3D Minkowski sum across a sequence of operand groups.
///
/// Each operand is represented as a list of convex/component sub-meshes so unions distribute
/// cleanly: `(A_1 ∪ A_2) ⊕ B = (A_1 ⊕ B) ∪ (A_2 ⊕ B)`.
pub fn minkowski_3d(operands: &[Vec<TriangleMesh>]) -> TriangleMesh {
    let mut non_empty: Vec<Vec<TriangleMesh>> = Vec::new();
    for group in operands {
        let mut parts = Vec::new();
        for m in group {
            if !m.is_empty() {
                parts.extend(split_connected_components(m));
            }
        }
        if !parts.is_empty() {
            non_empty.push(parts);
        }
    }

    if non_empty.is_empty() {
        return TriangleMesh::empty();
    }
    if non_empty.len() == 1 {
        return csg_union_many(non_empty.into_iter().next().unwrap_or_default());
    }

    let mut iter = non_empty.into_iter();
    let mut acc_parts = iter.next().unwrap_or_default();

    for next_parts in iter {
        let mut combined = Vec::with_capacity(acc_parts.len().saturating_mul(next_parts.len()));
        for a in &acc_parts {
            for b in &next_parts {
                let s = minkowski_pair_convex_3d(a, b);
                if !s.is_empty() {
                    combined.push(s);
                }
            }
        }
        acc_parts = combined;
        if acc_parts.is_empty() {
            return TriangleMesh::empty();
        }
    }

    csg_union_many(acc_parts)
}

/// Compute the 2D Minkowski sum across a sequence of 2D geometries.
pub fn minkowski_2d(operands: &[Geometry2D]) -> Geometry2D {
    let non_empty: Vec<&Geometry2D> = operands.iter().filter(|g| !g.is_empty()).collect();
    let mut iter = non_empty.into_iter();
    let Some(first) = iter.next() else {
        return Geometry2D::empty();
    };
    let mut acc = first.clone();
    for next in iter {
        let mut out_polys = Vec::new();
        for pa in &acc.polygons {
            for pb in &next.polygons {
                let mut pts: Vec<Vec2> =
                    Vec::with_capacity(pa.outer.len().saturating_mul(pb.outer.len()));
                for &va in &pa.outer {
                    for &vb in &pb.outer {
                        pts.push(Vec2(va.0 + vb.0, va.1 + vb.1));
                    }
                }
                let hull = convex_hull_2d(&[Geometry2D {
                    polygons: vec![Polygon2D {
                        outer: pts,
                        holes: Vec::new(),
                    }],
                }]);
                out_polys.extend(hull.polygons);
            }
        }
        let merged = Geometry2D {
            polygons: out_polys,
        };
        acc = if merged.polygons.len() > 1 {
            union_2d_polygons(&merged)
        } else {
            merged
        };
        if acc.is_empty() {
            return Geometry2D::empty();
        }
    }
    acc
}
