use crate::csg::{csg_intersection, csg_union_many};
use crate::extrude::triangulate_polygon_2d;
use crate::geom2d::union_2d_polygons;
use crate::hull::{convex_hull_2d, convex_hull_3d};
use crate::math::{quantize_vec3, Aabb, Mat4, Vec2, Vec3};
use crate::mesh::TriangleMesh;
use crate::primitives::{make_box, ring_signed_area, Geometry2D, Polygon2D};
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

/// Return true if a closed 2D ring is strictly CCW-convex (no reflex turns).
fn is_ring_convex_ccw(ring: &[Vec2]) -> bool {
    let n = ring.len();
    if n < 3 {
        return false;
    }
    if ring_signed_area(ring) <= 1e-12 {
        return false;
    }
    for i in 0..n {
        let (Some(&a), Some(&b), Some(&c)) =
            (ring.get(i), ring.get((i + 1) % n), ring.get((i + 2) % n))
        else {
            return false;
        };
        let cross = (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0);
        if cross < -1e-7 {
            return false;
        }
    }
    true
}

/// Decompose an arbitrary 2D [`Geometry2D`] (including concave rings and polygons with holes)
/// into convex hole-free [`Polygon2D`] pieces via ear-clipping + Hertel-Mehlhorn convex merging.
pub fn decompose_convex_2d(geom: &Geometry2D) -> Vec<Polygon2D> {
    let mut result = Vec::new();
    for poly in &geom.polygons {
        if poly.outer.len() < 3 {
            continue;
        }
        if poly.holes.is_empty() && is_ring_convex_ccw(&poly.outer) {
            result.push(poly.clone());
            continue;
        }

        let mut all_pts: Vec<Vec2> =
            Vec::with_capacity(poly.outer.len() + poly.holes.iter().map(Vec::len).sum::<usize>());
        all_pts.extend_from_slice(&poly.outer);
        for h in &poly.holes {
            all_pts.extend_from_slice(h);
        }

        let tris = triangulate_polygon_2d(&poly.outer, &poly.holes);
        let mut pieces: Vec<Vec<usize>> = Vec::with_capacity(tris.len());
        for [a, b, c] in tris {
            let (Some(&pa), Some(&pb), Some(&pc)) =
                (all_pts.get(a), all_pts.get(b), all_pts.get(c))
            else {
                continue;
            };
            let area2 = (pb.0 - pa.0) * (pc.1 - pa.1) - (pb.1 - pa.1) * (pc.0 - pa.0);
            if area2 > 1e-10 {
                pieces.push(vec![a, b, c]);
            } else if area2 < -1e-10 {
                pieces.push(vec![a, c, b]);
            }
        }

        // Greedy Hertel-Mehlhorn convex merging of adjacent pieces along shared diagonals.
        let mut merged_any = true;
        while merged_any && pieces.len() > 1 {
            merged_any = false;
            'outer: for i in 0..pieces.len() {
                for j in (i + 1)..pieces.len() {
                    if let (Some(pi), Some(pj)) = (pieces.get(i), pieces.get(j)) {
                        if let Some(combined) = try_merge_convex_rings(&all_pts, pi, pj) {
                            if let Some(slot) = pieces.get_mut(i) {
                                *slot = combined;
                            }
                            pieces.remove(j);
                            merged_any = true;
                            break 'outer;
                        }
                    }
                }
            }
        }

        for ring_idxs in pieces {
            let ring_pts: Vec<Vec2> = ring_idxs
                .iter()
                .filter_map(|&idx| all_pts.get(idx).copied())
                .collect();
            if ring_pts.len() >= 3 && ring_signed_area(&ring_pts) > 1e-10 {
                result.push(Polygon2D {
                    outer: ring_pts,
                    holes: Vec::new(),
                });
            }
        }
    }
    result
}

/// If two CCW index rings share a single directed opposite edge `(u->v)` / `(v->u)`
/// and their union ring is convex, return the merged CCW ring (simplifying collinear vertices).
fn try_merge_convex_rings(pts: &[Vec2], a: &[usize], b: &[usize]) -> Option<Vec<usize>> {
    let na = a.len();
    let nb = b.len();
    if na < 3 || nb < 3 {
        return None;
    }
    for ia in 0..na {
        let u = *a.get(ia)?;
        let v = *a.get((ia + 1) % na)?;
        for ib in 0..nb {
            let bu = *b.get(ib)?;
            let bv = *b.get((ib + 1) % nb)?;
            if bu == v && bv == u {
                let mut merged = Vec::with_capacity(na + nb - 2);
                for k in 1..na {
                    merged.push(*a.get((ia + k) % na)?);
                }
                for k in 1..nb {
                    merged.push(*b.get((ib + k) % nb)?);
                }
                // Check no duplicate vertices (would indicate multiple shared edges / hole pinch).
                let uniq: BTreeSet<usize> = merged.iter().copied().collect();
                if uniq.len() != merged.len() {
                    return None;
                }
                let coords: Vec<Vec2> = merged
                    .iter()
                    .filter_map(|&idx| pts.get(idx).copied())
                    .collect();
                if coords.len() != merged.len() || !is_ring_convex_ccw(&coords) {
                    return None;
                }
                // Drop strictly collinear intermediate vertices to keep facets minimal.
                let m = merged.len();
                let mut clean = Vec::with_capacity(m);
                for k in 0..m {
                    let p_prev = *pts.get(*merged.get((k + m - 1) % m)?)?;
                    let p_cur = *pts.get(*merged.get(k)?)?;
                    let p_next = *pts.get(*merged.get((k + 1) % m)?)?;
                    let e1 = Vec2(p_cur.0 - p_prev.0, p_cur.1 - p_prev.1);
                    let e2 = Vec2(p_next.0 - p_cur.0, p_next.1 - p_cur.1);
                    let l1 = e1.0.hypot(e1.1);
                    let l2 = e2.0.hypot(e2.1);
                    if l1 > 1e-12 && l2 > 1e-12 {
                        let cross = (e1.0 * e2.1 - e1.1 * e2.0).abs();
                        let dot = e1.0 * e2.0 + e1.1 * e2.1;
                        if cross <= 1e-8 * l1 * l2 && dot > 0.0 {
                            continue;
                        }
                    }
                    clean.push(*merged.get(k)?);
                }
                if clean.len() >= 3 {
                    return Some(clean);
                }
                return None;
            }
        }
    }
    None
}

/// Find the deepest reflex dihedral edge in a closed manifold 3D mesh, returning its
/// splitting plane `(origin, unit_outward_normal)` if the mesh is non-convex.
fn find_best_reflex_split_plane(mesh: &TriangleMesh) -> Option<(Vec3, Vec3)> {
    let mut half_edge_to_tri: BTreeMap<(usize, usize), (usize, usize)> = BTreeMap::new();
    for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        half_edge_to_tri.insert((i0, i1), (ti, i2));
        half_edge_to_tri.insert((i1, i2), (ti, i0));
        half_edge_to_tri.insert((i2, i0), (ti, i1));
    }

    let aabb = mesh.aabb();
    let diag = (Vec3(aabb.max[0], aabb.max[1], aabb.max[2])
        - Vec3(aabb.min[0], aabb.min[1], aabb.min[2]))
    .length()
    .max(1.0);
    let reflex_eps = (1e-5 * diag).max(1e-5);

    let mut best: Option<(f64, Vec3, Vec3)> = None;
    for (&(u, v), &(_t0, opp0)) in &half_edge_to_tri {
        let Some(&(_t1, opp1)) = half_edge_to_tri.get(&(v, u)) else {
            continue;
        };
        let (Some(&pu), Some(&pv), Some(&p_opp0), Some(&p_opp1)) = (
            mesh.vertices.get(u),
            mesh.vertices.get(v),
            mesh.vertices.get(opp0),
            mesh.vertices.get(opp1),
        ) else {
            continue;
        };
        let Some(n0) = (pv - pu).cross(p_opp0 - pu).normalize() else {
            continue;
        };
        let dist = (p_opp1 - pu).dot(n0);
        if dist > reflex_eps {
            // Prefer axis-aligned splitting planes slightly for cleaner box-like partitions.
            let axis_bonus = if n0.0.abs() > 0.999 || n0.1.abs() > 0.999 || n0.2.abs() > 0.999 {
                1.25
            } else {
                1.0
            };
            let score = dist * axis_bonus;
            if best.is_none_or(|(bs, _, _)| score > bs) {
                best = Some((score, pu, n0));
            }
        }
    }

    best.map(|(_, origin, normal)| (origin, normal))
}

/// Check whether a closed 3D mesh is convex (zero reflex dihedral edges).
pub fn is_mesh_convex(mesh: &TriangleMesh) -> bool {
    mesh.is_empty() || find_best_reflex_split_plane(mesh).is_none()
}

/// Build an outward-oriented watertight half-space box on the `+normal` (if `positive`)
/// or `-normal` side of plane `(origin, normal)`, fully enclosing `aabb` on that side.
fn make_halfspace_box(origin: Vec3, normal: Vec3, aabb: &Aabb, positive: bool) -> TriangleMesh {
    let min_v = Vec3(aabb.min[0], aabb.min[1], aabb.min[2]);
    let max_v = Vec3(aabb.max[0], aabb.max[1], aabb.max[2]);
    let center = (min_v + max_v).scale(0.5);
    let extent = (max_v - min_v).length().max(1.0) * 2.5 + 10.0;

    // Project center onto splitting plane so the half-space box is well-centered.
    let plane_center = center - normal.scale((center - origin).dot(normal));
    let ref_axis = if normal.0.abs() < 0.9 {
        Vec3(1.0, 0.0, 0.0)
    } else {
        Vec3(0.0, 1.0, 0.0)
    };
    let Some(u_axis) = normal.cross(ref_axis).normalize() else {
        return TriangleMesh::empty();
    };
    let v_axis = normal.cross(u_axis);

    let mut b = make_box(extent * 2.0, extent * 2.0, extent, false);
    let z_shift = if positive { 0.0 } else { -extent };
    for p in &mut b.vertices {
        *p = Vec3(p.0 - extent, p.1 - extent, p.2 + z_shift);
    }

    let mat = Mat4 {
        m: [
            [u_axis.0, v_axis.0, normal.0, plane_center.0],
            [u_axis.1, v_axis.1, normal.1, plane_center.1],
            [u_axis.2, v_axis.2, normal.2, plane_center.2],
            [0.0, 0.0, 0.0, 1.0],
        ],
    };
    b.transform(&mat);
    b
}

/// Decompose a possibly non-convex 3D solid into convex sub-meshes via recursive
/// reflex-plane BSP half-space partitioning. Convex meshes return immediately in O(F).
pub fn decompose_convex_3d(mesh: &TriangleMesh, max_depth: usize) -> Vec<TriangleMesh> {
    let mut out = Vec::new();
    for comp in split_connected_components(mesh) {
        decompose_convex_3d_rec(comp, max_depth, &mut out);
    }
    out
}

fn decompose_convex_3d_rec(mesh: TriangleMesh, depth: usize, out: &mut Vec<TriangleMesh>) {
    if mesh.is_empty() {
        return;
    }
    if depth == 0 || mesh.triangles.len() > 256 || out.len() >= 32 {
        out.push(mesh);
        return;
    }
    let Some((origin, normal)) = find_best_reflex_split_plane(&mesh) else {
        out.push(mesh);
        return;
    };

    let aabb = mesh.aabb();
    let orig_vol = mesh.signed_volume().abs();
    let pos_half = make_halfspace_box(origin, normal, &aabb, true);
    let neg_half = make_halfspace_box(origin, normal, &aabb, false);

    let front = csg_intersection(mesh.clone(), pos_half);
    let back = csg_intersection(mesh.clone(), neg_half);

    let fv = front.signed_volume().abs();
    let bv = back.signed_volume().abs();
    if front.is_empty() || back.is_empty() || fv < 1e-6 || bv < 1e-6 {
        out.push(mesh);
        return;
    }
    // Sanity check: volume should be conserved within 1% when splitting cleanly.
    if orig_vol > 1e-6 && ((fv + bv) - orig_vol).abs() > orig_vol * 0.02 + 1e-3 {
        out.push(mesh);
        return;
    }

    for part in split_connected_components(&front) {
        decompose_convex_3d_rec(part, depth - 1, out);
    }
    for part in split_connected_components(&back) {
        decompose_convex_3d_rec(part, depth - 1, out);
    }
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
/// Each operand is decomposed into convex sub-meshes so non-convex solids and unions
/// distribute cleanly: `(A_1 ∪ A_2) ⊕ B = (A_1 ⊕ B) ∪ (A_2 ⊕ B)`.
pub fn minkowski_3d(operands: &[Vec<TriangleMesh>]) -> TriangleMesh {
    let mut non_empty: Vec<Vec<TriangleMesh>> = Vec::new();
    for group in operands {
        let mut parts = Vec::new();
        for m in group {
            if !m.is_empty() {
                parts.extend(decompose_convex_3d(m, 6));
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

/// Compute the 2D Minkowski sum across a sequence of 2D geometries,
/// decomposing concave polygons and polygons with holes into convex pieces first.
pub fn minkowski_2d(operands: &[Geometry2D]) -> Geometry2D {
    let non_empty: Vec<&Geometry2D> = operands.iter().filter(|g| !g.is_empty()).collect();
    let mut iter = non_empty.into_iter();
    let Some(first) = iter.next() else {
        return Geometry2D::empty();
    };
    let mut acc = first.clone();
    for next in iter {
        let parts_a = decompose_convex_2d(&acc);
        let parts_b = decompose_convex_2d(next);
        let mut out_polys = Vec::new();
        for pa in &parts_a {
            for pb in &parts_b {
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
