use crate::math::{quantize_vec3, Aabb, Vec3};
use crate::mesh::{fix_t_junctions, merge_many_meshes, merge_meshes, TriangleMesh};
use std::collections::BTreeSet;

const EPS: f64 = 1e-6;
const SNAP_T_EPS: f64 = 1e-7;
const MAX_BSP_DEPTH: usize = 128;

const COPLANAR: u8 = 0;
const FRONT: u8 = 1;
const BACK: u8 = 2;
const SPANNING: u8 = 3;

#[derive(Debug, Clone, Copy)]
struct Plane {
    normal: Vec3,
    w: f64,
}

impl Plane {
    fn from_points(a: Vec3, b: Vec3, c: Vec3) -> Option<Self> {
        let normal = (b - a).cross(c - a).normalize()?;
        let w = normal.dot(a);
        Some(Self { normal, w })
    }

    fn flip(&mut self) {
        self.normal = -self.normal;
        self.w = -self.w;
    }

    #[inline]
    fn classify_point(&self, p: Vec3) -> u8 {
        let t = self.normal.dot(p) - self.w;
        if t < -EPS {
            BACK
        } else if t > EPS {
            FRONT
        } else {
            COPLANAR
        }
    }

    fn split_polygon(&self, poly: Polygon) -> SplitResult {
        let mut poly_type = 0u8;
        let mut types = Vec::with_capacity(poly.vertices.len());
        for &v in &poly.vertices {
            let t = self.classify_point(v);
            poly_type |= t;
            types.push(t);
        }

        match poly_type {
            COPLANAR => {
                if self.normal.dot(poly.plane.normal) > 0.0 {
                    SplitResult::CoplanarFront(poly)
                } else {
                    SplitResult::CoplanarBack(poly)
                }
            }
            FRONT => SplitResult::Front(poly),
            BACK => SplitResult::Back(poly),
            _ => {
                // SPANNING: split polygon into front and back convex pieces.
                let n = poly.vertices.len();
                let mut f_verts = Vec::with_capacity(n + 1);
                let mut b_verts = Vec::with_capacity(n + 1);

                for i in 0..n {
                    let j = (i + 1) % n;
                    let (Some(&ti), Some(&tj)) = (types.get(i), types.get(j)) else {
                        continue;
                    };
                    let (Some(&vi), Some(&vj)) = (poly.vertices.get(i), poly.vertices.get(j))
                    else {
                        continue;
                    };

                    if ti != BACK {
                        push_dedup(&mut f_verts, vi);
                    }
                    if ti != FRONT {
                        push_dedup(&mut b_verts, vi);
                    }
                    if (ti | tj) == SPANNING {
                        let denom = self.normal.dot(vj - vi);
                        if denom.abs() > 1e-12 {
                            let raw_t = (self.w - self.normal.dot(vi)) / denom;
                            let v = if raw_t <= SNAP_T_EPS {
                                vi
                            } else if raw_t >= 1.0 - SNAP_T_EPS {
                                vj
                            } else {
                                vi.lerp(vj, raw_t)
                            };
                            push_dedup(&mut f_verts, v);
                            push_dedup(&mut b_verts, v);
                        }
                    }
                }

                clean_ring(&mut f_verts);
                clean_ring(&mut b_verts);

                let f_poly = if f_verts.len() >= 3 && has_non_zero_area(&f_verts) {
                    Some(Polygon {
                        vertices: f_verts,
                        plane: poly.plane,
                        color: poly.color,
                    })
                } else {
                    None
                };
                let b_poly = if b_verts.len() >= 3 && has_non_zero_area(&b_verts) {
                    Some(Polygon {
                        vertices: b_verts,
                        plane: poly.plane,
                        color: poly.color,
                    })
                } else {
                    None
                };
                SplitResult::Split(f_poly, b_poly)
            }
        }
    }
}

enum SplitResult {
    CoplanarFront(Polygon),
    CoplanarBack(Polygon),
    Front(Polygon),
    Back(Polygon),
    Split(Option<Polygon>, Option<Polygon>),
}

#[inline]
fn push_dedup(verts: &mut Vec<Vec3>, v: Vec3) {
    if let Some(&last) = verts.last() {
        if (last - v).length_sq() < 1e-14 {
            return;
        }
    }
    verts.push(v);
}

fn clean_ring(verts: &mut Vec<Vec3>) {
    while verts.len() >= 2 {
        let same_ends = match (verts.first(), verts.last()) {
            (Some(&first), Some(&last)) => (first - last).length_sq() < 1e-14,
            _ => false,
        };
        if same_ends {
            verts.pop();
        } else {
            break;
        }
    }
}

fn has_non_zero_area(verts: &[Vec3]) -> bool {
    let Some(&v0) = verts.first() else {
        return false;
    };
    for i in 1..verts.len().saturating_sub(1) {
        if let (Some(&v1), Some(&v2)) = (verts.get(i), verts.get(i + 1)) {
            if (v1 - v0).cross(v2 - v0).length_sq() > 1e-18 {
                return true;
            }
        }
    }
    false
}

#[derive(Debug, Clone)]
struct Polygon {
    vertices: Vec<Vec3>,
    plane: Plane,
    color: Option<[u8; 4]>,
}

impl Polygon {
    fn flip(&mut self) {
        self.vertices.reverse();
        self.plane.flip();
    }
}

#[derive(Debug, Clone)]
struct BspNode {
    plane: Option<Plane>,
    front: Option<Box<BspNode>>,
    back: Option<Box<BspNode>>,
    polygons: Vec<Polygon>,
}

impl BspNode {
    fn new() -> Self {
        Self {
            plane: None,
            front: None,
            back: None,
            polygons: Vec::new(),
        }
    }

    fn from_polygons(polygons: Vec<Polygon>) -> Self {
        let mut node = Self::new();
        node.build(polygons, 0);
        node
    }

    fn invert(&mut self) {
        for p in &mut self.polygons {
            p.flip();
        }
        if let Some(ref mut plane) = self.plane {
            plane.flip();
        }
        if let Some(ref mut f) = self.front {
            f.invert();
        }
        if let Some(ref mut b) = self.back {
            b.invert();
        }
        std::mem::swap(&mut self.front, &mut self.back);
    }

    fn clip_polygons(&self, polygons: Vec<Polygon>) -> Vec<Polygon> {
        let Some(plane) = self.plane else {
            return polygons;
        };
        let mut front = Vec::new();
        let mut back = Vec::new();
        for poly in polygons {
            match plane.split_polygon(poly) {
                SplitResult::CoplanarFront(p) | SplitResult::Front(p) => front.push(p),
                SplitResult::CoplanarBack(p) | SplitResult::Back(p) => back.push(p),
                SplitResult::Split(f, b) => {
                    if let Some(fp) = f {
                        front.push(fp);
                    }
                    if let Some(bp) = b {
                        back.push(bp);
                    }
                }
            }
        }
        let mut out_front = match &self.front {
            Some(f_node) if !front.is_empty() => f_node.clip_polygons(front),
            _ => front,
        };
        let out_back = match &self.back {
            Some(b_node) if !back.is_empty() => b_node.clip_polygons(back),
            _ => Vec::new(),
        };
        out_front.extend(out_back);
        out_front
    }

    fn clip_to(&mut self, other: &BspNode) {
        let polys = std::mem::take(&mut self.polygons);
        self.polygons = other.clip_polygons(polys);
        if let Some(ref mut f) = self.front {
            f.clip_to(other);
        }
        if let Some(ref mut b) = self.back {
            b.clip_to(other);
        }
    }

    fn all_polygons(&self) -> Vec<Polygon> {
        let mut out = self.polygons.clone();
        if let Some(ref f) = self.front {
            out.extend(f.all_polygons());
        }
        if let Some(ref b) = self.back {
            out.extend(b.all_polygons());
        }
        out
    }

    fn build(&mut self, polygons: Vec<Polygon>, depth: usize) {
        if polygons.is_empty() {
            return;
        }
        if depth >= MAX_BSP_DEPTH {
            self.polygons.extend(polygons);
            return;
        }
        if self.plane.is_none() {
            self.plane = choose_splitter_plane(&polygons);
        }
        let Some(plane) = self.plane else {
            self.polygons.extend(polygons);
            return;
        };

        let mut front = Vec::new();
        let mut back = Vec::new();
        for poly in polygons {
            match plane.split_polygon(poly) {
                SplitResult::CoplanarFront(p) | SplitResult::CoplanarBack(p) => {
                    self.polygons.push(p);
                }
                SplitResult::Front(p) => front.push(p),
                SplitResult::Back(p) => back.push(p),
                SplitResult::Split(f, b) => {
                    if let Some(fp) = f {
                        front.push(fp);
                    }
                    if let Some(bp) = b {
                        back.push(bp);
                    }
                }
            }
        }

        if !front.is_empty() {
            let f_node = self.front.get_or_insert_with(|| Box::new(BspNode::new()));
            f_node.build(front, depth + 1);
        }
        if !back.is_empty() {
            let b_node = self.back.get_or_insert_with(|| Box::new(BspNode::new()));
            b_node.build(back, depth + 1);
        }
    }
}

/// Deterministic balanced splitter selection to keep BSP depth logarithmic.
fn choose_splitter_plane(polygons: &[Polygon]) -> Option<Plane> {
    let n = polygons.len();
    if n == 0 {
        return None;
    }
    if n <= 4 {
        return polygons.first().map(|p| p.plane);
    }

    let cand_step = (n / 12).max(1);
    let eval_step = (n / 32).max(1);

    let mut best_plane = polygons.first()?.plane;
    let mut best_score = usize::MAX;

    let mut ci = 0usize;
    while ci < n {
        let Some(cand_poly) = polygons.get(ci) else {
            break;
        };
        let plane = cand_poly.plane;
        let mut f_cnt = 0usize;
        let mut b_cnt = 0usize;
        let mut s_cnt = 0usize;

        let mut ei = 0usize;
        while ei < n {
            if let Some(ep) = polygons.get(ei) {
                let mut t = 0u8;
                for &v in &ep.vertices {
                    t |= plane.classify_point(v);
                }
                match t {
                    FRONT => f_cnt += 1,
                    BACK => b_cnt += 1,
                    SPANNING => s_cnt += 1,
                    _ => {}
                }
            }
            ei += eval_step;
        }

        let balance = f_cnt.abs_diff(b_cnt);
        let score = balance + s_cnt * 3;
        if score < best_score {
            best_score = score;
            best_plane = plane;
        }
        ci += cand_step;
    }

    Some(best_plane)
}

fn mesh_to_polygons(mesh: &TriangleMesh) -> Vec<Polygon> {
    let mut polys = Vec::with_capacity(mesh.triangles.len());
    for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        if let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) {
            if let Some(plane) = Plane::from_points(a, b, c) {
                polys.push(Polygon {
                    vertices: vec![a, b, c],
                    plane,
                    color: mesh.color_of(ti),
                });
            }
        }
    }
    polys
}

fn polygons_to_mesh(polygons: &[Polygon]) -> TriangleMesh {
    let any_colors = polygons.iter().any(|p| p.color.is_some());
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    let mut triangle_colors = Vec::new();
    let mut seen_tris: BTreeSet<[(i64, i64, i64); 3]> = BTreeSet::new();

    for poly in polygons {
        if poly.vertices.len() < 3 {
            continue;
        }
        let Some(&v0) = poly.vertices.first() else {
            continue;
        };
        let q0 = quantize_vec3(v0);
        for i in 1..poly.vertices.len().saturating_sub(1) {
            let (Some(&v1), Some(&v2)) = (poly.vertices.get(i), poly.vertices.get(i + 1)) else {
                continue;
            };
            if (v1 - v0).cross(v2 - v0).length_sq() <= 1e-18 {
                continue;
            }
            let q1 = quantize_vec3(v1);
            let q2 = quantize_vec3(v2);
            if q0 == q1 || q1 == q2 || q2 == q0 {
                continue;
            }
            // Canonical cyclic key preserves winding while deduplicating identical coplanar tris.
            let key = canonical_tri_key(q0, q1, q2);
            if seen_tris.insert(key) {
                let base = vertices.len();
                vertices.push(v0);
                vertices.push(v1);
                vertices.push(v2);
                triangles.push([base, base + 1, base + 2]);
                if any_colors {
                    triangle_colors.push(poly.color);
                }
            }
        }
    }
    fix_t_junctions(TriangleMesh {
        vertices,
        triangles,
        triangle_colors,
    })
}

#[inline]
fn canonical_tri_key(
    a: (i64, i64, i64),
    b: (i64, i64, i64),
    c: (i64, i64, i64),
) -> [(i64, i64, i64); 3] {
    if a <= b && a <= c {
        [a, b, c]
    } else if b <= a && b <= c {
        [b, c, a]
    } else {
        [c, a, b]
    }
}

/// Boolean union (`A ∪ B`) with AABB disjoint fast-path and BSP exact splitting.
pub fn csg_union(a: TriangleMesh, b: TriangleMesh) -> TriangleMesh {
    if a.is_empty() {
        return b;
    }
    if b.is_empty() {
        return a;
    }
    if !a.aabb().overlaps(&b.aabb(), EPS) {
        return merge_meshes(a, b);
    }

    let mut bsp_a = BspNode::from_polygons(mesh_to_polygons(&a));
    let mut bsp_b = BspNode::from_polygons(mesh_to_polygons(&b));
    bsp_a.clip_to(&bsp_b);
    bsp_b.clip_to(&bsp_a);
    bsp_b.invert();
    bsp_b.clip_to(&bsp_a);
    bsp_b.invert();
    bsp_a.build(bsp_b.all_polygons(), 0);
    polygons_to_mesh(&bsp_a.all_polygons())
}

/// Boolean difference (`A - B`) with AABB disjoint fast-path and BSP exact splitting.
pub fn csg_difference(a: TriangleMesh, b: TriangleMesh) -> TriangleMesh {
    if a.is_empty() {
        return TriangleMesh::empty();
    }
    if b.is_empty() {
        return a;
    }
    if !a.aabb().overlaps(&b.aabb(), EPS) {
        return a;
    }

    let mut bsp_a = BspNode::from_polygons(mesh_to_polygons(&a));
    let mut bsp_b = BspNode::from_polygons(mesh_to_polygons(&b));
    bsp_a.invert();
    bsp_a.clip_to(&bsp_b);
    bsp_b.clip_to(&bsp_a);
    bsp_b.invert();
    bsp_b.clip_to(&bsp_a);
    bsp_b.invert();
    bsp_a.build(bsp_b.all_polygons(), 0);
    bsp_a.invert();
    polygons_to_mesh(&bsp_a.all_polygons())
}

/// Boolean intersection (`A ∩ B`) with AABB disjoint fast-path and BSP exact splitting.
pub fn csg_intersection(a: TriangleMesh, b: TriangleMesh) -> TriangleMesh {
    if a.is_empty() || b.is_empty() {
        return TriangleMesh::empty();
    }
    if !a.aabb().overlaps(&b.aabb(), EPS) {
        return TriangleMesh::empty();
    }

    let mut bsp_a = BspNode::from_polygons(mesh_to_polygons(&a));
    let mut bsp_b = BspNode::from_polygons(mesh_to_polygons(&b));
    bsp_a.invert();
    bsp_b.clip_to(&bsp_a);
    bsp_b.invert();
    bsp_a.clip_to(&bsp_b);
    bsp_b.clip_to(&bsp_a);
    bsp_a.build(bsp_b.all_polygons(), 0);
    bsp_a.invert();
    polygons_to_mesh(&bsp_a.all_polygons())
}

/// Multi-mesh boolean union using sweep-and-prune connected components.
///
/// Disjoint solids are concatenated in O(N log N) without BSP splitting;
/// overlapping clusters are resolved with exact BSP booleans.
pub fn csg_union_many(meshes: Vec<TriangleMesh>) -> TriangleMesh {
    let non_empty: Vec<TriangleMesh> = meshes.into_iter().filter(|m| !m.is_empty()).collect();
    let n = non_empty.len();
    if n == 0 {
        return TriangleMesh::empty();
    }
    if n == 1 {
        return non_empty.into_iter().next().unwrap_or_default();
    }

    let aabbs: Vec<Aabb> = non_empty.iter().map(TriangleMesh::aabb).collect();

    // Sweep-and-prune along X to build overlap adjacency in O(N log N + K).
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&i, &j| {
        let ai = aabbs.get(i).map_or(0.0, |a| a.min[0]);
        let aj = aabbs.get(j).map_or(0.0, |a| a.min[0]);
        ai.total_cmp(&aj).then_with(|| i.cmp(&j))
    });

    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    for pos_i in 0..n {
        let Some(&i) = order.get(pos_i) else {
            continue;
        };
        let Some(aabb_i) = aabbs.get(i) else {
            continue;
        };
        for pos_j in (pos_i + 1)..n {
            let Some(&j) = order.get(pos_j) else {
                continue;
            };
            let Some(aabb_j) = aabbs.get(j) else {
                continue;
            };
            if aabb_j.min[0] > aabb_i.max[0] + EPS {
                break;
            }
            if aabb_i.overlaps(aabb_j, EPS) {
                if let Some(list_i) = adj.get_mut(i) {
                    list_i.push(j);
                }
                if let Some(list_j) = adj.get_mut(j) {
                    list_j.push(i);
                }
            }
        }
    }

    // Connected components via deterministic BFS.
    let mut visited = vec![false; n];
    let mut components: Vec<Vec<usize>> = Vec::new();
    for start in 0..n {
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
            if let Some(neighbors) = adj.get(u) {
                for &v in neighbors {
                    if !visited.get(v).copied().unwrap_or(true) {
                        if let Some(slot) = visited.get_mut(v) {
                            *slot = true;
                        }
                        queue.push(v);
                    }
                }
            }
        }
        comp.sort_unstable();
        components.push(comp);
    }

    // Group meshes per connected component cleanly without cloning.
    let mut slots: Vec<Option<TriangleMesh>> = non_empty.into_iter().map(Some).collect();
    let mut comp_groups: Vec<Vec<TriangleMesh>> = Vec::with_capacity(components.len());
    for comp in components {
        let mut group = Vec::with_capacity(comp.len());
        for idx in comp {
            if let Some(m) = slots.get_mut(idx).and_then(Option::take) {
                group.push(m);
            }
        }
        if !group.is_empty() {
            comp_groups.push(group);
        }
    }

    // Count non-trivial overlapping clusters; parallelize across CPU cores deterministically.
    let heavy_clusters = comp_groups.iter().filter(|g| g.len() > 1).count();
    let num_threads = std::thread::available_parallelism()
        .map(std::num::NonZeroUsize::get)
        .unwrap_or(1)
        .min(8);

    let resolved: Vec<TriangleMesh> = if heavy_clusters >= 2 && num_threads > 1 {
        let chunk_size = comp_groups.len().div_ceil(num_threads).max(1);
        let mut results: Vec<Vec<TriangleMesh>> = Vec::new();
        std::thread::scope(|s| {
            let mut handles = Vec::new();
            let mut iter = comp_groups.into_iter();
            loop {
                let chunk: Vec<Vec<TriangleMesh>> = iter.by_ref().take(chunk_size).collect();
                if chunk.is_empty() {
                    break;
                }
                handles.push(s.spawn(move || {
                    chunk
                        .into_iter()
                        .map(reduce_union_balanced)
                        .collect::<Vec<_>>()
                }));
            }
            for h in handles {
                if let Ok(part) = h.join() {
                    results.push(part);
                }
            }
        });
        results.into_iter().flatten().collect()
    } else {
        comp_groups.into_iter().map(reduce_union_balanced).collect()
    };

    merge_many_meshes(resolved)
}

/// Balanced binary-tree union reduction for overlapping solids (keeps BSP trees shallow).
fn reduce_union_balanced(mut group: Vec<TriangleMesh>) -> TriangleMesh {
    if group.is_empty() {
        return TriangleMesh::empty();
    }
    if group.len() == 1 {
        return group.into_iter().next().unwrap_or_default();
    }
    while group.len() > 1 {
        let mut next = Vec::with_capacity(group.len().div_ceil(2));
        let mut iter = group.into_iter();
        let mut pairs = Vec::new();
        while let Some(a) = iter.next() {
            if let Some(b) = iter.next() {
                pairs.push((a, b));
            } else {
                next.push(a);
            }
        }
        if pairs.len() >= 2 {
            let mut merged_pairs = Vec::with_capacity(pairs.len());
            std::thread::scope(|s| {
                let handles: Vec<_> = pairs
                    .into_iter()
                    .map(|(a, b)| s.spawn(move || csg_union(a, b)))
                    .collect();
                for h in handles {
                    if let Ok(m) = h.join() {
                        merged_pairs.push(m);
                    }
                }
            });
            merged_pairs.extend(next);
            group = merged_pairs;
        } else {
            for (a, b) in pairs {
                next.push(csg_union(a, b));
            }
            group = next;
        }
    }
    group.into_iter().next().unwrap_or_default()
}

/// Multi-mesh boolean difference: `children[0] - (children[1] ∪ ... ∪ children[k])`.
pub fn csg_difference_many(meshes: Vec<TriangleMesh>) -> TriangleMesh {
    let mut iter = meshes.into_iter();
    let Some(base) = iter.next() else {
        return TriangleMesh::empty();
    };
    if base.is_empty() {
        return TriangleMesh::empty();
    }
    let base_aabb = base.aabb();
    let cutters: Vec<TriangleMesh> = iter
        .filter(|m| !m.is_empty() && m.aabb().overlaps(&base_aabb, EPS))
        .collect();
    if cutters.is_empty() {
        return base;
    }
    let combined_cutters = csg_union_many(cutters);
    csg_difference(base, combined_cutters)
}

/// Multi-mesh boolean intersection: `children[0] ∩ children[1] ∩ ... ∩ children[k]`.
pub fn csg_intersection_many(meshes: Vec<TriangleMesh>) -> TriangleMesh {
    let mut iter = meshes.into_iter();
    let Some(mut acc) = iter.next() else {
        return TriangleMesh::empty();
    };
    for next in iter {
        if acc.is_empty() {
            return TriangleMesh::empty();
        }
        acc = csg_intersection(acc, next);
    }
    acc
}
