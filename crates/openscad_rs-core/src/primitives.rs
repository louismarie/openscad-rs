use crate::error::{ScadError, ScadResult};
use crate::extrude::triangulate_polygon_2d;
use crate::math::{Mat4, Vec2, Vec3};
use crate::mesh::TriangleMesh;
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;

/// Safety upper bound on `$fn` / `$fa` / `$fs` fragment counts to prevent OOM DoS.
pub const MAX_FRAGMENTS: usize = 512;
/// Safety upper bound on UV sphere longitudinal segments (`O(n^2)` triangles).
pub const MAX_SPHERE_FRAGMENTS: usize = 256;

/// A 2D polygon consisting of one outer CCW ring and zero or more CW hole rings.
#[derive(Debug, Clone, PartialEq)]
pub struct Polygon2D {
    pub outer: Vec<Vec2>,
    pub holes: Vec<Vec<Vec2>>,
}

/// Collection of 2D polygons produced by 2D primitives (`square`, `circle`, `polygon`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Geometry2D {
    pub polygons: Vec<Polygon2D>,
}

impl Geometry2D {
    pub fn empty() -> Self {
        Self {
            polygons: Vec::new(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.polygons.is_empty()
    }

    pub fn extend(&mut self, other: Self) {
        self.polygons.extend(other.polygons);
    }

    /// 2D axis-aligned bounding box `(min_x, min_y, max_x, max_y)`, or `None` if empty.
    pub fn bbox(&self) -> Option<(f64, f64, f64, f64)> {
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        let mut any = false;
        for poly in &self.polygons {
            for &p in poly
                .outer
                .iter()
                .chain(poly.holes.iter().flat_map(|h| h.iter()))
            {
                if p.is_finite() {
                    min_x = min_x.min(p.0);
                    min_y = min_y.min(p.1);
                    max_x = max_x.max(p.0);
                    max_y = max_y.max(p.1);
                    any = true;
                }
            }
        }
        any.then_some((min_x, min_y, max_x, max_y))
    }

    /// Total signed 2D area (sum of outer areas minus hole areas).
    pub fn total_area(&self) -> f64 {
        let mut area = 0.0;
        for poly in &self.polygons {
            area += ring_signed_area(&poly.outer).abs();
            for h in &poly.holes {
                area -= ring_signed_area(h).abs();
            }
        }
        area.max(0.0)
    }

    /// Transform all 2D polygons using the XY components of a 4x4 matrix.
    pub fn transform(&mut self, mat: &Mat4) {
        let det2 = mat.m[0][0] * mat.m[1][1] - mat.m[0][1] * mat.m[1][0];
        let flip = det2 < 0.0;
        for poly in &mut self.polygons {
            transform_ring(&mut poly.outer, mat, flip);
            for hole in &mut poly.holes {
                transform_ring(hole, mat, flip);
            }
        }
    }
}

fn transform_ring(ring: &mut [Vec2], mat: &Mat4, flip: bool) {
    for p in ring.iter_mut() {
        let tp = mat.transform_point(Vec3(p.0, p.1, 0.0));
        *p = Vec2(tp.0, tp.1);
    }
    if flip {
        ring.reverse();
    }
}

/// Signed area of a 2D polygon ring (> 0 for CCW, < 0 for CW).
pub fn ring_signed_area(ring: &[Vec2]) -> f64 {
    let n = ring.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        if let (Some(&a), Some(&b)) = (ring.get(i), ring.get((i + 1) % n)) {
            sum += a.0 * b.1 - b.0 * a.1;
        }
    }
    0.5 * sum
}

/// Compute OpenSCAD-compatible fragment count from radius and `$fn`, `$fa`, `$fs`.
pub fn fragments_for_radius(r: f64, fn_val: f64, fa: f64, fs: f64) -> usize {
    if !r.is_finite() || r <= 1e-9 {
        return 3;
    }
    if fn_val.is_finite() && fn_val > 0.0 {
        let n = fn_val.ceil();
        return (n.clamp(3.0, MAX_FRAGMENTS as f64)) as usize;
    }
    let fa_clamped = if fa.is_finite() { fa.max(0.01) } else { 12.0 };
    let fs_clamped = if fs.is_finite() { fs.max(0.01) } else { 2.0 };
    let n_fa = 360.0 / fa_clamped;
    let n_fs = (2.0 * PI * r) / fs_clamped;
    let n = n_fa.min(n_fs).ceil();
    (n.clamp(5.0, MAX_FRAGMENTS as f64)) as usize
}

/// Construct an axis-aligned box (`cube`).
pub fn make_box(sx: f64, sy: f64, sz: f64, center: bool) -> TriangleMesh {
    if !sx.is_finite() || !sy.is_finite() || !sz.is_finite() || sx <= 0.0 || sy <= 0.0 || sz <= 0.0
    {
        return TriangleMesh::empty();
    }
    let (ox, oy, oz) = if center {
        (-sx / 2.0, -sy / 2.0, -sz / 2.0)
    } else {
        (0.0, 0.0, 0.0)
    };
    let vertices = vec![
        Vec3(ox, oy, oz),
        Vec3(ox + sx, oy, oz),
        Vec3(ox + sx, oy + sy, oz),
        Vec3(ox, oy + sy, oz),
        Vec3(ox, oy, oz + sz),
        Vec3(ox + sx, oy, oz + sz),
        Vec3(ox + sx, oy + sy, oz + sz),
        Vec3(ox, oy + sy, oz + sz),
    ];
    let triangles = vec![
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [2, 3, 7],
        [2, 7, 6],
        [0, 4, 7],
        [0, 7, 3],
        [1, 2, 6],
        [1, 6, 5],
    ];
    TriangleMesh {
        vertices,
        triangles,
        triangle_colors: Vec::new(),
    }
}

/// Construct a watertight UV sphere centered at the origin (`sphere`).
pub fn make_sphere(r: f64, segments: usize) -> TriangleMesh {
    if !r.is_finite() || r <= 0.0 {
        return TriangleMesh::empty();
    }
    let seg = segments.clamp(3, MAX_SPHERE_FRAGMENTS);
    let rings = (seg / 2).max(2);

    let mut vertices = Vec::with_capacity(2 + (rings - 1) * seg);
    // Index 0: north pole (+Z), Index 1: south pole (-Z)
    vertices.push(Vec3(0.0, 0.0, r));
    vertices.push(Vec3(0.0, 0.0, -r));

    for ring in 1..rings {
        let phi = PI * (ring as f64) / (rings as f64);
        let z = r * phi.cos();
        let ring_r = r * phi.sin();
        for s in 0..seg {
            let theta = 2.0 * PI * (s as f64) / (seg as f64);
            let (st, ct) = theta.sin_cos();
            vertices.push(Vec3(ring_r * ct, ring_r * st, z));
        }
    }

    let mut triangles = Vec::with_capacity(2 * seg * (rings - 1));
    let ring_start = |ring_idx: usize| -> usize { 2 + ring_idx * seg };

    // Top cap around north pole (index 0)
    let top_ring = ring_start(0);
    for s in 0..seg {
        let next = (s + 1) % seg;
        triangles.push([0, top_ring + s, top_ring + next]);
    }

    // Middle quads
    for ring_idx in 0..(rings - 2) {
        let r0 = ring_start(ring_idx);
        let r1 = ring_start(ring_idx + 1);
        for s in 0..seg {
            let next = (s + 1) % seg;
            let a = r0 + s;
            let b = r1 + s;
            let c = r1 + next;
            let d = r0 + next;
            triangles.push([a, b, c]);
            triangles.push([a, c, d]);
        }
    }

    // Bottom cap around south pole (index 1)
    let bot_ring = ring_start(rings - 2);
    for s in 0..seg {
        let next = (s + 1) % seg;
        triangles.push([1, bot_ring + next, bot_ring + s]);
    }

    TriangleMesh {
        vertices,
        triangles,
        triangle_colors: Vec::new(),
    }
}

/// Construct a watertight cylinder, frustum, or cone (`cylinder`).
pub fn make_cylinder_full(h: f64, r1: f64, r2: f64, center: bool, segments: usize) -> TriangleMesh {
    if !h.is_finite() || !r1.is_finite() || !r2.is_finite() || h <= 0.0 || r1 < 0.0 || r2 < 0.0 {
        return TriangleMesh::empty();
    }
    let has_bot = r1 > 1e-12;
    let has_top = r2 > 1e-12;
    if !has_bot && !has_top {
        return TriangleMesh::empty();
    }

    let seg = segments.clamp(3, MAX_FRAGMENTS);
    let z0 = if center { -h / 2.0 } else { 0.0 };
    let z1 = z0 + h;

    if has_bot && has_top {
        let mut vertices = Vec::with_capacity(2 * seg + 2);
        vertices.push(Vec3(0.0, 0.0, z0));
        vertices.push(Vec3(0.0, 0.0, z1));
        for i in 0..seg {
            let a = 2.0 * PI * (i as f64) / (seg as f64);
            let (s, c) = a.sin_cos();
            vertices.push(Vec3(r1 * c, r1 * s, z0));
            vertices.push(Vec3(r2 * c, r2 * s, z1));
        }
        let mut triangles = Vec::with_capacity(4 * seg);
        for i in 0..seg {
            let next = (i + 1) % seg;
            let b0 = 2 + 2 * i;
            let t0 = b0 + 1;
            let b1 = 2 + 2 * next;
            let t1 = b1 + 1;
            triangles.push([0, b1, b0]);
            triangles.push([1, t0, t1]);
            triangles.push([b0, b1, t1]);
            triangles.push([b0, t1, t0]);
        }
        TriangleMesh {
            vertices,
            triangles,
            triangle_colors: Vec::new(),
        }
    } else if has_bot {
        // Cone with base at z0 (r1) and apex at z1
        let mut vertices = Vec::with_capacity(seg + 2);
        vertices.push(Vec3(0.0, 0.0, z0)); // 0: base center
        vertices.push(Vec3(0.0, 0.0, z1)); // 1: apex
        for i in 0..seg {
            let a = 2.0 * PI * (i as f64) / (seg as f64);
            let (s, c) = a.sin_cos();
            vertices.push(Vec3(r1 * c, r1 * s, z0));
        }
        let mut triangles = Vec::with_capacity(2 * seg);
        for i in 0..seg {
            let next = (i + 1) % seg;
            let b0 = 2 + i;
            let b1 = 2 + next;
            triangles.push([0, b1, b0]);
            triangles.push([b0, b1, 1]);
        }
        TriangleMesh {
            vertices,
            triangles,
            triangle_colors: Vec::new(),
        }
    } else {
        // Inverted cone with apex at z0 and top disk at z1 (r2)
        let mut vertices = Vec::with_capacity(seg + 2);
        vertices.push(Vec3(0.0, 0.0, z0)); // 0: apex
        vertices.push(Vec3(0.0, 0.0, z1)); // 1: top center
        for i in 0..seg {
            let a = 2.0 * PI * (i as f64) / (seg as f64);
            let (s, c) = a.sin_cos();
            vertices.push(Vec3(r2 * c, r2 * s, z1));
        }
        let mut triangles = Vec::with_capacity(2 * seg);
        for i in 0..seg {
            let next = (i + 1) % seg;
            let t0 = 2 + i;
            let t1 = 2 + next;
            triangles.push([1, t0, t1]);
            triangles.push([0, t1, t0]);
        }
        TriangleMesh {
            vertices,
            triangles,
            triangle_colors: Vec::new(),
        }
    }
}

/// Backward-compatible cylinder constructor (`center = false`, minimum 8 segments).
pub fn make_cylinder(r: f64, h: f64, segments: usize) -> TriangleMesh {
    make_cylinder_full(h, r, r, false, segments.max(8))
}

/// Construct a polyhedron from vertices and polygonal faces (`polyhedron`).
///
/// Automatically triangulates arbitrary N-gon & concave faces via robust 2D ear-clipping
/// on each face's Newell projection plane, repairs inconsistent face winding across shared
/// manifold edges per connected component, and orients closed shells outward (`signed_volume > 0`).
pub fn make_polyhedron(points: Vec<Vec3>, faces: &[Vec<usize>]) -> ScadResult<TriangleMesh> {
    if points.is_empty() || faces.is_empty() {
        return Ok(TriangleMesh::empty());
    }

    let mut triangles = Vec::new();
    for raw_face in faces {
        for &idx in raw_face {
            if idx >= points.len() {
                return Err(ScadError::GeometryError(format!(
                    "polyhedron face index {idx} out of bounds (points len {})",
                    points.len()
                )));
            }
        }
        // Clean consecutive duplicate indices and wrap-around closing duplicates.
        let mut face: Vec<usize> = Vec::with_capacity(raw_face.len());
        for &idx in raw_face {
            if face.last().copied() != Some(idx) {
                face.push(idx);
            }
        }
        while face.len() > 1 && face.first() == face.last() {
            face.pop();
        }
        if face.len() < 3 {
            continue;
        }

        if face.len() == 3 {
            if let (Some(&i0), Some(&i1), Some(&i2)) = (face.first(), face.get(1), face.get(2)) {
                if i0 != i1 && i1 != i2 && i2 != i0 {
                    triangles.push([i0, i1, i2]);
                }
            }
        } else {
            // Compute Newell normal of the face to project to 2D for robust ear-clipping.
            let mut normal = Vec3::ZERO;
            let n = face.len();
            for i in 0..n {
                if let (Some(&idx0), Some(&idx1)) = (face.get(i), face.get((i + 1) % n)) {
                    if let (Some(&p0), Some(&p1)) = (points.get(idx0), points.get(idx1)) {
                        normal.0 += (p0.1 - p1.1) * (p0.2 + p1.2);
                        normal.1 += (p0.2 - p1.2) * (p0.0 + p1.0);
                        normal.2 += (p0.0 - p1.0) * (p0.1 + p1.1);
                    }
                }
            }
            // Fallback normal from first non-collinear triple if Newell cancels out.
            let unit_n_opt = normal.normalize().or_else(|| {
                let p0 = *points.get(*face.first()?)?;
                for i in 1..(n.saturating_sub(1)) {
                    let p1 = *points.get(*face.get(i)?)?;
                    let p2 = *points.get(*face.get(i + 1)?)?;
                    if let Some(un) = (p1 - p0).cross(p2 - p0).normalize() {
                        return Some(un);
                    }
                }
                None
            });
            if let Some(unit_n) = unit_n_opt {
                let ref_axis = if unit_n.0.abs() < 0.9 {
                    Vec3(1.0, 0.0, 0.0)
                } else {
                    Vec3(0.0, 1.0, 0.0)
                };
                if let Some(u_axis) = unit_n.cross(ref_axis).normalize() {
                    let v_axis = unit_n.cross(u_axis);
                    let mut pts_2d = Vec::with_capacity(n);
                    let mut valid = true;
                    for &idx in &face {
                        if let Some(&p) = points.get(idx) {
                            pts_2d.push(Vec2(p.dot(u_axis), p.dot(v_axis)));
                        } else {
                            valid = false;
                            break;
                        }
                    }
                    if valid {
                        let local_tris = triangulate_polygon_2d(&pts_2d, &[]);
                        for [a, b, c] in local_tris {
                            if let (Some(&ia), Some(&ib), Some(&ic)) =
                                (face.get(a), face.get(b), face.get(c))
                            {
                                if ia != ib && ib != ic && ic != ia {
                                    triangles.push([ia, ib, ic]);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    orient_polyhedron_components(&points, &mut triangles);

    Ok(TriangleMesh {
        vertices: points,
        triangles,
        triangle_colors: Vec::new(),
    })
}

/// Propagate consistent face winding across shared manifold edges within each connected
/// component and orient every closed shell outward (`signed_volume >= 0`).
fn orient_polyhedron_components(points: &[Vec3], triangles: &mut [[usize; 3]]) {
    let tri_count = triangles.len();
    if tri_count == 0 {
        return;
    }

    // Map each undirected edge `(min, max)` to incident `(tri_idx, forward_dir)` pairs.
    // `forward_dir == true` means triangle traverses `(min -> max)`, `false` means `(max -> min)`.
    let mut edge_map: BTreeMap<(usize, usize), Vec<(usize, bool)>> = BTreeMap::new();
    for (ti, &[i0, i1, i2]) in triangles.iter().enumerate() {
        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            if u < v {
                edge_map.entry((u, v)).or_default().push((ti, true));
            } else {
                edge_map.entry((v, u)).or_default().push((ti, false));
            }
        }
    }

    // Build manifold adjacency: two triangles sharing an edge with exactly 2 incident faces.
    // `same_dir == true` means one must flip relative to the other to become consistently wound.
    let mut adj: Vec<Vec<(usize, bool)>> = vec![Vec::new(); tri_count];
    for inc in edge_map.values() {
        if inc.len() == 2 {
            if let (Some(&(t0, d0)), Some(&(t1, d1))) = (inc.first(), inc.get(1)) {
                if t0 != t1 {
                    let must_flip = d0 == d1;
                    if let Some(list) = adj.get_mut(t0) {
                        list.push((t1, must_flip));
                    }
                    if let Some(list) = adj.get_mut(t1) {
                        list.push((t0, must_flip));
                    }
                }
            }
        }
    }

    let mut visited = vec![false; tri_count];
    let mut flipped = vec![false; tri_count];

    for seed in 0..tri_count {
        if visited.get(seed).copied().unwrap_or(true) {
            continue;
        }
        let mut comp = Vec::new();
        let mut queue = VecDeque::new();
        if let Some(v) = visited.get_mut(seed) {
            *v = true;
        }
        queue.push_back(seed);

        while let Some(cur) = queue.pop_front() {
            comp.push(cur);
            let cur_flip = flipped.get(cur).copied().unwrap_or(false);
            if let Some(neighbors) = adj.get(cur) {
                for &(nb, must_flip) in neighbors {
                    if !visited.get(nb).copied().unwrap_or(true) {
                        if let Some(v) = visited.get_mut(nb) {
                            *v = true;
                        }
                        if let Some(f) = flipped.get_mut(nb) {
                            *f = cur_flip ^ must_flip;
                        }
                        queue.push_back(nb);
                    }
                }
            }
        }

        for &ti in &comp {
            if flipped.get(ti).copied().unwrap_or(false) {
                if let Some(tri) = triangles.get_mut(ti) {
                    tri.swap(1, 2);
                }
            }
        }

        // Compute component signed volume and invert if negative (OpenSCAD faces are CW from outside).
        let mut vol6 = 0.0;
        for &ti in &comp {
            if let Some(&[i0, i1, i2]) = triangles.get(ti) {
                if let (Some(&a), Some(&b), Some(&c)) =
                    (points.get(i0), points.get(i1), points.get(i2))
                {
                    vol6 += a.dot(b.cross(c));
                }
            }
        }
        if vol6 < 0.0 {
            for &ti in &comp {
                if let Some(tri) = triangles.get_mut(ti) {
                    tri.swap(1, 2);
                }
            }
        }
    }
}

/// Construct a 2D rectangle (`square`).
pub fn make_square(sx: f64, sy: f64, center: bool) -> Geometry2D {
    if !sx.is_finite() || !sy.is_finite() || sx <= 0.0 || sy <= 0.0 {
        return Geometry2D::empty();
    }
    let (ox, oy) = if center {
        (-sx / 2.0, -sy / 2.0)
    } else {
        (0.0, 0.0)
    };
    Geometry2D {
        polygons: vec![Polygon2D {
            outer: vec![
                Vec2(ox, oy),
                Vec2(ox + sx, oy),
                Vec2(ox + sx, oy + sy),
                Vec2(ox, oy + sy),
            ],
            holes: Vec::new(),
        }],
    }
}

/// Construct a 2D circle (`circle`).
pub fn make_circle(r: f64, segments: usize) -> Geometry2D {
    if !r.is_finite() || r <= 0.0 {
        return Geometry2D::empty();
    }
    let seg = segments.clamp(3, MAX_FRAGMENTS);
    let mut outer = Vec::with_capacity(seg);
    for i in 0..seg {
        let a = 2.0 * PI * (i as f64) / (seg as f64);
        let (s, c) = a.sin_cos();
        outer.push(Vec2(r * c, r * s));
    }
    Geometry2D {
        polygons: vec![Polygon2D {
            outer,
            holes: Vec::new(),
        }],
    }
}

/// Construct a 2D polygon (`polygon(points, paths)`).
pub fn make_polygon(points: &[Vec2], paths: Option<&[Vec<usize>]>) -> ScadResult<Geometry2D> {
    if points.len() < 3 {
        return Ok(Geometry2D::empty());
    }
    match paths {
        None => {
            let mut ring = points.to_vec();
            let area = ring_signed_area(&ring);
            if area.abs() < 1e-12 {
                return Ok(Geometry2D::empty());
            }
            if area < 0.0 {
                ring.reverse();
            }
            Ok(Geometry2D {
                polygons: vec![Polygon2D {
                    outer: ring,
                    holes: Vec::new(),
                }],
            })
        }
        Some(path_list) => {
            if path_list.is_empty() {
                return make_polygon(points, None);
            }
            let mut rings: Vec<Vec<Vec2>> = Vec::new();
            for path in path_list {
                let mut ring = Vec::with_capacity(path.len());
                for &idx in path {
                    let Some(&pt) = points.get(idx) else {
                        return Err(ScadError::GeometryError(format!(
                            "polygon path index {idx} out of bounds (points len {})",
                            points.len()
                        )));
                    };
                    ring.push(pt);
                }
                if ring.len() >= 3 && ring_signed_area(&ring).abs() > 1e-12 {
                    rings.push(ring);
                }
            }
            let Some((first, rest)) = rings.split_first() else {
                return Ok(Geometry2D::empty());
            };
            let mut outer = first.clone();
            if ring_signed_area(&outer) < 0.0 {
                outer.reverse();
            }
            let mut holes = Vec::new();
            for r in rest {
                let mut h = r.clone();
                if ring_signed_area(&h) > 0.0 {
                    h.reverse();
                }
                holes.push(h);
            }
            Ok(Geometry2D {
                polygons: vec![Polygon2D { outer, holes }],
            })
        }
    }
}
