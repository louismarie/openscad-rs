#![forbid(unsafe_code)]

use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Vec3(pub f64, pub f64, pub f64);

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct TriangleMesh {
    pub vertices: Vec<Vec3>,
    pub triangles: Vec<[usize; 3]>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshMetrics {
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub volume: f64,
    pub surface_area: f64,
    pub euler_characteristic: i64,
}

pub fn make_box(sx: f64, sy: f64, sz: f64, center: bool) -> TriangleMesh {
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
    }
}

pub fn make_cylinder(r: f64, h: f64, segments: usize) -> TriangleMesh {
    let seg = segments.max(8);
    let mut vertices = Vec::with_capacity(2 * seg + 2);
    vertices.push(Vec3(0.0, 0.0, 0.0));
    vertices.push(Vec3(0.0, 0.0, h));
    for i in 0..seg {
        let a = 2.0 * PI * (i as f64) / (seg as f64);
        let (x, y) = (r * a.cos(), r * a.sin());
        vertices.push(Vec3(x, y, 0.0));
        vertices.push(Vec3(x, y, h));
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
    }
}

pub fn translate_mesh(mut mesh: TriangleMesh, dx: f64, dy: f64, dz: f64) -> TriangleMesh {
    for v in &mut mesh.vertices {
        v.0 += dx;
        v.1 += dy;
        v.2 += dz;
    }
    mesh
}

pub fn scale_mesh(mut mesh: TriangleMesh, sx: f64, sy: f64, sz: f64) -> TriangleMesh {
    for v in &mut mesh.vertices {
        v.0 *= sx;
        v.1 *= sy;
        v.2 *= sz;
    }
    mesh
}

pub fn analyze_mesh(mesh: &TriangleMesh) -> MeshMetrics {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for v in &mesh.vertices {
        min[0] = min[0].min(v.0);
        min[1] = min[1].min(v.1);
        min[2] = min[2].min(v.2);
        max[0] = max[0].max(v.0);
        max[1] = max[1].max(v.1);
        max[2] = max[2].max(v.2);
    }
    let mut vol6 = 0.0;
    let mut area = 0.0;
    let mut edges = std::collections::BTreeSet::new();
    for &[i0, i1, i2] in &mesh.triangles {
        let (a, b, c) = (mesh.vertices[i0], mesh.vertices[i1], mesh.vertices[i2]);
        vol6 += a.0 * (b.1 * c.2 - b.2 * c.1)
            + a.1 * (b.2 * c.0 - b.0 * c.2)
            + a.2 * (b.0 * c.1 - b.1 * c.0);
        let ab = Vec3(b.0 - a.0, b.1 - a.1, b.2 - a.2);
        let ac = Vec3(c.0 - a.0, c.1 - a.1, c.2 - a.2);
        let cx = ab.1 * ac.2 - ab.2 * ac.1;
        let cy = ab.2 * ac.0 - ab.0 * ac.2;
        let cz = ab.0 * ac.1 - ab.1 * ac.0;
        area += 0.5 * (cx * cx + cy * cy + cz * cz).sqrt();
        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            edges.insert((u.min(v), u.max(v)));
        }
    }
    let v_count = mesh.vertices.len() as i64;
    let e_count = edges.len() as i64;
    let f_count = mesh.triangles.len() as i64;
    MeshMetrics {
        bbox_min: min,
        bbox_max: max,
        volume: (vol6 / 6.0).abs(),
        surface_area: area,
        euler_characteristic: v_count - e_count + f_count,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn box_volume_and_euler_hold(x in 0.5f64..100.0, y in 0.5f64..100.0, z in 0.5f64..100.0) {
            let m = analyze_mesh(&make_box(x, y, z, false));
            prop_assert!((m.volume - x * y * z).abs() < 1e-6);
            prop_assert_eq!(m.euler_characteristic, 2);
        }
    }
}
