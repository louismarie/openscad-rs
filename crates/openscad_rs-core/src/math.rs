use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use std::ops::{Add, Neg, Sub};

/// 3D vector / point with `f64` coordinates.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Vec3(pub f64, pub f64, pub f64);

impl Add for Vec3 {
    type Output = Self;

    #[inline]
    fn add(self, other: Self) -> Self {
        Self(self.0 + other.0, self.1 + other.1, self.2 + other.2)
    }
}

impl Sub for Vec3 {
    type Output = Self;

    #[inline]
    fn sub(self, other: Self) -> Self {
        Self(self.0 - other.0, self.1 - other.1, self.2 - other.2)
    }
}

impl Neg for Vec3 {
    type Output = Self;

    #[inline]
    fn neg(self) -> Self {
        Self(-self.0, -self.1, -self.2)
    }
}

impl Vec3 {
    pub const ZERO: Self = Self(0.0, 0.0, 0.0);

    #[inline]
    pub fn scale(self, s: f64) -> Self {
        Self(self.0 * s, self.1 * s, self.2 * s)
    }

    #[inline]
    pub fn dot(self, other: Self) -> f64 {
        self.0 * other.0 + self.1 * other.1 + self.2 * other.2
    }

    #[inline]
    pub fn cross(self, other: Self) -> Self {
        Self(
            self.1 * other.2 - self.2 * other.1,
            self.2 * other.0 - self.0 * other.2,
            self.0 * other.1 - self.1 * other.0,
        )
    }

    #[inline]
    pub fn length_sq(self) -> f64 {
        self.dot(self)
    }

    #[inline]
    pub fn length(self) -> f64 {
        self.length_sq().sqrt()
    }

    #[inline]
    pub fn normalize(self) -> Option<Self> {
        let len = self.length();
        if len > 1e-12 && len.is_finite() {
            Some(self.scale(1.0 / len))
        } else {
            None
        }
    }

    #[inline]
    pub fn lerp(self, other: Self, t: f64) -> Self {
        Self(
            self.0 + (other.0 - self.0) * t,
            self.1 + (other.1 - self.1) * t,
            self.2 + (other.2 - self.2) * t,
        )
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.0.is_finite() && self.1.is_finite() && self.2.is_finite()
    }

    #[inline]
    pub fn to_array(self) -> [f64; 3] {
        [self.0, self.1, self.2]
    }
}

/// 2D point / vector with `f64` coordinates.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Vec2(pub f64, pub f64);

impl Sub for Vec2 {
    type Output = Self;

    #[inline]
    fn sub(self, other: Self) -> Self {
        Self(self.0 - other.0, self.1 - other.1)
    }
}

impl Vec2 {
    #[inline]
    pub fn cross(self, other: Self) -> f64 {
        self.0 * other.1 - self.1 * other.0
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.0.is_finite() && self.1.is_finite()
    }
}

/// Axis-aligned bounding box in 3D.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aabb {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl Aabb {
    pub fn empty() -> Self {
        Self {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        }
    }

    pub fn is_empty(&self) -> bool {
        self.min[0] > self.max[0] || self.min[1] > self.max[1] || self.min[2] > self.max[2]
    }

    pub fn expand_point(&mut self, p: Vec3) {
        self.min[0] = self.min[0].min(p.0);
        self.min[1] = self.min[1].min(p.1);
        self.min[2] = self.min[2].min(p.2);
        self.max[0] = self.max[0].max(p.0);
        self.max[1] = self.max[1].max(p.1);
        self.max[2] = self.max[2].max(p.2);
    }

    pub fn expand_aabb(&mut self, other: &Self) {
        if other.is_empty() {
            return;
        }
        self.min[0] = self.min[0].min(other.min[0]);
        self.min[1] = self.min[1].min(other.min[1]);
        self.min[2] = self.min[2].min(other.min[2]);
        self.max[0] = self.max[0].max(other.max[0]);
        self.max[1] = self.max[1].max(other.max[1]);
        self.max[2] = self.max[2].max(other.max[2]);
    }

    /// Returns true if two AABBs overlap or touch within `eps`.
    pub fn overlaps(&self, other: &Self, eps: f64) -> bool {
        if self.is_empty() || other.is_empty() {
            return false;
        }
        self.min[0] <= other.max[0] + eps
            && self.max[0] + eps >= other.min[0]
            && self.min[1] <= other.max[1] + eps
            && self.max[1] + eps >= other.min[1]
            && self.min[2] <= other.max[2] + eps
            && self.max[2] + eps >= other.min[2]
    }

    pub fn contains_point(&self, p: Vec3, eps: f64) -> bool {
        if self.is_empty() {
            return false;
        }
        p.0 >= self.min[0] - eps
            && p.0 <= self.max[0] + eps
            && p.1 >= self.min[1] - eps
            && p.1 <= self.max[1] + eps
            && p.2 >= self.min[2] - eps
            && p.2 <= self.max[2] + eps
    }

    /// Compute the conservative intersection of two AABBs using spatial tolerance `eps`.
    ///
    /// Returns [`Aabb::empty`] only when the two boxes are separated by strictly more than `eps`
    /// along at least one axis, guaranteeing zero false negatives for touching geometry.
    pub fn intersect_conservative(&self, other: &Self, eps: f64) -> Self {
        if !self.overlaps(other, eps) {
            return Self::empty();
        }
        let mut min = [0.0; 3];
        let mut max = [0.0; 3];
        for k in 0..3 {
            let lo = self.min[k].max(other.min[k]);
            let hi = self.max[k].min(other.max[k]);
            if lo <= hi {
                min[k] = lo;
                max[k] = hi;
            } else {
                let mid = 0.5 * (lo + hi);
                min[k] = mid;
                max[k] = mid;
            }
        }
        Self { min, max }
    }

    /// Conservatively transform this AABB by an affine matrix `mat` using all 8 box corners.
    pub fn transform(&self, mat: &Mat4) -> Self {
        if self.is_empty() {
            return Self::empty();
        }
        let mut out = Self::empty();
        for &x in &[self.min[0], self.max[0]] {
            for &y in &[self.min[1], self.max[1]] {
                for &z in &[self.min[2], self.max[2]] {
                    let p = mat.transform_point(Vec3(x, y, z));
                    if p.is_finite() {
                        out.expand_point(p);
                    }
                }
            }
        }
        out
    }
}

/// 4x4 affine transformation matrix (row-major).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mat4 {
    pub m: [[f64; 4]; 4],
}

impl Mat4 {
    pub fn identity() -> Self {
        Self {
            m: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    pub fn translate(dx: f64, dy: f64, dz: f64) -> Self {
        Self {
            m: [
                [1.0, 0.0, 0.0, dx],
                [0.0, 1.0, 0.0, dy],
                [0.0, 0.0, 1.0, dz],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    pub fn scale(sx: f64, sy: f64, sz: f64) -> Self {
        Self {
            m: [
                [sx, 0.0, 0.0, 0.0],
                [0.0, sy, 0.0, 0.0],
                [0.0, 0.0, sz, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    pub fn rotate_x_deg(deg: f64) -> Self {
        let rad = deg * PI / 180.0;
        let (s, c) = rad.sin_cos();
        Self {
            m: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, c, -s, 0.0],
                [0.0, s, c, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    pub fn rotate_y_deg(deg: f64) -> Self {
        let rad = deg * PI / 180.0;
        let (s, c) = rad.sin_cos();
        Self {
            m: [
                [c, 0.0, s, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [-s, 0.0, c, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    pub fn rotate_z_deg(deg: f64) -> Self {
        let rad = deg * PI / 180.0;
        let (s, c) = rad.sin_cos();
        Self {
            m: [
                [c, -s, 0.0, 0.0],
                [s, c, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    /// OpenSCAD Euler rotation `rotate([ax, ay, az])` = `Rz(az) * Ry(ay) * Rx(ax)`.
    pub fn rotate_euler_deg(ax: f64, ay: f64, az: f64) -> Self {
        Self::rotate_z_deg(az)
            .mul(&Self::rotate_y_deg(ay))
            .mul(&Self::rotate_x_deg(ax))
    }

    /// Rodrigues axis-angle rotation around arbitrary vector `axis` by `deg` degrees.
    pub fn rotate_axis_deg(deg: f64, axis: Vec3) -> Self {
        let Some(u) = axis.normalize() else {
            return Self::identity();
        };
        let rad = deg * PI / 180.0;
        let (s, c) = rad.sin_cos();
        let t = 1.0 - c;
        let (x, y, z) = (u.0, u.1, u.2);
        Self {
            m: [
                [t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0.0],
                [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0.0],
                [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    /// Householder reflection matrix across plane through origin with normal `v`.
    pub fn mirror(v: Vec3) -> Self {
        let Some(n) = v.normalize() else {
            return Self::identity();
        };
        let (x, y, z) = (n.0, n.1, n.2);
        Self {
            m: [
                [1.0 - 2.0 * x * x, -2.0 * x * y, -2.0 * x * z, 0.0],
                [-2.0 * y * x, 1.0 - 2.0 * y * y, -2.0 * y * z, 0.0],
                [-2.0 * z * x, -2.0 * z * y, 1.0 - 2.0 * z * z, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    pub fn mul(&self, rhs: &Self) -> Self {
        let mut out = [[0.0; 4]; 4];
        for (i, out_row) in out.iter_mut().enumerate() {
            let Some(a_row) = self.m.get(i) else {
                continue;
            };
            for (j, cell) in out_row.iter_mut().enumerate() {
                let mut sum = 0.0;
                for (k, &a_ik) in a_row.iter().enumerate() {
                    if let Some(b_row) = rhs.m.get(k) {
                        if let Some(&b_kj) = b_row.get(j) {
                            sum += a_ik * b_kj;
                        }
                    }
                }
                *cell = sum;
            }
        }
        Self { m: out }
    }

    pub fn transform_point(&self, p: Vec3) -> Vec3 {
        let x = self.m[0][0] * p.0 + self.m[0][1] * p.1 + self.m[0][2] * p.2 + self.m[0][3];
        let y = self.m[1][0] * p.0 + self.m[1][1] * p.1 + self.m[1][2] * p.2 + self.m[1][3];
        let z = self.m[2][0] * p.0 + self.m[2][1] * p.1 + self.m[2][2] * p.2 + self.m[2][3];
        let w = self.m[3][0] * p.0 + self.m[3][1] * p.1 + self.m[3][2] * p.2 + self.m[3][3];
        if w.abs() > 1e-12 && (w - 1.0).abs() > 1e-12 {
            Vec3(x / w, y / w, z / w)
        } else {
            Vec3(x, y, z)
        }
    }

    /// Determinant of the upper-left 3x3 linear submatrix.
    pub fn det3(&self) -> f64 {
        let a = self.m[0][0];
        let b = self.m[0][1];
        let c = self.m[0][2];
        let d = self.m[1][0];
        let e = self.m[1][1];
        let f = self.m[1][2];
        let g = self.m[2][0];
        let h = self.m[2][1];
        let i = self.m[2][2];
        a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    }

    /// Return `true` if every matrix entry is finite.
    pub fn is_finite(&self) -> bool {
        self.m
            .iter()
            .all(|row| row.iter().all(|cell| cell.is_finite()))
    }

    /// Return `true` if every entry is within `eps` of the 4x4 identity matrix.
    pub fn is_identity(&self, eps: f64) -> bool {
        let id = Self::identity().m;
        for r in 0..4 {
            for c in 0..4 {
                if (self.m[r][c] - id[r][c]).abs() > eps {
                    return false;
                }
            }
        }
        true
    }

    /// Return `true` if the matrix is non-finite or collapses 3D volume (`|det3| <= eps`).
    pub fn is_singular(&self, eps: f64) -> bool {
        !self.is_finite() || self.det3().abs() <= eps
    }
}

/// Deterministic spatial quantization key for vertex welding (1e-6 precision).
pub const WELD_SCALE: f64 = 1_000_000.0;

#[inline]
pub fn quantize_vec3(v: Vec3) -> (i64, i64, i64) {
    let q = |x: f64| -> i64 {
        let val = if x.abs() < 1e-11 { 0.0 } else { x };
        (val * WELD_SCALE).round().clamp(-9e15, 9e15) as i64
    };
    (q(v.0), q(v.1), q(v.2))
}

#[inline]
pub fn deg_to_rad(deg: f64) -> f64 {
    deg * PI / 180.0
}

#[inline]
pub fn rad_to_deg(rad: f64) -> f64 {
    rad * 180.0 / PI
}
