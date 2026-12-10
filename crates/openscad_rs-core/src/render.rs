use crate::error::{ScadError, ScadResult};
use crate::import3mf::inflate_raw;
use crate::math::{deg_to_rad, Mat4, Vec3};
use crate::mesh::TriangleMesh;
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// OpenSCAD classic cream preview background (`#ffffe5`).
pub const OPENSCAD_DEFAULT_BG: [u8; 3] = [255, 255, 229];

/// OpenSCAD classic yellow/gold default solid color (`#f9d72c`).
pub const OPENSCAD_DEFAULT_COLOR: [u8; 4] = [249, 215, 44, 255];

/// Maximum supported image dimension along either axis (DoS safety bound).
pub const MAX_RENDER_DIM: u32 = 4096;

/// Maximum supported pixel count (`4096 * 4096`).
pub const MAX_RENDER_PIXELS: usize = 16_777_216;

/// Camera projection mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ProjectionMode {
    Perspective,
    Orthographic,
}

/// Surface shading style for the software rasterizer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ShadingMode {
    /// Crease-angle smooth vertex normals with Blinn-Phong directional lighting.
    Phong,
    /// Per-triangle flat normals with directional lighting.
    Flat,
    /// Hidden-line depth-buffered wireframe overlay.
    Wireframe,
}

/// Camera configuration matching OpenSCAD `--camera` conventions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum CameraSpec {
    /// Auto-frame bounding sphere using classic OpenSCAD isometric view (`rx=55, ry=0, rz=25`).
    Auto,
    /// OpenSCAD 7-value gimbal camera: `tx,ty,tz,rx,ry,rz,dist` (`dist <= 0` auto-computes distance).
    Gimbal {
        target: Vec3,
        rot_deg: Vec3,
        distance: f64,
    },
    /// OpenSCAD 6-value eye/center camera: `eyex,eyey,eyez,centerx,centery,centerz`.
    LookAt { eye: Vec3, center: Vec3 },
}

/// Configuration for headless 3D PNG preview rendering.
#[derive(Debug, Clone)]
pub struct RenderOptions {
    pub width: u32,
    pub height: u32,
    pub camera: CameraSpec,
    pub projection: ProjectionMode,
    pub shading: ShadingMode,
    pub draw_edges: bool,
    pub background: [u8; 3],
    pub default_color: [u8; 4],
    pub fov_deg: f64,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            width: 800,
            height: 600,
            camera: CameraSpec::Auto,
            projection: ProjectionMode::Perspective,
            shading: ShadingMode::Phong,
            draw_edges: false,
            background: OPENSCAD_DEFAULT_BG,
            default_color: OPENSCAD_DEFAULT_COLOR,
            fov_deg: 22.5,
        }
    }
}

/// Rendered PNG payload and rasterization coverage metrics.
#[derive(Debug, Clone)]
pub struct RenderOutput {
    pub png_bytes: Vec<u8>,
    pub width: u32,
    pub height: u32,
    pub rendered_triangles: usize,
    pub covered_pixels: usize,
    pub total_pixels: usize,
    pub coverage_ratio: f64,
    pub distinct_colors: usize,
}

/// Per-quadrant metrics inside a 2×2 orthographic + isometric contact sheet.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ViewPanelMetrics {
    pub name: String,
    pub projection: ProjectionMode,
    pub rendered_triangles: usize,
    pub covered_pixels: usize,
    pub total_pixels: usize,
    pub coverage_ratio: f64,
}

/// Rendered 2×2 4-view (Front / Top / Right / Isometric) PNG contact sheet.
#[derive(Debug, Clone)]
pub struct ContactSheetOutput {
    pub png_bytes: Vec<u8>,
    pub width: u32,
    pub height: u32,
    pub rendered_triangles: usize,
    pub covered_pixels: usize,
    pub total_pixels: usize,
    pub coverage_ratio: f64,
    pub distinct_colors: usize,
    pub views: [ViewPanelMetrics; 4],
}

/// Decoded PNG validation metadata produced by [`inspect_png`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PngInfo {
    pub width: u32,
    pub height: u32,
    pub bit_depth: u8,
    pub color_type: u8,
    pub chunk_count: usize,
    pub total_pixels: usize,
    pub non_background_pixels: usize,
    pub distinct_colors: usize,
}

/// Parse an OpenSCAD `--imgsize W,H` (or `WxH`) string with safety bounds.
pub fn parse_imgsize(spec: &str) -> ScadResult<(u32, u32)> {
    let trimmed = spec.trim();
    let parts: Vec<&str> = if trimmed.contains(',') {
        trimmed.split(',').collect()
    } else if trimmed.contains('x') {
        trimmed.split('x').collect()
    } else if trimmed.contains('X') {
        trimmed.split('X').collect()
    } else {
        return Err(ScadError::ExportError(format!(
            "invalid --imgsize '{spec}': expected WIDTH,HEIGHT (e.g. 800,600)"
        )));
    };
    if parts.len() != 2 {
        return Err(ScadError::ExportError(format!(
            "invalid --imgsize '{spec}': expected exactly 2 integers"
        )));
    }
    let w: u32 = parts
        .first()
        .ok_or_else(|| ScadError::ExportError("missing image width".to_string()))?
        .trim()
        .parse()
        .map_err(|_| ScadError::ExportError(format!("invalid image width in '{spec}'")))?;
    let h: u32 = parts
        .get(1)
        .ok_or_else(|| ScadError::ExportError("missing image height".to_string()))?
        .trim()
        .parse()
        .map_err(|_| ScadError::ExportError(format!("invalid image height in '{spec}'")))?;
    validate_dimensions(w, h)?;
    Ok((w, h))
}

/// Parse an OpenSCAD `--camera` specification (6-value look-at or 7-value gimbal).
pub fn parse_camera(spec: &str) -> ScadResult<CameraSpec> {
    let vals: Result<Vec<f64>, _> = spec.split(',').map(|s| s.trim().parse::<f64>()).collect();
    let nums = vals.map_err(|_| {
        ScadError::ExportError(format!(
            "invalid --camera '{spec}': expected 6 or 7 comma-separated numbers"
        ))
    })?;
    if nums.iter().any(|v| !v.is_finite()) {
        return Err(ScadError::ExportError(format!(
            "invalid --camera '{spec}': non-finite value"
        )));
    }
    match nums.as_slice() {
        [ex, ey, ez, cx, cy, cz] => Ok(CameraSpec::LookAt {
            eye: Vec3(*ex, *ey, *ez),
            center: Vec3(*cx, *cy, *cz),
        }),
        [tx, ty, tz, rx, ry, rz, dist] => Ok(CameraSpec::Gimbal {
            target: Vec3(*tx, *ty, *tz),
            rot_deg: Vec3(*rx, *ry, *rz),
            distance: *dist,
        }),
        _ => Err(ScadError::ExportError(format!(
            "invalid --camera '{spec}': expected 6 (eye,center) or 7 (tx,ty,tz,rx,ry,rz,dist) values, got {}",
            nums.len()
        ))),
    }
}

/// Parse `--projection` (`p`/`perspective` or `o`/`ortho`/`orthographic`).
pub fn parse_projection(spec: &str) -> ScadResult<ProjectionMode> {
    match spec.trim().to_ascii_lowercase().as_str() {
        "p" | "persp" | "perspective" => Ok(ProjectionMode::Perspective),
        "o" | "ortho" | "orthographic" => Ok(ProjectionMode::Orthographic),
        _ => Err(ScadError::ExportError(format!(
            "invalid --projection '{spec}': expected 'perspective' (p) or 'ortho' (o)"
        ))),
    }
}

/// Parse `--shading` (`phong`, `flat`, or `wireframe`).
pub fn parse_shading(spec: &str) -> ScadResult<ShadingMode> {
    match spec.trim().to_ascii_lowercase().as_str() {
        "phong" | "smooth" => Ok(ShadingMode::Phong),
        "flat" => Ok(ShadingMode::Flat),
        "wireframe" | "wire" => Ok(ShadingMode::Wireframe),
        _ => Err(ScadError::ExportError(format!(
            "invalid --shading '{spec}': expected 'phong', 'flat', or 'wireframe'"
        ))),
    }
}

fn validate_dimensions(width: u32, height: u32) -> ScadResult<()> {
    if width == 0 || height == 0 {
        return Err(ScadError::ExportError(
            "render image dimensions must be positive".to_string(),
        ));
    }
    if width > MAX_RENDER_DIM || height > MAX_RENDER_DIM {
        return Err(ScadError::LimitExceeded(format!(
            "render image dimension {width}x{height} exceeds maximum {MAX_RENDER_DIM}"
        )));
    }
    let pixels = (width as usize).saturating_mul(height as usize);
    if pixels > MAX_RENDER_PIXELS {
        return Err(ScadError::LimitExceeded(format!(
            "render pixel count {pixels} exceeds maximum {MAX_RENDER_PIXELS}"
        )));
    }
    Ok(())
}

#[derive(Debug, Clone, Copy)]
struct CameraFrame {
    eye: Vec3,
    right: Vec3,
    up: Vec3,
    forward: Vec3,
    distance: f64,
}

fn build_camera_frame(mesh: &TriangleMesh, opts: &RenderOptions) -> CameraFrame {
    let aabb = mesh.aabb();
    let (center, radius) = if aabb.is_empty() {
        (Vec3::ZERO, 10.0)
    } else {
        let c = Vec3(
            0.5 * (aabb.min[0] + aabb.max[0]),
            0.5 * (aabb.min[1] + aabb.max[1]),
            0.5 * (aabb.min[2] + aabb.max[2]),
        );
        let mut r_sq = 0.0f64;
        for &v in &mesh.vertices {
            let d2 = (v - c).length_sq();
            if d2.is_finite() && d2 > r_sq {
                r_sq = d2;
            }
        }
        let r = if r_sq > 1e-12 {
            r_sq.sqrt()
        } else {
            let diag = Vec3(
                aabb.max[0] - aabb.min[0],
                aabb.max[1] - aabb.min[1],
                aabb.max[2] - aabb.min[2],
            );
            (0.5 * diag.length()).max(1e-3)
        };
        (c, r)
    };

    let fov_rad = deg_to_rad(opts.fov_deg.clamp(5.0, 120.0));
    let half_fov_sin = (fov_rad * 0.5).sin().max(1e-3);
    let auto_dist = (radius / half_fov_sin) * 1.18;

    match opts.camera {
        CameraSpec::Auto => gimbal_frame(center, Vec3(55.0, 0.0, 25.0), auto_dist),
        CameraSpec::Gimbal {
            target,
            rot_deg,
            distance,
        } => {
            let dist = if distance > 1e-6 { distance } else { auto_dist };
            gimbal_frame(target, rot_deg, dist)
        }
        CameraSpec::LookAt { eye, center: tgt } => {
            let delta = tgt - eye;
            let dist = delta.length();
            if dist <= 1e-9 {
                gimbal_frame(tgt, Vec3(55.0, 0.0, 25.0), auto_dist)
            } else {
                let forward = delta.scale(1.0 / dist);
                let world_up = if forward.2.abs() > 0.995 {
                    Vec3(0.0, 1.0, 0.0)
                } else {
                    Vec3(0.0, 0.0, 1.0)
                };
                let right = forward
                    .cross(world_up)
                    .normalize()
                    .unwrap_or(Vec3(1.0, 0.0, 0.0));
                let up = right
                    .cross(forward)
                    .normalize()
                    .unwrap_or(Vec3(0.0, 1.0, 0.0));
                CameraFrame {
                    eye,
                    right,
                    up,
                    forward,
                    distance: dist,
                }
            }
        }
    }
}

fn gimbal_frame(target: Vec3, rot_deg: Vec3, distance: f64) -> CameraFrame {
    let rot = Mat4::rotate_euler_deg(rot_deg.0, rot_deg.1, rot_deg.2);
    let right = rot
        .transform_point(Vec3(1.0, 0.0, 0.0))
        .normalize()
        .unwrap_or(Vec3(1.0, 0.0, 0.0));
    let up = rot
        .transform_point(Vec3(0.0, 1.0, 0.0))
        .normalize()
        .unwrap_or(Vec3(0.0, 1.0, 0.0));
    let back = rot
        .transform_point(Vec3(0.0, 0.0, 1.0))
        .normalize()
        .unwrap_or(Vec3(0.0, 0.0, 1.0));
    let forward = -back;
    let eye = target + back.scale(distance);
    CameraFrame {
        eye,
        right,
        up,
        forward,
        distance,
    }
}

#[derive(Debug, Clone, Copy)]
struct CamVert {
    pos: Vec3,    // camera-space (x=right, y=up, z=depth forward > 0)
    normal: Vec3, // camera-space unit normal
}

#[derive(Debug, Clone, Copy)]
struct ScreenVert {
    x: f64,
    y: f64,
    z: f64, // positive camera-space depth (smaller is closer)
    normal: Vec3,
}

#[derive(Debug, Clone, Copy)]
struct ProjectedTri {
    v0: ScreenVert,
    v1: ScreenVert,
    v2: ScreenVert,
    color: [u8; 4],
    centroid_z: f64,
}

/// Compute crease-angle smooth vertex normals for Phong shading (or face normals for flat shading).
fn compute_corner_normals(mesh: &TriangleMesh, smooth: bool) -> Vec<[Vec3; 3]> {
    let tri_count = mesh.triangles.len();
    let mut face_normals = Vec::with_capacity(tri_count);
    for &[i0, i1, i2] in &mesh.triangles {
        let n = match (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) {
            (Some(&a), Some(&b), Some(&c)) => (b - a)
                .cross(c - a)
                .normalize()
                .unwrap_or(Vec3(0.0, 0.0, 1.0)),
            _ => Vec3(0.0, 0.0, 1.0),
        };
        face_normals.push(n);
    }

    if !smooth || tri_count == 0 {
        return face_normals.into_iter().map(|n| [n, n, n]).collect();
    }

    // Build deterministic per-vertex incident face lists.
    let mut vert_faces: Vec<Vec<usize>> = vec![Vec::new(); mesh.vertices.len()];
    for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        for idx in [i0, i1, i2] {
            if let Some(list) = vert_faces.get_mut(idx) {
                if list.len() < 32 {
                    list.push(ti);
                }
            }
        }
    }

    // Crease cosine threshold (~36.8 degrees): keeps CAD sharp edges crisp while smoothing curves.
    const CREASE_COS: f64 = 0.80;
    let mut out = Vec::with_capacity(tri_count);
    for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        let fn_i = face_normals.get(ti).copied().unwrap_or(Vec3(0.0, 0.0, 1.0));
        let mut corner = [fn_i; 3];
        for (slot, vi) in corner.iter_mut().zip([i0, i1, i2]) {
            if let Some(adj) = vert_faces.get(vi) {
                let mut acc = Vec3::ZERO;
                for &other_ti in adj {
                    if let Some(&fn_j) = face_normals.get(other_ti) {
                        if fn_i.dot(fn_j) >= CREASE_COS {
                            acc = acc + fn_j;
                        }
                    }
                }
                if let Some(unit) = acc.normalize() {
                    *slot = unit;
                }
            }
        }
        out.push(corner);
    }
    out
}

/// Clip a camera-space triangle against near plane `z >= z_near`.
/// Returns 0, 1, or 2 clipped triangles.
fn clip_near_plane(
    v0: CamVert,
    v1: CamVert,
    v2: CamVert,
    z_near: f64,
) -> ([Option<[CamVert; 3]>; 2], usize) {
    let verts = [v0, v1, v2];
    let inside = [v0.pos.2 >= z_near, v1.pos.2 >= z_near, v2.pos.2 >= z_near];
    let in_count = inside.iter().filter(|&&b| b).count();
    if in_count == 3 {
        return ([Some(verts), None], 1);
    }
    if in_count == 0 {
        return ([None, None], 0);
    }

    let mut poly = [v0; 4];
    let mut poly_len = 0usize;
    for i in 0..3 {
        let j = (i + 1) % 3;
        let (Some(&a), Some(&b)) = (verts.get(i), verts.get(j)) else {
            continue;
        };
        let a_in = inside.get(i).copied().unwrap_or(false);
        let b_in = inside.get(j).copied().unwrap_or(false);
        if a_in {
            if let Some(slot) = poly.get_mut(poly_len) {
                *slot = a;
                poly_len += 1;
            }
        }
        if a_in != b_in {
            let dz = b.pos.2 - a.pos.2;
            let t = if dz.abs() > 1e-12 {
                ((z_near - a.pos.2) / dz).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let pos = a.pos.lerp(b.pos, t);
            let normal = a.normal.lerp(b.normal, t).normalize().unwrap_or(a.normal);
            if let Some(slot) = poly.get_mut(poly_len) {
                *slot = CamVert { pos, normal };
                poly_len += 1;
            }
        }
    }

    if poly_len == 3 {
        ([Some([poly[0], poly[1], poly[2]]), None], 1)
    } else if poly_len == 4 {
        (
            [
                Some([poly[0], poly[1], poly[2]]),
                Some([poly[0], poly[2], poly[3]]),
            ],
            2,
        )
    } else {
        ([None, None], 0)
    }
}

#[inline]
fn shade_blinn_phong(normal_cam: Vec3, base_rgb: [u8; 3]) -> [u8; 3] {
    // Camera-space lighting: key upper-left-front, fill lower-right-front, Blinn-Phong specular.
    // Pre-normalized unit light vectors:
    // key  = normalize(-0.42, 0.58, 0.70)
    // fill = normalize(0.65, -0.30, 0.70)
    // half = normalize(key + (0, 0, 1))
    const KEY: Vec3 = Vec3(-0.419_642_7, 0.579_506_6, 0.699_404_5);
    const FILL: Vec3 = Vec3(0.648_963_4, -0.299_521_6, 0.698_883_7);
    const HALF: Vec3 = Vec3(-0.227_700_6, 0.314_443_6, 0.921_551_3);

    let n = if normal_cam.2 < 0.0 {
        -normal_cam
    } else {
        normal_cam
    };
    let n_dot_k = n.dot(KEY).max(0.0);
    let n_dot_f = n.dot(FILL).max(0.0);
    let n_dot_h = n.dot(HALF).max(0.0);
    // Fast x^24 specular exponent via squaring chain: x^2 -> x^4 -> x^8 -> x^16 * x^8.
    let s2 = n_dot_h * n_dot_h;
    let s4 = s2 * s2;
    let s8 = s4 * s4;
    let spec = if n_dot_k > 0.0 {
        0.20 * (s8 * s8 * s8)
    } else {
        0.0
    };

    let diffuse = 0.24 + 0.64 * n_dot_k + 0.22 * n_dot_f;
    let r = (f64::from(base_rgb[0]) * diffuse + 255.0 * spec).clamp(0.0, 255.0) as u8;
    let g = (f64::from(base_rgb[1]) * diffuse + 255.0 * spec).clamp(0.0, 255.0) as u8;
    let b = (f64::from(base_rgb[2]) * diffuse + 255.0 * spec).clamp(0.0, 255.0) as u8;
    [r, g, b]
}

#[inline]
fn blend_pixel(dst: [u8; 3], src: [u8; 3], alpha: f64) -> [u8; 3] {
    let inv = 1.0 - alpha;
    [
        (f64::from(src[0]) * alpha + f64::from(dst[0]) * inv).clamp(0.0, 255.0) as u8,
        (f64::from(src[1]) * alpha + f64::from(dst[1]) * inv).clamp(0.0, 255.0) as u8,
        (f64::from(src[2]) * alpha + f64::from(dst[2]) * inv).clamp(0.0, 255.0) as u8,
    ]
}

struct PanelBuffer {
    rgb: Vec<u8>,
    width: usize,
    height: usize,
    rendered_triangles: usize,
    covered_pixels: usize,
    packed_colors: Vec<u32>,
}

#[allow(clippy::too_many_arguments)]
fn rasterize_panel_buffer(
    mesh: &TriangleMesh,
    corner_normals: &[[Vec3; 3]],
    width: usize,
    height: usize,
    cam: CameraFrame,
    projection: ProjectionMode,
    ortho_scale_override: Option<f64>,
    opts: &RenderOptions,
) -> PanelBuffer {
    let total_pixels = width.saturating_mul(height);
    let mut rgb = vec![0u8; total_pixels.saturating_mul(3)];
    for px in rgb.as_chunks_mut::<3>().0 {
        *px = opts.background;
    }
    let mut zbuf = vec![f32::INFINITY; total_pixels];
    let mut rendered_triangles = 0usize;

    if !mesh.is_empty() && width > 0 && height > 0 {
        let mut panel_opts = opts.clone();
        panel_opts.projection = projection;

        let wf = width as f64;
        let hf = height as f64;
        let half_w = wf * 0.5;
        let half_h = hf * 0.5;
        let min_dim = wf.min(hf);
        let fov_rad = deg_to_rad(opts.fov_deg.clamp(5.0, 120.0));
        let half_fov_tan = (fov_rad * 0.5).tan().max(1e-4);
        let persp_focal = (min_dim * 0.5) / half_fov_tan;
        let ortho_scale = ortho_scale_override
            .unwrap_or_else(|| (min_dim * 0.5) / (cam.distance * half_fov_tan).max(1e-6));
        let z_near = (cam.distance * 1e-4).max(1e-4);

        let to_cam = |p: Vec3, n: Vec3| -> CamVert {
            let rel = p - cam.eye;
            CamVert {
                pos: Vec3(rel.dot(cam.right), rel.dot(cam.up), rel.dot(cam.forward)),
                normal: Vec3(n.dot(cam.right), n.dot(cam.up), -n.dot(cam.forward)),
            }
        };

        let project = |v: CamVert| -> ScreenVert {
            match projection {
                ProjectionMode::Perspective => {
                    let inv_z = persp_focal / v.pos.2.max(z_near);
                    ScreenVert {
                        x: v.pos.0 * inv_z + half_w,
                        y: half_h - v.pos.1 * inv_z,
                        z: v.pos.2,
                        normal: v.normal,
                    }
                }
                ProjectionMode::Orthographic => ScreenVert {
                    x: v.pos.0 * ortho_scale + half_w,
                    y: half_h - v.pos.1 * ortho_scale,
                    z: v.pos.2,
                    normal: v.normal,
                },
            }
        };

        let mut opaque_tris: Vec<ProjectedTri> = Vec::with_capacity(mesh.triangles.len());
        let mut alpha_tris: Vec<ProjectedTri> = Vec::new();

        for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
            let (Some(&p0), Some(&p1), Some(&p2)) = (
                mesh.vertices.get(i0),
                mesh.vertices.get(i1),
                mesh.vertices.get(i2),
            ) else {
                continue;
            };
            let cn = corner_normals
                .get(ti)
                .copied()
                .unwrap_or([Vec3(0.0, 0.0, 1.0); 3]);
            let c0 = to_cam(p0, cn[0]);
            let c1 = to_cam(p1, cn[1]);
            let c2 = to_cam(p2, cn[2]);
            let color = mesh.color_of(ti).unwrap_or(opts.default_color);
            if color[3] == 0 {
                continue;
            }

            let clipped = match projection {
                ProjectionMode::Perspective => clip_near_plane(c0, c1, c2, z_near),
                ProjectionMode::Orthographic => ([Some([c0, c1, c2]), None], 1),
            };
            for piece in clipped.0.into_iter().take(clipped.1).flatten() {
                let s0 = project(piece[0]);
                let s1 = project(piece[1]);
                let s2 = project(piece[2]);
                // Front-facing CCW screen signed area (Y goes down -> flip sign).
                let double_area = (s1.x - s0.x) * (s0.y - s2.y) - (s1.y - s0.y) * (s0.x - s2.x);
                if double_area.abs() < 1e-5 {
                    continue;
                }
                // Backface cull for solid shading when outward-wound triangle faces away.
                if double_area < 0.0 && opts.shading != ShadingMode::Wireframe {
                    continue;
                }
                let ptri = ProjectedTri {
                    v0: s0,
                    v1: s1,
                    v2: s2,
                    color,
                    centroid_z: (s0.z + s1.z + s2.z) / 3.0,
                };
                if color[3] == 255 {
                    opaque_tris.push(ptri);
                } else {
                    alpha_tris.push(ptri);
                }
            }
        }

        // Rasterize opaque triangles with depth testing.
        for tri in &opaque_tris {
            if rasterize_triangle(tri, width, height, &panel_opts, &mut rgb, &mut zbuf, true) {
                rendered_triangles += 1;
            }
        }

        // Rasterize semi-transparent triangles back-to-front over opaque depth buffer.
        if !alpha_tris.is_empty() {
            alpha_tris.sort_by(|a, b| b.centroid_z.total_cmp(&a.centroid_z));
            for tri in &alpha_tris {
                if rasterize_triangle(tri, width, height, &panel_opts, &mut rgb, &mut zbuf, false) {
                    rendered_triangles += 1;
                }
            }
        }
    }

    let mut covered_pixels = 0usize;
    let mut packed_colors: Vec<u32> = Vec::with_capacity(total_pixels / 4);
    for (&z, &p) in zbuf.iter().zip(rgb.as_chunks::<3>().0) {
        if z.is_finite() || p != opts.background {
            covered_pixels += 1;
            packed_colors.push((u32::from(p[0]) << 16) | (u32::from(p[1]) << 8) | u32::from(p[2]));
        }
    }
    packed_colors.sort_unstable();
    packed_colors.dedup();

    PanelBuffer {
        rgb,
        width,
        height,
        rendered_triangles,
        covered_pixels,
        packed_colors,
    }
}

/// Build an auto-fitted orthographic camera frame and pixel scale for a given cardinal basis.
fn build_ortho_cardinal_view(
    mesh: &TriangleMesh,
    right: Vec3,
    up: Vec3,
    forward: Vec3,
    panel_w: usize,
    panel_h: usize,
) -> (CameraFrame, f64) {
    let aabb = mesh.aabb();
    if aabb.is_empty() {
        let dist = 40.0;
        return (
            CameraFrame {
                eye: -forward.scale(dist),
                right,
                up,
                forward,
                distance: dist,
            },
            1.0,
        );
    }

    let center = Vec3(
        0.5 * (aabb.min[0] + aabb.max[0]),
        0.5 * (aabb.min[1] + aabb.max[1]),
        0.5 * (aabb.min[2] + aabb.max[2]),
    );
    let half_ext = Vec3(
        0.5 * (aabb.max[0] - aabb.min[0]),
        0.5 * (aabb.max[1] - aabb.min[1]),
        0.5 * (aabb.max[2] - aabb.min[2]),
    );
    let proj_half_x =
        half_ext.0 * right.0.abs() + half_ext.1 * right.1.abs() + half_ext.2 * right.2.abs();
    let proj_half_y = half_ext.0 * up.0.abs() + half_ext.1 * up.1.abs() + half_ext.2 * up.2.abs();
    let proj_half_z =
        half_ext.0 * forward.0.abs() + half_ext.1 * forward.1.abs() + half_ext.2 * forward.2.abs();

    let dist = (proj_half_z * 2.5 + 10.0).max(1.0);
    let eye = center - forward.scale(dist);
    let scale_x = ((panel_w as f64) * 0.41) / proj_half_x.max(1e-4);
    let scale_y = ((panel_h as f64) * 0.41) / proj_half_y.max(1e-4);
    let ortho_scale = scale_x.min(scale_y);

    (
        CameraFrame {
            eye,
            right,
            up,
            forward,
            distance: dist,
        },
        ortho_scale,
    )
}

/// Minimal 5x7 bitmap glyph rows for contact-sheet quadrant labels (`FRONT`, `TOP`, `RIGHT`, `ISO`).
fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch {
        'F' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'G' => [
            0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01110,
        ],
        'H' => [
            0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001,
        ],
        'I' => [
            0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        'N' => [
            0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001,
        ],
        'O' => [
            0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        'P' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'R' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001,
        ],
        'S' => [
            0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110,
        ],
        'T' => [
            0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100,
        ],
        _ => [0; 7],
    }
}

fn draw_label_5x7(
    rgb: &mut [u8],
    img_w: usize,
    img_h: usize,
    origin_x: usize,
    origin_y: usize,
    label: &str,
    color: [u8; 3],
) {
    let mut cursor_x = origin_x;
    for ch in label.chars() {
        let rows = glyph_5x7(ch);
        for (ry, &bits) in rows.iter().enumerate() {
            let py = origin_y.saturating_add(ry);
            if py >= img_h {
                continue;
            }
            for rx in 0..5usize {
                if ((bits >> (4 - rx)) & 1) != 0 {
                    let px = cursor_x.saturating_add(rx);
                    if px < img_w {
                        let base = (py * img_w + px) * 3;
                        if let Some(dst) = rgb.get_mut(base..base + 3) {
                            dst.copy_from_slice(&color);
                        }
                    }
                }
            }
        }
        cursor_x = cursor_x.saturating_add(6);
    }
}

/// Render a 3D [`TriangleMesh`] into a deterministic pure-Rust PNG image without GPU or X11.
pub fn render_mesh_png(mesh: &TriangleMesh, opts: &RenderOptions) -> ScadResult<RenderOutput> {
    validate_dimensions(opts.width, opts.height)?;

    let width = opts.width as usize;
    let height = opts.height as usize;
    let total_pixels = width.saturating_mul(height);

    let panel = if mesh.is_empty() {
        rasterize_panel_buffer(
            mesh,
            &[],
            width,
            height,
            build_camera_frame(mesh, opts),
            opts.projection,
            None,
            opts,
        )
    } else {
        let cam = build_camera_frame(mesh, opts);
        let smooth = matches!(opts.shading, ShadingMode::Phong);
        let corner_normals = compute_corner_normals(mesh, smooth);
        rasterize_panel_buffer(
            mesh,
            &corner_normals,
            width,
            height,
            cam,
            opts.projection,
            None,
            opts,
        )
    };

    let png_bytes = encode_png_rgb(opts.width, opts.height, &panel.rgb)?;
    let coverage_ratio = if total_pixels == 0 {
        0.0
    } else {
        (panel.covered_pixels as f64) / (total_pixels as f64)
    };

    Ok(RenderOutput {
        png_bytes,
        width: opts.width,
        height: opts.height,
        rendered_triangles: panel.rendered_triangles,
        covered_pixels: panel.covered_pixels,
        total_pixels,
        coverage_ratio,
        distinct_colors: panel.packed_colors.len(),
    })
}

/// Render a deterministic 2×2 4-view orthographic + isometric contact sheet PNG
/// (Front / Top / Right / Isometric) in a single pure-Rust pass without GPU or X11.
pub fn render_contact_sheet_png(
    mesh: &TriangleMesh,
    opts: &RenderOptions,
) -> ScadResult<ContactSheetOutput> {
    validate_dimensions(opts.width, opts.height)?;
    if opts.width < 4 || opts.height < 4 {
        return Err(ScadError::ExportError(format!(
            "contact sheet dimensions {}x{} too small (minimum 4x4)",
            opts.width, opts.height
        )));
    }

    let width = opts.width as usize;
    let height = opts.height as usize;
    let left_w = width / 2;
    let right_w = width.saturating_sub(left_w);
    let top_h = height / 2;
    let bot_h = height.saturating_sub(top_h);

    let smooth = matches!(opts.shading, ShadingMode::Phong);
    let corner_normals = if mesh.is_empty() {
        Vec::new()
    } else {
        compute_corner_normals(mesh, smooth)
    };

    // Build the 4 view definitions: Front, Top, Right (all Orthographic), and Isometric.
    let (front_cam, front_scale) = build_ortho_cardinal_view(
        mesh,
        Vec3(1.0, 0.0, 0.0),
        Vec3(0.0, 0.0, 1.0),
        Vec3(0.0, 1.0, 0.0),
        left_w,
        top_h,
    );
    let (top_cam, top_scale) = build_ortho_cardinal_view(
        mesh,
        Vec3(1.0, 0.0, 0.0),
        Vec3(0.0, 1.0, 0.0),
        Vec3(0.0, 0.0, -1.0),
        right_w,
        top_h,
    );
    let (right_cam, right_scale) = build_ortho_cardinal_view(
        mesh,
        Vec3(0.0, 1.0, 0.0),
        Vec3(0.0, 0.0, 1.0),
        Vec3(-1.0, 0.0, 0.0),
        left_w,
        bot_h,
    );
    let iso_cam = build_camera_frame(mesh, opts);

    struct ViewSpec {
        name: &'static str,
        x0: usize,
        y0: usize,
        w: usize,
        h: usize,
        cam: CameraFrame,
        projection: ProjectionMode,
        ortho_scale: Option<f64>,
    }

    let specs = [
        ViewSpec {
            name: "FRONT",
            x0: 0,
            y0: 0,
            w: left_w,
            h: top_h,
            cam: front_cam,
            projection: ProjectionMode::Orthographic,
            ortho_scale: Some(front_scale),
        },
        ViewSpec {
            name: "TOP",
            x0: left_w,
            y0: 0,
            w: right_w,
            h: top_h,
            cam: top_cam,
            projection: ProjectionMode::Orthographic,
            ortho_scale: Some(top_scale),
        },
        ViewSpec {
            name: "RIGHT",
            x0: 0,
            y0: top_h,
            w: left_w,
            h: bot_h,
            cam: right_cam,
            projection: ProjectionMode::Orthographic,
            ortho_scale: Some(right_scale),
        },
        ViewSpec {
            name: "ISO",
            x0: left_w,
            y0: top_h,
            w: right_w,
            h: bot_h,
            cam: iso_cam,
            projection: opts.projection,
            ortho_scale: None,
        },
    ];

    // Rasterize all 4 quadrants in parallel (deterministic order preserved by collect).
    let panels: Vec<PanelBuffer> = specs
        .par_iter()
        .map(|spec| {
            rasterize_panel_buffer(
                mesh,
                &corner_normals,
                spec.w,
                spec.h,
                spec.cam,
                spec.projection,
                spec.ortho_scale,
                opts,
            )
        })
        .collect();

    // Composite into unified RGB framebuffer.
    let total_pixels = width.saturating_mul(height);
    let mut rgb = vec![0u8; total_pixels.saturating_mul(3)];
    let mut rendered_triangles = 0usize;
    let mut covered_pixels = 0usize;
    let mut all_colors: Vec<u32> = Vec::new();
    let mut view_metrics: Vec<ViewPanelMetrics> = Vec::with_capacity(4);

    for (spec, panel) in specs.iter().zip(panels.iter()) {
        for py in 0..panel.height {
            let src_start = py * panel.width * 3;
            let src_end = src_start + panel.width * 3;
            let dst_start = ((spec.y0 + py) * width + spec.x0) * 3;
            let dst_end = dst_start + panel.width * 3;
            if let (Some(src), Some(dst)) = (
                panel.rgb.get(src_start..src_end),
                rgb.get_mut(dst_start..dst_end),
            ) {
                dst.copy_from_slice(src);
            }
        }
        rendered_triangles += panel.rendered_triangles;
        covered_pixels += panel.covered_pixels;
        all_colors.extend_from_slice(&panel.packed_colors);

        let panel_pixels = panel.width.saturating_mul(panel.height);
        let panel_cov = if panel_pixels == 0 {
            0.0
        } else {
            (panel.covered_pixels as f64) / (panel_pixels as f64)
        };
        view_metrics.push(ViewPanelMetrics {
            name: spec.name.to_string(),
            projection: spec.projection,
            rendered_triangles: panel.rendered_triangles,
            covered_pixels: panel.covered_pixels,
            total_pixels: panel_pixels,
            coverage_ratio: panel_cov,
        });
    }

    all_colors.sort_unstable();
    all_colors.dedup();

    // Draw crisp divider lines and corner quadrant labels.
    let divider_rgb: [u8; 3] = [176, 178, 162];
    let label_rgb: [u8; 3] = [56, 60, 70];
    for y in 0..height {
        for dx in [left_w.saturating_sub(1), left_w] {
            if dx < width {
                let base = (y * width + dx) * 3;
                if let Some(px) = rgb.get_mut(base..base + 3) {
                    px.copy_from_slice(&divider_rgb);
                }
            }
        }
    }
    for dy in [top_h.saturating_sub(1), top_h] {
        if dy < height {
            for x in 0..width {
                let base = (dy * width + x) * 3;
                if let Some(px) = rgb.get_mut(base..base + 3) {
                    px.copy_from_slice(&divider_rgb);
                }
            }
        }
    }
    for spec in &specs {
        if spec.w >= 48 && spec.h >= 24 {
            draw_label_5x7(
                &mut rgb,
                width,
                height,
                spec.x0 + 8,
                spec.y0 + 8,
                spec.name,
                label_rgb,
            );
        }
    }

    let png_bytes = encode_png_rgb(opts.width, opts.height, &rgb)?;
    let coverage_ratio = if total_pixels == 0 {
        0.0
    } else {
        (covered_pixels as f64) / (total_pixels as f64)
    };

    let views: [ViewPanelMetrics; 4] = view_metrics.try_into().map_err(|_| {
        ScadError::ExportError("internal error: expected 4 contact sheet views".to_string())
    })?;

    Ok(ContactSheetOutput {
        png_bytes,
        width: opts.width,
        height: opts.height,
        rendered_triangles,
        covered_pixels,
        total_pixels,
        coverage_ratio,
        distinct_colors: all_colors.len(),
        views,
    })
}

fn rasterize_triangle(
    tri: &ProjectedTri,
    width: usize,
    height: usize,
    opts: &RenderOptions,
    rgb: &mut [u8],
    zbuf: &mut [f32],
    write_depth: bool,
) -> bool {
    let (v0, v1, v2) = (tri.v0, tri.v1, tri.v2);
    let min_x_f = v0.x.min(v1.x).min(v2.x).floor();
    let max_x_f = v0.x.max(v1.x).max(v2.x).ceil();
    let min_y_f = v0.y.min(v1.y).min(v2.y).floor();
    let max_y_f = v0.y.max(v1.y).max(v2.y).ceil();

    if max_x_f < 0.0 || max_y_f < 0.0 || min_x_f >= width as f64 || min_y_f >= height as f64 {
        return false;
    }

    let min_x = min_x_f.max(0.0) as usize;
    let max_x = (max_x_f.min((width.saturating_sub(1)) as f64)) as usize;
    let min_y = min_y_f.max(0.0) as usize;
    let max_y = (max_y_f.min((height.saturating_sub(1)) as f64)) as usize;

    // Signed twice-area in standard screen coordinates.
    let area = (v1.x - v0.x) * (v2.y - v0.y) - (v1.y - v0.y) * (v2.x - v0.x);
    if area.abs() < 1e-6 {
        return false;
    }
    let inv_area = 1.0 / area;
    let sign = if area > 0.0 { 1.0 } else { -1.0 };

    // Edge function coefficients: e_ij(x, y) = (y_i - y_j)*x + (x_j - x_i)*y + (x_i*y_j - x_j*y_i)
    // Normalized by `sign` so inside-triangle test is always `>= 0`.
    let a12 = (v1.y - v2.y) * sign;
    let b12 = (v2.x - v1.x) * sign;
    let c12 = (v1.x * v2.y - v2.x * v1.y) * sign;

    let a20 = (v2.y - v0.y) * sign;
    let b20 = (v0.x - v2.x) * sign;
    let c20 = (v2.x * v0.y - v0.x * v2.y) * sign;

    let a01 = (v0.y - v1.y) * sign;
    let b01 = (v1.x - v0.x) * sign;
    let c01 = (v0.x * v1.y - v1.x * v0.y) * sign;

    let inv_abs_area = inv_area.abs();
    let draw_edges = opts.draw_edges || opts.shading == ShadingMode::Wireframe;
    let len12 = (a12 * a12 + b12 * b12).sqrt().max(1e-6);
    let len20 = (a20 * a20 + b20 * b20).sqrt().max(1e-6);
    let len01 = (a01 * a01 + b01 * b01).sqrt().max(1e-6);

    let base_rgb = [tri.color[0], tri.color[1], tri.color[2]];
    let alpha = f64::from(tri.color[3]) / 255.0;
    // Fast-path: CAD planar faces have identical corner normals, so Phong shading is constant per triangle!
    let uniform_normal =
        (v0.normal - v1.normal).length_sq() < 1e-8 && (v0.normal - v2.normal).length_sq() < 1e-8;
    let is_flat = opts.shading == ShadingMode::Flat || uniform_normal;
    let flat_color = if opts.shading == ShadingMode::Wireframe {
        // Soft tinted fill for hidden-line wireframe readability.
        blend_pixel(opts.background, base_rgb, 0.20)
    } else if is_flat {
        let avg_n = (v0.normal + v1.normal + v2.normal)
            .normalize()
            .unwrap_or(v0.normal);
        shade_blinn_phong(avg_n, base_rgb)
    } else {
        base_rgb
    };
    let edge_rgb: [u8; 3] = [38, 42, 52];

    // Perspective-correct reciprocal depth interpolation when in Perspective mode.
    let use_persp = opts.projection == ProjectionMode::Perspective;
    let inv_z0 = 1.0 / v0.z.max(1e-6);
    let inv_z1 = 1.0 / v1.z.max(1e-6);
    let inv_z2 = 1.0 / v2.z.max(1e-6);

    let mut any_pixel = false;
    let start_x = (min_x as f64) + 0.5;
    let inv_len12 = 1.0 / len12;
    let inv_len20 = 1.0 / len20;
    let inv_len01 = 1.0 / len01;
    let opaque_write = write_depth || tri.color[3] == 255;

    for y in min_y..=max_y {
        let py = (y as f64) + 0.5;
        let mut w0 = a12 * start_x + b12 * py + c12;
        let mut w1 = a20 * start_x + b20 * py + c20;
        let mut w2 = a01 * start_x + b01 * py + c01;
        let row_offset = y * width;
        let (Some(z_row), Some(rgb_row)) = (
            zbuf.get_mut(row_offset + min_x..=row_offset + max_x),
            rgb.get_mut((row_offset + min_x) * 3..(row_offset + max_x + 1) * 3),
        ) else {
            continue;
        };

        for (zb, dst_px) in z_row.iter_mut().zip(rgb_row.as_chunks_mut::<3>().0) {
            if w0 >= -1e-6 && w1 >= -1e-6 && w2 >= -1e-6 {
                let l0 = (w0 * inv_abs_area).max(0.0);
                let l1 = (w1 * inv_abs_area).max(0.0);
                let l2 = (w2 * inv_abs_area).max(0.0);

                let depth = if use_persp {
                    let inv_z = l0 * inv_z0 + l1 * inv_z1 + l2 * inv_z2;
                    if inv_z > 1e-12 {
                        (1.0 / inv_z) as f32
                    } else {
                        f32::INFINITY
                    }
                } else {
                    (l0 * v0.z + l1 * v1.z + l2 * v2.z) as f32
                };

                if depth < *zb {
                    if write_depth {
                        *zb = depth;
                    }

                    let mut shaded = if is_flat || opts.shading == ShadingMode::Wireframe {
                        flat_color
                    } else {
                        let nx = l0 * v0.normal.0 + l1 * v1.normal.0 + l2 * v2.normal.0;
                        let ny = l0 * v0.normal.1 + l1 * v1.normal.1 + l2 * v2.normal.1;
                        let nz = l0 * v0.normal.2 + l1 * v1.normal.2 + l2 * v2.normal.2;
                        let n = Vec3(nx, ny, nz).normalize().unwrap_or(v0.normal);
                        shade_blinn_phong(n, base_rgb)
                    };

                    if draw_edges {
                        let d_edge = (w0 * inv_len12).min(w1 * inv_len20).min(w2 * inv_len01);
                        if d_edge < 0.85 {
                            let edge_t = ((0.85 - d_edge) / 0.85).clamp(0.0, 1.0);
                            shaded = blend_pixel(shaded, edge_rgb, edge_t * 0.85);
                        }
                    }

                    if opaque_write {
                        *dst_px = shaded;
                    } else {
                        *dst_px = blend_pixel(*dst_px, shaded, alpha);
                    }
                    any_pixel = true;
                }
            }
            w0 += a12;
            w1 += a20;
            w2 += a01;
        }
    }

    any_pixel
}

// ============================================================================
// Pure-Rust PNG Encoder (Sub Filter + Fixed-Huffman RLE DEFLATE + IEEE CRC32)
// ============================================================================

const PNG_SIGNATURE: [u8; 8] = [137, 80, 78, 71, 13, 10, 26, 10];

const fn build_crc32_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0usize;
        while k < 8 {
            if (c & 1) != 0 {
                c = 0xEDB8_8320 ^ (c >> 1);
            } else {
                c >>= 1;
            }
            k += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
}

const CRC32_TABLE: [u32; 256] = build_crc32_table();

fn crc32_fast(parts: &[&[u8]]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for part in parts {
        for &b in *part {
            let idx = ((crc ^ u32::from(b)) & 0xFF) as usize;
            crc = (crc >> 8) ^ CRC32_TABLE[idx];
        }
    }
    !crc
}

fn adler32(data: &[u8]) -> u32 {
    const MOD: u32 = 65_521;
    let mut s1 = 1u32;
    let mut s2 = 0u32;
    for chunk in data.chunks(5552) {
        for &b in chunk {
            s1 += u32::from(b);
            s2 += s1;
        }
        s1 %= MOD;
        s2 %= MOD;
    }
    (s2 << 16) | s1
}

fn write_png_chunk(out: &mut Vec<u8>, chunk_type: &[u8; 4], data: &[u8]) -> ScadResult<()> {
    let len = u32::try_from(data.len())
        .map_err(|_| ScadError::LimitExceeded("PNG chunk exceeds 4 GiB".to_string()))?;
    out.extend_from_slice(&len.to_be_bytes());
    out.extend_from_slice(chunk_type);
    out.extend_from_slice(data);
    let crc = crc32_fast(&[chunk_type, data]);
    out.extend_from_slice(&crc.to_be_bytes());
    Ok(())
}

const fn reverse_bits(value: u32, nbits: u32) -> u16 {
    let mut rev = 0u32;
    let mut i = 0u32;
    while i < nbits {
        if ((value >> (nbits - 1 - i)) & 1) != 0 {
            rev |= 1 << i;
        }
        i += 1;
    }
    rev as u16
}

const fn build_fixed_huffman_table() -> [(u16, u8); 288] {
    let mut table = [(0u16, 0u8); 288];
    let mut sym = 0usize;
    while sym < 288 {
        if sym <= 143 {
            table[sym] = (reverse_bits((sym as u32) + 0x30, 8), 8);
        } else if sym <= 255 {
            table[sym] = (reverse_bits(((sym - 144) as u32) + 0x190, 9), 9);
        } else if sym <= 279 {
            table[sym] = (reverse_bits((sym - 256) as u32, 7), 7);
        } else {
            table[sym] = (reverse_bits(((sym - 280) as u32) + 0xC0, 8), 8);
        }
        sym += 1;
    }
    table
}

const FIXED_HUFFMAN_TABLE: [(u16, u8); 288] = build_fixed_huffman_table();

/// LSB-first bitstream writer for RFC 1951 DEFLATE.
struct BitWriter {
    out: Vec<u8>,
    bit_buf: u64,
    bit_count: u32,
}

impl BitWriter {
    fn with_capacity(cap: usize) -> Self {
        Self {
            out: Vec::with_capacity(cap),
            bit_buf: 0,
            bit_count: 0,
        }
    }

    #[inline]
    fn write_bits_lsb(&mut self, value: u32, nbits: u32) {
        self.bit_buf |= u64::from(value) << self.bit_count;
        self.bit_count += nbits;
        while self.bit_count >= 8 {
            self.out.push((self.bit_buf & 0xFF) as u8);
            self.bit_buf >>= 8;
            self.bit_count -= 8;
        }
    }

    #[inline]
    fn write_fixed_lit_len(&mut self, sym: u16) {
        let (code, bits) = FIXED_HUFFMAN_TABLE[(sym as usize).min(287)];
        self.write_bits_lsb(u32::from(code), u32::from(bits));
    }

    #[inline]
    fn write_match_dist1(&mut self, len: usize) {
        // RFC 1951 length code table for lengths 3..=258.
        const LEN_TABLE: [(u16, usize, u32); 29] = [
            (257, 3, 0),
            (258, 4, 0),
            (259, 5, 0),
            (260, 6, 0),
            (261, 7, 0),
            (262, 8, 0),
            (263, 9, 0),
            (264, 10, 0),
            (265, 11, 1),
            (266, 13, 1),
            (267, 15, 1),
            (268, 17, 1),
            (269, 19, 2),
            (270, 23, 2),
            (271, 27, 2),
            (272, 31, 2),
            (273, 35, 3),
            (274, 43, 3),
            (275, 51, 3),
            (276, 59, 3),
            (277, 67, 4),
            (278, 83, 4),
            (279, 99, 4),
            (280, 115, 4),
            (281, 131, 5),
            (282, 163, 5),
            (283, 195, 5),
            (284, 227, 5),
            (285, 258, 0),
        ];

        let clamped = len.clamp(3, 258);
        let mut chosen = LEN_TABLE[0];
        for &entry in &LEN_TABLE {
            if entry.1 <= clamped {
                chosen = entry;
            } else {
                break;
            }
        }
        let (code, base, extra_bits) = chosen;
        self.write_fixed_lit_len(code);
        if extra_bits > 0 {
            self.write_bits_lsb((clamped - base) as u32, extra_bits);
        }
        // Fixed distance code 0 (distance = 1): 5 zero bits, 0 extra bits.
        self.write_bits_lsb(0, 5);
    }

    fn finish(mut self) -> Vec<u8> {
        if self.bit_count > 0 {
            self.out.push((self.bit_buf & 0xFF) as u8);
        }
        self.out
    }
}

/// Compress filtered PNG scanlines into an RFC 1950 zlib stream using Fixed-Huffman RLE DEFLATE.
fn zlib_compress_rle(raw: &[u8]) -> Vec<u8> {
    let mut bw = BitWriter::with_capacity(raw.len() / 4 + 64);
    // Zlib 2-byte header: CMF=0x78 (DEFLATE, 32K window), FLG=0x01 (fastest, FCHECK valid).
    bw.out.push(0x78);
    bw.out.push(0x01);

    // Single final fixed-Huffman DEFLATE block: BFINAL=1, BTYPE=01.
    bw.write_bits_lsb(1, 1);
    bw.write_bits_lsb(1, 2);

    let n = raw.len();
    let mut i = 0usize;
    while i < n {
        let Some(&b) = raw.get(i) else {
            break;
        };
        if i > 0 && raw.get(i - 1) == Some(&b) {
            let max_end = (i + 258).min(n);
            let mut j = i + 1;
            while j < max_end && raw.get(j) == Some(&b) {
                j += 1;
            }
            let run = j - i;
            if run >= 3 {
                bw.write_match_dist1(run);
                i = j;
                continue;
            }
        }
        bw.write_fixed_lit_len(u16::from(b));
        i += 1;
    }

    // End-of-block symbol (256).
    bw.write_fixed_lit_len(256);
    let mut out = bw.finish();
    let checksum = adler32(raw);
    out.extend_from_slice(&checksum.to_be_bytes());
    out
}

/// Encode an RGB8 framebuffer (`width * height * 3` bytes) to a valid PNG byte buffer.
pub fn encode_png_rgb(width: u32, height: u32, rgb: &[u8]) -> ScadResult<Vec<u8>> {
    validate_dimensions(width, height)?;
    let row_bytes = (width as usize).saturating_mul(3);
    let expected = row_bytes.saturating_mul(height as usize);
    if rgb.len() != expected {
        return Err(ScadError::ExportError(format!(
            "RGB framebuffer length mismatch: expected {expected}, got {}",
            rgb.len()
        )));
    }

    // Apply PNG Sub filter (filter byte = 1, bpp = 3) so horizontal solid runs become 0x00 runs.
    let mut filtered = Vec::with_capacity((row_bytes + 1).saturating_mul(height as usize));
    for row in rgb.chunks_exact(row_bytes) {
        filtered.push(1u8); // Filter type 1: Sub
        if let Some(first3) = row.get(..3) {
            filtered.extend_from_slice(first3);
        }
        if let Some(rest) = row.get(3..) {
            for (&cur, &left) in rest.iter().zip(row.iter()) {
                filtered.push(cur.wrapping_sub(left));
            }
        }
    }

    let compressed = zlib_compress_rle(&filtered);

    let mut out = Vec::with_capacity(64 + compressed.len());
    out.extend_from_slice(&PNG_SIGNATURE);

    let mut ihdr = [0u8; 13];
    ihdr[0..4].copy_from_slice(&width.to_be_bytes());
    ihdr[4..8].copy_from_slice(&height.to_be_bytes());
    ihdr[8] = 8; // bit depth = 8
    ihdr[9] = 2; // color type = 2 (Truecolor RGB)
    ihdr[10] = 0; // compression = deflate
    ihdr[11] = 0; // filter = adaptive
    ihdr[12] = 0; // interlace = none
    write_png_chunk(&mut out, b"IHDR", &ihdr)?;
    write_png_chunk(&mut out, b"IDAT", &compressed)?;
    write_png_chunk(&mut out, b"IEND", &[])?;
    Ok(out)
}

/// Verify and inspect a PNG byte buffer (signature, chunk CRCs, zlib Adler-32, pixel coverage).
pub fn inspect_png(bytes: &[u8], background: [u8; 3]) -> ScadResult<PngInfo> {
    if bytes.len() < 8 || bytes.get(..8) != Some(&PNG_SIGNATURE[..]) {
        return Err(ScadError::ExportError("invalid PNG signature".to_string()));
    }
    let mut pos = 8usize;
    let mut width = 0u32;
    let mut height = 0u32;
    let mut bit_depth = 0u8;
    let mut color_type = 0u8;
    let mut saw_ihdr = false;
    let mut saw_iend = false;
    let mut chunk_count = 0usize;
    let mut idat = Vec::new();

    while pos + 12 <= bytes.len() {
        let len_slice = bytes
            .get(pos..pos + 4)
            .ok_or_else(|| ScadError::ExportError("truncated PNG chunk length".to_string()))?;
        let chunk_len =
            u32::from_be_bytes([len_slice[0], len_slice[1], len_slice[2], len_slice[3]]) as usize;
        let type_slice = bytes
            .get(pos + 4..pos + 8)
            .ok_or_else(|| ScadError::ExportError("truncated PNG chunk type".to_string()))?;
        let data_start = pos + 8;
        let data_end = data_start
            .checked_add(chunk_len)
            .ok_or_else(|| ScadError::ExportError("PNG chunk length overflow".to_string()))?;
        let crc_end = data_end
            .checked_add(4)
            .ok_or_else(|| ScadError::ExportError("PNG chunk CRC overflow".to_string()))?;
        let data = bytes
            .get(data_start..data_end)
            .ok_or_else(|| ScadError::ExportError("truncated PNG chunk data".to_string()))?;
        let crc_slice = bytes
            .get(data_end..crc_end)
            .ok_or_else(|| ScadError::ExportError("truncated PNG chunk CRC".to_string()))?;
        let expected_crc =
            u32::from_be_bytes([crc_slice[0], crc_slice[1], crc_slice[2], crc_slice[3]]);
        let actual_crc = crc32_fast(&[type_slice, data]);
        if actual_crc != expected_crc {
            return Err(ScadError::ExportError(format!(
                "PNG CRC32 mismatch in chunk: expected 0x{expected_crc:08x}, got 0x{actual_crc:08x}"
            )));
        }
        chunk_count += 1;

        match type_slice {
            b"IHDR" => {
                if data.len() != 13 {
                    return Err(ScadError::ExportError("invalid IHDR length".to_string()));
                }
                width = u32::from_be_bytes([data[0], data[1], data[2], data[3]]);
                height = u32::from_be_bytes([data[4], data[5], data[6], data[7]]);
                bit_depth = data[8];
                color_type = data[9];
                validate_dimensions(width, height)?;
                saw_ihdr = true;
            }
            b"IDAT" => idat.extend_from_slice(data),
            b"IEND" => {
                saw_iend = true;
                break;
            }
            _ => {}
        }
        pos = crc_end;
    }

    if !saw_ihdr || !saw_iend {
        return Err(ScadError::ExportError(
            "PNG missing required IHDR or IEND chunk".to_string(),
        ));
    }
    if color_type != 2 || bit_depth != 8 {
        return Err(ScadError::ExportError(format!(
            "unsupported PNG format color_type={color_type}, bit_depth={bit_depth}"
        )));
    }
    if idat.len() < 6 {
        return Err(ScadError::ExportError(
            "truncated zlib stream in IDAT".to_string(),
        ));
    }
    let cmf = idat[0];
    let flg = idat[1];
    if (cmf & 0x0F) != 8 || ((u16::from(cmf) * 256 + u16::from(flg)) % 31) != 0 {
        return Err(ScadError::ExportError(
            "invalid zlib header in PNG IDAT".to_string(),
        ));
    }
    let deflate_payload = idat
        .get(2..idat.len() - 4)
        .ok_or_else(|| ScadError::ExportError("truncated deflate payload".to_string()))?;
    let adler_slice = idat
        .get(idat.len() - 4..)
        .ok_or_else(|| ScadError::ExportError("truncated adler32 checksum".to_string()))?;
    let expected_adler = u32::from_be_bytes([
        adler_slice[0],
        adler_slice[1],
        adler_slice[2],
        adler_slice[3],
    ]);

    let row_bytes = (width as usize).saturating_mul(3);
    let expected_raw_len = (row_bytes + 1).saturating_mul(height as usize);
    let raw = inflate_raw(deflate_payload, expected_raw_len + 1024)?;
    if raw.len() != expected_raw_len {
        return Err(ScadError::ExportError(format!(
            "decompressed PNG scanline size mismatch: expected {expected_raw_len}, got {}",
            raw.len()
        )));
    }
    if adler32(&raw) != expected_adler {
        return Err(ScadError::ExportError(
            "PNG zlib Adler-32 mismatch".to_string(),
        ));
    }

    // Reconstruct scanlines (supports None=0 and Sub=1 filters) and compute pixel coverage.
    let mut non_bg = 0usize;
    let mut colors: BTreeSet<[u8; 3]> = BTreeSet::new();
    let mut recon_row = vec![0u8; row_bytes];
    for scanline in raw.chunks_exact(row_bytes + 1) {
        let filter = scanline.first().copied().unwrap_or(0);
        let payload = scanline.get(1..).unwrap_or(&[]);
        match filter {
            0 => recon_row.copy_from_slice(payload),
            1 => {
                for (i, &b) in payload.iter().enumerate() {
                    let left = if i >= 3 {
                        recon_row.get(i - 3).copied().unwrap_or(0)
                    } else {
                        0
                    };
                    if let Some(slot) = recon_row.get_mut(i) {
                        *slot = b.wrapping_add(left);
                    }
                }
            }
            other => {
                return Err(ScadError::ExportError(format!(
                    "unsupported PNG filter type {other}"
                )));
            }
        }
        for &c in recon_row.as_chunks::<3>().0 {
            if c != background {
                non_bg += 1;
                colors.insert(c);
            }
        }
    }

    Ok(PngInfo {
        width,
        height,
        bit_depth,
        color_type,
        chunk_count,
        total_pixels: (width as usize).saturating_mul(height as usize),
        non_background_pixels: non_bg,
        distinct_colors: colors.len(),
    })
}

fn paeth_predictor(a: u8, b: u8, c: u8) -> u8 {
    let ai = i32::from(a);
    let bi = i32::from(b);
    let ci = i32::from(c);
    let p = ai + bi - ci;
    let pa = (p - ai).abs();
    let pb = (p - bi).abs();
    let pc = (p - ci).abs();
    if pa <= pb && pa <= pc {
        a
    } else if pb <= pc {
        b
    } else {
        c
    }
}

/// Decode an 8-bit non-interlaced PNG (grayscale, RGB, grayscale+alpha, or RGBA)
/// into `(width, height, rgb_bytes)` supporting all 5 PNG scanline filters (0..=4).
pub(crate) fn decode_png_to_rgb(bytes: &[u8]) -> ScadResult<(u32, u32, Vec<u8>)> {
    if bytes.len() < 8 || bytes.get(..8) != Some(&PNG_SIGNATURE[..]) {
        return Err(ScadError::ExportError("invalid PNG signature".to_string()));
    }
    let mut pos = 8usize;
    let mut width = 0u32;
    let mut height = 0u32;
    let mut bit_depth = 0u8;
    let mut color_type = 0u8;
    let mut interlace = 0u8;
    let mut saw_ihdr = false;
    let mut saw_iend = false;
    let mut idat = Vec::new();

    while pos + 12 <= bytes.len() {
        let len_slice = bytes
            .get(pos..pos + 4)
            .ok_or_else(|| ScadError::ExportError("truncated PNG chunk length".to_string()))?;
        let chunk_len = u32::from_be_bytes([
            len_slice.first().copied().unwrap_or(0),
            len_slice.get(1).copied().unwrap_or(0),
            len_slice.get(2).copied().unwrap_or(0),
            len_slice.get(3).copied().unwrap_or(0),
        ]) as usize;
        let type_slice = bytes
            .get(pos + 4..pos + 8)
            .ok_or_else(|| ScadError::ExportError("truncated PNG chunk type".to_string()))?;
        let data_start = pos + 8;
        let data_end = data_start
            .checked_add(chunk_len)
            .ok_or_else(|| ScadError::ExportError("PNG chunk length overflow".to_string()))?;
        let crc_end = data_end
            .checked_add(4)
            .ok_or_else(|| ScadError::ExportError("PNG chunk CRC overflow".to_string()))?;
        let data = bytes
            .get(data_start..data_end)
            .ok_or_else(|| ScadError::ExportError("truncated PNG chunk data".to_string()))?;
        let crc_slice = bytes
            .get(data_end..crc_end)
            .ok_or_else(|| ScadError::ExportError("truncated PNG chunk CRC".to_string()))?;
        let expected_crc = u32::from_be_bytes([
            crc_slice.first().copied().unwrap_or(0),
            crc_slice.get(1).copied().unwrap_or(0),
            crc_slice.get(2).copied().unwrap_or(0),
            crc_slice.get(3).copied().unwrap_or(0),
        ]);
        let actual_crc = crc32_fast(&[type_slice, data]);
        if actual_crc != expected_crc {
            return Err(ScadError::ExportError(format!(
                "PNG CRC32 mismatch in chunk: expected 0x{expected_crc:08x}, got 0x{actual_crc:08x}"
            )));
        }

        match type_slice {
            b"IHDR" => {
                if data.len() != 13 {
                    return Err(ScadError::ExportError("invalid IHDR length".to_string()));
                }
                width = u32::from_be_bytes([
                    data.first().copied().unwrap_or(0),
                    data.get(1).copied().unwrap_or(0),
                    data.get(2).copied().unwrap_or(0),
                    data.get(3).copied().unwrap_or(0),
                ]);
                height = u32::from_be_bytes([
                    data.get(4).copied().unwrap_or(0),
                    data.get(5).copied().unwrap_or(0),
                    data.get(6).copied().unwrap_or(0),
                    data.get(7).copied().unwrap_or(0),
                ]);
                bit_depth = data.get(8).copied().unwrap_or(0);
                color_type = data.get(9).copied().unwrap_or(0);
                interlace = data.get(12).copied().unwrap_or(0);
                if width == 0 || height == 0 || width > 4096 || height > 4096 {
                    return Err(ScadError::LimitExceeded(format!(
                        "PNG dimensions {width}x{height} out of supported range"
                    )));
                }
                saw_ihdr = true;
            }
            b"IDAT" => idat.extend_from_slice(data),
            b"IEND" => {
                saw_iend = true;
                break;
            }
            _ => {}
        }
        pos = crc_end;
    }

    if !saw_ihdr || !saw_iend {
        return Err(ScadError::ExportError(
            "PNG missing required IHDR or IEND chunk".to_string(),
        ));
    }
    if bit_depth != 8 || interlace != 0 {
        return Err(ScadError::ExportError(format!(
            "unsupported PNG bit_depth={bit_depth} or interlace={interlace}"
        )));
    }
    let bpp: usize = match color_type {
        0 => 1, // Grayscale
        2 => 3, // RGB
        4 => 2, // Grayscale + Alpha
        6 => 4, // RGBA
        other => {
            return Err(ScadError::ExportError(format!(
                "unsupported PNG color_type={other}"
            )));
        }
    };
    if idat.len() < 6 {
        return Err(ScadError::ExportError(
            "truncated zlib stream in IDAT".to_string(),
        ));
    }
    let cmf = idat.first().copied().unwrap_or(0);
    let flg = idat.get(1).copied().unwrap_or(0);
    if (cmf & 0x0F) != 8 || ((u16::from(cmf) * 256 + u16::from(flg)) % 31) != 0 {
        return Err(ScadError::ExportError(
            "invalid zlib header in PNG IDAT".to_string(),
        ));
    }
    let deflate_payload = idat
        .get(2..idat.len() - 4)
        .ok_or_else(|| ScadError::ExportError("truncated deflate payload".to_string()))?;
    let adler_slice = idat
        .get(idat.len() - 4..)
        .ok_or_else(|| ScadError::ExportError("truncated adler32 checksum".to_string()))?;
    let expected_adler = u32::from_be_bytes([
        adler_slice.first().copied().unwrap_or(0),
        adler_slice.get(1).copied().unwrap_or(0),
        adler_slice.get(2).copied().unwrap_or(0),
        adler_slice.get(3).copied().unwrap_or(0),
    ]);

    let row_bytes = (width as usize).saturating_mul(bpp);
    let expected_raw_len = (row_bytes + 1).saturating_mul(height as usize);
    let raw = inflate_raw(deflate_payload, expected_raw_len + 1024)?;
    if raw.len() != expected_raw_len {
        return Err(ScadError::ExportError(format!(
            "decompressed PNG scanline size mismatch: expected {expected_raw_len}, got {}",
            raw.len()
        )));
    }
    if adler32(&raw) != expected_adler {
        return Err(ScadError::ExportError(
            "PNG zlib Adler-32 mismatch".to_string(),
        ));
    }

    let mut rgb = Vec::with_capacity((width as usize) * (height as usize) * 3);
    let mut prev_row = vec![0u8; row_bytes];
    let mut curr_row = vec![0u8; row_bytes];

    for scanline in raw.chunks_exact(row_bytes + 1) {
        let filter = scanline.first().copied().unwrap_or(0);
        let payload = scanline.get(1..).unwrap_or(&[]);
        for (i, &b) in payload.iter().enumerate() {
            let left = if i >= bpp {
                curr_row.get(i - bpp).copied().unwrap_or(0)
            } else {
                0
            };
            let up = prev_row.get(i).copied().unwrap_or(0);
            let up_left = if i >= bpp {
                prev_row.get(i - bpp).copied().unwrap_or(0)
            } else {
                0
            };
            let val = match filter {
                0 => b,
                1 => b.wrapping_add(left),
                2 => b.wrapping_add(up),
                3 => {
                    let avg = ((u16::from(left) + u16::from(up)) / 2) as u8;
                    b.wrapping_add(avg)
                }
                4 => b.wrapping_add(paeth_predictor(left, up, up_left)),
                other => {
                    return Err(ScadError::ExportError(format!(
                        "unsupported PNG filter type {other}"
                    )));
                }
            };
            if let Some(slot) = curr_row.get_mut(i) {
                *slot = val;
            }
        }

        match color_type {
            0 => {
                for &g in &curr_row {
                    rgb.extend_from_slice(&[g, g, g]);
                }
            }
            2 => {
                rgb.extend_from_slice(&curr_row);
            }
            4 => {
                for &[g, _] in curr_row.as_chunks::<2>().0 {
                    rgb.extend_from_slice(&[g, g, g]);
                }
            }
            6 => {
                for &[r, g, b, _] in curr_row.as_chunks::<4>().0 {
                    rgb.extend_from_slice(&[r, g, b]);
                }
            }
            _ => {}
        }
        prev_row.copy_from_slice(&curr_row);
    }

    Ok((width, height, rgb))
}
