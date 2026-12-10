use crate::error::{ScadError, ScadResult};
use crate::math::Vec3;
use crate::mesh::TriangleMesh;
use crate::render::decode_png_to_rgb;

/// Parse an OpenSCAD `.png` heightmap image and construct a closed, watertight 3D terrain solid.
///
/// Matches upstream OpenSCAD `surface(file, center, invert)` PNG semantics:
/// - Image row `0` (top) maps to `y = height - 1` and bottom row maps to `y = 0`.
/// - Luminance uses ITU-R BT.709 weights: `gray = 0.2126*r + 0.7152*g + 0.0722*b` (0..=255).
/// - When `invert = true`, matches OpenSCAD's `gray = 1.0 - gray` prior to `100.0 * gray / 255.0`.
/// - Base plane sits at `z = (min_z - 1.0).min(0.0)`.
pub fn make_surface_from_png(bytes: &[u8], center: bool, invert: bool) -> ScadResult<TriangleMesh> {
    let (width, height, rgb) = decode_png_to_rgb(bytes)?;
    let w = width as usize;
    let h = height as usize;
    if w < 2 || h < 2 {
        return Ok(TriangleMesh::empty());
    }
    const MAX_SURFACE_CELLS: usize = 262_144;
    if w.saturating_mul(h) > MAX_SURFACE_CELLS {
        return Err(ScadError::LimitExceeded(
            "surface() PNG heightmap exceeds safety limit".to_string(),
        ));
    }

    let mut rows: Vec<Vec<f64>> = Vec::with_capacity(h);
    for r in 0..h {
        // Flip Y so bottom image scanline maps to y = 0 (matching upstream OpenSCAD).
        let img_y = h - 1 - r;
        let mut row = Vec::with_capacity(w);
        for c in 0..w {
            let base = (img_y * w + c) * 3;
            let red = f64::from(rgb.get(base).copied().unwrap_or(0));
            let green = f64::from(rgb.get(base + 1).copied().unwrap_or(0));
            let blue = f64::from(rgb.get(base + 2).copied().unwrap_or(0));
            let mut gray = 0.2126 * red + 0.7152 * green + 0.0722 * blue;
            if invert {
                gray = 1.0 - gray;
            }
            row.push(100.0 * gray / 255.0);
        }
        rows.push(row);
    }

    build_surface_mesh(rows, w, center)
}

/// Parse an OpenSCAD `.dat` heightmap text grid and construct a closed, watertight 3D terrain solid.
///
/// Matches upstream OpenSCAD `surface(file, center, invert)` semantics:
/// - Lines starting with `#` (and `#` comments) and blank lines are ignored.
/// - Row `r` maps to `y = r` (starting at `y = 0`), column `c` maps to `x = c`.
/// - Each grid cell `(r, c)` has a center vertex at `(c + 0.5, r + 0.5, avg(4 corners))` split
///   into 4 triangles for exact bilinear volume symmetry.
/// - Base plane sits at `z = (min_z - 1.0).min(0.0)`.
/// - `center = true` centers X and Y around 0 (leaving Z untouched, matching OpenSCAD).
/// - Note: matching OpenSCAD, `invert` only affects image heightmaps and is a no-op on `.dat` files.
pub fn make_surface_from_dat(
    bytes: &[u8],
    center: bool,
    _invert: bool,
) -> ScadResult<TriangleMesh> {
    let text = std::str::from_utf8(bytes).map_err(|_| {
        ScadError::ExportError("surface() .dat file is not valid UTF-8".to_string())
    })?;

    let mut rows: Vec<Vec<f64>> = Vec::new();
    let mut max_cols = 0usize;

    for raw_line in text.lines() {
        let without_comment = match raw_line.split_once('#') {
            Some((prefix, _)) => prefix,
            None => raw_line,
        };
        let trimmed = without_comment.trim();
        if trimmed.is_empty() {
            continue;
        }
        let mut row = Vec::new();
        for tok in trimmed.split_whitespace() {
            let val: f64 = tok.parse().map_err(|_| {
                ScadError::GeometryError(format!("surface() invalid height value '{tok}'"))
            })?;
            if !val.is_finite() {
                return Err(ScadError::GeometryError(
                    "surface() heightmap contains non-finite number".to_string(),
                ));
            }
            row.push(val);
        }
        if !row.is_empty() {
            max_cols = max_cols.max(row.len());
            rows.push(row);
        }
    }

    let n_rows = rows.len();
    let n_cols = max_cols;
    if n_rows < 2 || n_cols < 2 {
        return Ok(TriangleMesh::empty());
    }
    const MAX_SURFACE_CELLS: usize = 262_144;
    if n_rows.saturating_mul(n_cols) > MAX_SURFACE_CELLS {
        return Err(ScadError::LimitExceeded(
            "surface() heightmap grid exceeds safety limit".to_string(),
        ));
    }

    // Zero-pad any ragged rows to `n_cols` (matches OpenSCAD `.dat` parser).
    for row in &mut rows {
        if row.len() < n_cols {
            row.resize(n_cols, 0.0);
        }
    }

    build_surface_mesh(rows, n_cols, center)
}

fn build_surface_mesh(
    rows: Vec<Vec<f64>>,
    n_cols: usize,
    center: bool,
) -> ScadResult<TriangleMesh> {
    let n_rows = rows.len();
    if n_rows < 2 || n_cols < 2 {
        return Ok(TriangleMesh::empty());
    }

    let mut min_z = f64::INFINITY;
    for row in &rows {
        for &z in row {
            if z < min_z {
                min_z = z;
            }
        }
    }
    let base_z = (min_z - 1.0).min(0.0);

    let ox = if center {
        -((n_cols - 1) as f64) * 0.5
    } else {
        0.0
    };
    let oy = if center {
        -((n_rows - 1) as f64) * 0.5
    } else {
        0.0
    };

    let cell_rows = n_rows - 1;
    let cell_cols = n_cols - 1;
    let perimeter_len = 2 * cell_cols + 2 * cell_rows;

    let mut vertices =
        Vec::with_capacity(n_rows * n_cols + cell_rows * cell_cols + perimeter_len + 1);

    // 1. Top grid vertices: index = r * n_cols + c
    for (r, row) in rows.iter().enumerate() {
        let y = oy + (r as f64);
        for (c, &z) in row.iter().enumerate() {
            let x = ox + (c as f64);
            vertices.push(Vec3(x, y, z));
        }
    }
    let top_idx = |r: usize, c: usize| -> usize { r * n_cols + c };

    // 2. Cell center vertices: index = mid_base + r * cell_cols + c
    let mid_base = vertices.len();
    for r in 0..cell_rows {
        let y = oy + (r as f64) + 0.5;
        for c in 0..cell_cols {
            let x = ox + (c as f64) + 0.5;
            let z00 = rows
                .get(r)
                .and_then(|row| row.get(c))
                .copied()
                .unwrap_or(0.0);
            let z10 = rows
                .get(r)
                .and_then(|row| row.get(c + 1))
                .copied()
                .unwrap_or(0.0);
            let z11 = rows
                .get(r + 1)
                .and_then(|row| row.get(c + 1))
                .copied()
                .unwrap_or(0.0);
            let z01 = rows
                .get(r + 1)
                .and_then(|row| row.get(c))
                .copied()
                .unwrap_or(0.0);
            let z_avg = 0.25 * (z00 + z10 + z11 + z01);
            vertices.push(Vec3(x, y, z_avg));
        }
    }
    let mid_idx = |r: usize, c: usize| -> usize { mid_base + r * cell_cols + c };

    // 3. Perimeter loop in CCW order viewed from +Z:
    //    South (r=0, c=0..n_cols-1), East (c=n_cols-1, r=1..n_rows-1),
    //    North (r=n_rows-1, c=n_cols-2..=0), West (c=0, r=n_rows-2..=1).
    let mut top_perim: Vec<usize> = Vec::with_capacity(perimeter_len);
    for c in 0..n_cols {
        top_perim.push(top_idx(0, c));
    }
    for r in 1..n_rows {
        top_perim.push(top_idx(r, n_cols - 1));
    }
    for c in (0..(n_cols - 1)).rev() {
        top_perim.push(top_idx(n_rows - 1, c));
    }
    for r in (1..(n_rows - 1)).rev() {
        top_perim.push(top_idx(r, 0));
    }

    let mut bot_perim: Vec<usize> = Vec::with_capacity(top_perim.len());
    for &ti in &top_perim {
        let p = vertices.get(ti).copied().unwrap_or(Vec3::ZERO);
        let bi = vertices.len();
        vertices.push(Vec3(p.0, p.1, base_z));
        bot_perim.push(bi);
    }

    // 4. Bottom center vertex for watertight bottom cap fan.
    let bot_center_idx = vertices.len();
    vertices.push(Vec3(
        ox + (cell_cols as f64) * 0.5,
        oy + (cell_rows as f64) * 0.5,
        base_z,
    ));

    let mut triangles = Vec::with_capacity(4 * cell_rows * cell_cols + 3 * top_perim.len());

    // Top surface: 4 triangles per cell facing +Z
    for r in 0..cell_rows {
        for c in 0..cell_cols {
            let p00 = top_idx(r, c);
            let p10 = top_idx(r, c + 1);
            let p11 = top_idx(r + 1, c + 1);
            let p01 = top_idx(r + 1, c);
            let pm = mid_idx(r, c);
            triangles.push([p00, p10, pm]);
            triangles.push([p10, p11, pm]);
            triangles.push([p11, p01, pm]);
            triangles.push([p01, p00, pm]);
        }
    }

    // Side walls & bottom cap along CCW perimeter loop
    let plen = top_perim.len();
    for k in 0..plen {
        let next = (k + 1) % plen;
        let (Some(&t0), Some(&t1), Some(&b0), Some(&b1)) = (
            top_perim.get(k),
            top_perim.get(next),
            bot_perim.get(k),
            bot_perim.get(next),
        ) else {
            continue;
        };
        // Side wall quad (top edge is t0 -> t1 on top face, so side wall uses t1 -> t0)
        triangles.push([t1, t0, b0]);
        triangles.push([t1, b0, b1]);
        // Bottom cap fan (side wall uses b0 -> b1, so bottom cap uses b1 -> b0)
        triangles.push([bot_center_idx, b1, b0]);
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
        triangle_colors: Vec::new(),
    })
}
