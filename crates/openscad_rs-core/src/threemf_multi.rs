use crate::error::{ScadError, ScadResult};
use crate::export::build_deterministic_zip;
use crate::import3mf::{
    extract_zip_entries, parse_3mf_transform, parse_attr_f64, parse_attr_usize,
    parse_hex_color_rgba, resolve_3mf_model_path, tokenize_xml_tags, XmlToken,
    MAX_3MF_ARCHIVE_BYTES, MAX_3MF_COMPONENT_DEPTH, MAX_3MF_TRIANGLES, MAX_3MF_VERTICES,
};
use crate::math::{Mat4, Vec3};
use crate::mesh::{analyze_mesh, compact_mesh, merge_many_meshes, weld_mesh, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt::Write;

/// Format an RGBA byte quadruple as a canonical uppercase sRGB 3MF hex string `#RRGGBBAA`.
pub fn format_rgba_hex(rgba: [u8; 4]) -> String {
    format!(
        "#{:02X}{:02X}{:02X}{:02X}",
        rgba[0], rgba[1], rgba[2], rgba[3]
    )
}

/// Named color/material entry in a 3MF `<basematerials>` palette.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct ThreeMfMaterial {
    /// Zero-based index (`pindex`) inside `<basematerials id="1">`.
    pub index: usize,
    /// Deterministic material name (e.g. `"material_0_1D3557FF"`).
    pub name: String,
    /// sRGB RGBA color channels in `0..=255`.
    pub rgba: [u8; 4],
    /// Canonical uppercase sRGB `#RRGGBBAA` hex color string emitted as `displaycolor`.
    pub display_color: String,
}

/// Single `<object>` entry in a multi-material / multi-color 3MF assembly.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ThreeMfObjectPart {
    /// Positive 3MF `<object id="...">` resource identifier.
    pub object_id: usize,
    /// Slicer-friendly object name (e.g. `"color_0_1D3557FF"` or `"default"`).
    pub name: String,
    /// Optional index (`pindex`) into `<basematerials id="1">`.
    pub material_index: Option<usize>,
    /// Optional RGBA sRGB color for this object group (`None` when uncolored).
    pub rgba: Option<[u8; 4]>,
    /// Canonical `#RRGGBBAA` hex string (or `"default"` when uncolored).
    pub color_hex: String,
    /// Welded, vertex-compacted mesh for this object.
    pub mesh: TriangleMesh,
    /// Exact geometric & topological metrics for this object.
    pub triangle_count: usize,
    pub vertex_count: usize,
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub is_watertight: bool,
    pub euler_characteristic: i64,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
}

/// Lightweight per-object summary without vertex/triangle payloads (for CLI JSON stats/BOM).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ThreeMfObjectSummary {
    pub object_id: usize,
    pub name: String,
    pub material_index: Option<usize>,
    pub color_hex: String,
    pub triangle_count: usize,
    pub vertex_count: usize,
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub is_watertight: bool,
    pub euler_characteristic: i64,
}

/// Lightweight assembly summary for JSON diagnostics.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ThreeMfAssemblySummary {
    pub unit: String,
    pub material_count: usize,
    pub object_count: usize,
    pub total_triangles: usize,
    pub total_vertices: usize,
    pub total_volume_mm3: f64,
    pub all_watertight: bool,
    pub materials: Vec<ThreeMfMaterial>,
    pub objects: Vec<ThreeMfObjectSummary>,
}

/// Complete multi-material / multi-color 3MF assembly ready for AMS/MMU slicers
/// (Bambu Studio, OrcaSlicer, PrusaSlicer) and lossless multi-object round-trip import.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ThreeMfAssembly {
    pub unit: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub title: Option<String>,
    pub materials: Vec<ThreeMfMaterial>,
    pub objects: Vec<ThreeMfObjectPart>,
    pub total_triangles: usize,
    pub total_vertices: usize,
    pub total_volume_mm3: f64,
}

impl ThreeMfAssembly {
    /// Merge all object parts back into a single colored [`TriangleMesh`].
    pub fn to_combined_mesh(&self) -> TriangleMesh {
        let mut meshes = Vec::with_capacity(self.objects.len());
        for obj in &self.objects {
            if obj.mesh.is_empty() {
                continue;
            }
            let mut m = obj.mesh.clone();
            if let Some(rgba) = obj.rgba {
                m.apply_color(rgba);
            }
            meshes.push(m);
        }
        if meshes.is_empty() {
            TriangleMesh::empty()
        } else {
            weld_mesh(&merge_many_meshes(meshes))
        }
    }

    /// Encode this assembly into a deterministic OPC/ZIP 3MF archive.
    pub fn to_3mf_bytes(&self) -> Vec<u8> {
        export_3mf_assembly(self)
    }

    /// Return `true` if the assembly contains at least one object and every object is watertight.
    pub fn all_watertight(&self) -> bool {
        !self.objects.is_empty() && self.objects.iter().all(|o| o.is_watertight)
    }

    /// Build a lightweight JSON-friendly summary of this assembly's palette and objects.
    pub fn summary(&self) -> ThreeMfAssemblySummary {
        ThreeMfAssemblySummary {
            unit: self.unit.clone(),
            material_count: self.materials.len(),
            object_count: self.objects.len(),
            total_triangles: self.total_triangles,
            total_vertices: self.total_vertices,
            total_volume_mm3: self.total_volume_mm3,
            all_watertight: self.all_watertight(),
            materials: self.materials.clone(),
            objects: self
                .objects
                .iter()
                .map(|o| ThreeMfObjectSummary {
                    object_id: o.object_id,
                    name: o.name.clone(),
                    material_index: o.material_index,
                    color_hex: o.color_hex.clone(),
                    triangle_count: o.triangle_count,
                    vertex_count: o.vertex_count,
                    volume_mm3: o.volume_mm3,
                    surface_area_mm2: o.surface_area_mm2,
                    is_watertight: o.is_watertight,
                    euler_characteristic: o.euler_characteristic,
                })
                .collect(),
        }
    }
}

/// Partition a flat [`TriangleMesh`] by per-triangle RGBA color into deterministic
/// `(Option<[u8; 4]>, TriangleMesh)` buckets in first-appearance order.
fn partition_mesh_by_color(mesh: &TriangleMesh) -> Vec<(Option<[u8; 4]>, TriangleMesh)> {
    if mesh.is_empty() {
        return Vec::new();
    }
    if !mesh.has_colors() {
        return vec![(None, compact_mesh(mesh))];
    }

    type ColorTriBucket = (Option<[u8; 4]>, Vec<[usize; 3]>);
    let mut group_idx: BTreeMap<Option<[u8; 4]>, usize> = BTreeMap::new();
    let mut group_tris: Vec<ColorTriBucket> = Vec::new();

    for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        if i0 >= mesh.vertices.len() || i1 >= mesh.vertices.len() || i2 >= mesh.vertices.len() {
            continue;
        }
        let col = mesh.color_of(ti);
        let idx = *group_idx.entry(col).or_insert_with(|| {
            let next = group_tris.len();
            group_tris.push((col, Vec::new()));
            next
        });
        if let Some((_, list)) = group_tris.get_mut(idx) {
            list.push([i0, i1, i2]);
        }
    }

    let mut out = Vec::with_capacity(group_tris.len());
    for (col, tris) in group_tris {
        if tris.is_empty() {
            continue;
        }
        let tri_colors = match col {
            Some(rgba) => vec![Some(rgba); tris.len()],
            None => Vec::new(),
        };
        let sub = compact_mesh(&TriangleMesh {
            vertices: mesh.vertices.clone(),
            triangles: tris,
            triangle_colors: tri_colors,
        });
        if !sub.is_empty() {
            out.push((col, sub));
        }
    }
    out
}

/// Build a [`ThreeMfAssembly`] from preserved per-color scene groups (`CompileOutput.color_groups`).
///
/// Any uncolored (`None`) group whose triangles internally carry mixed per-triangle colors is
/// automatically partitioned so every resulting `<object>` has a uniform material assignment.
pub fn build_3mf_assembly_from_groups(
    groups: &[(Option<[u8; 4]>, TriangleMesh)],
    title: Option<&str>,
) -> ThreeMfAssembly {
    let mut bucket_idx: BTreeMap<Option<[u8; 4]>, usize> = BTreeMap::new();
    let mut buckets: Vec<(Option<[u8; 4]>, Vec<TriangleMesh>)> = Vec::new();

    for (color_opt, raw_mesh) in groups {
        if raw_mesh.is_empty() {
            continue;
        }
        if let Some(rgba) = color_opt {
            let mut m = compact_mesh(raw_mesh);
            m.apply_color(*rgba);
            let idx = *bucket_idx.entry(Some(*rgba)).or_insert_with(|| {
                let next = buckets.len();
                buckets.push((Some(*rgba), Vec::new()));
                next
            });
            if let Some((_, list)) = buckets.get_mut(idx) {
                list.push(m);
            }
        } else if raw_mesh.has_colors() {
            for (sub_col, sub_mesh) in partition_mesh_by_color(raw_mesh) {
                let idx = *bucket_idx.entry(sub_col).or_insert_with(|| {
                    let next = buckets.len();
                    buckets.push((sub_col, Vec::new()));
                    next
                });
                if let Some((_, list)) = buckets.get_mut(idx) {
                    list.push(sub_mesh);
                }
            }
        } else {
            let m = compact_mesh(raw_mesh);
            let idx = *bucket_idx.entry(None).or_insert_with(|| {
                let next = buckets.len();
                buckets.push((None, Vec::new()));
                next
            });
            if let Some((_, list)) = buckets.get_mut(idx) {
                list.push(m);
            }
        }
    }

    let mut materials: Vec<ThreeMfMaterial> = Vec::new();
    let mut color_to_mat_idx: BTreeMap<[u8; 4], usize> = BTreeMap::new();

    for (col_opt, _) in &buckets {
        if let Some(rgba) = col_opt {
            if !color_to_mat_idx.contains_key(rgba) {
                let mat_idx = materials.len();
                let display_color = format_rgba_hex(*rgba);
                let hex_code = display_color.trim_start_matches('#');
                materials.push(ThreeMfMaterial {
                    index: mat_idx,
                    name: format!("material_{mat_idx}_{hex_code}"),
                    rgba: *rgba,
                    display_color,
                });
                color_to_mat_idx.insert(*rgba, mat_idx);
            }
        }
    }

    // Reserve resource id="1" for `<basematerials>` whenever at least one material exists.
    let mut next_obj_id = if materials.is_empty() { 1usize } else { 2usize };
    let mut objects: Vec<ThreeMfObjectPart> = Vec::with_capacity(buckets.len());
    let mut total_triangles = 0usize;
    let mut total_vertices = 0usize;
    let mut total_volume = 0.0f64;

    for (col_opt, meshes) in buckets {
        let mut combined = if meshes.len() == 1 {
            meshes.into_iter().next().unwrap_or_default()
        } else {
            weld_mesh(&merge_many_meshes(meshes))
        };
        if combined.is_empty() {
            continue;
        }
        if let Some(rgba) = col_opt {
            combined.triangle_colors = vec![Some(rgba); combined.triangles.len()];
        }
        let metrics = analyze_mesh(&combined);
        let (material_index, color_hex, name) = match col_opt {
            Some(rgba) => {
                let midx = color_to_mat_idx.get(&rgba).copied();
                let hex = format_rgba_hex(rgba);
                let hex_code = hex.trim_start_matches('#');
                let obj_name = format!("color_{}_{}", midx.unwrap_or(0), hex_code);
                (midx, hex, obj_name)
            }
            None => (None, "default".to_string(), "default".to_string()),
        };

        total_triangles = total_triangles.saturating_add(metrics.triangle_count);
        total_vertices = total_vertices.saturating_add(metrics.vertex_count);
        total_volume += metrics.volume;

        objects.push(ThreeMfObjectPart {
            object_id: next_obj_id,
            name,
            material_index,
            rgba: col_opt,
            color_hex,
            mesh: combined,
            triangle_count: metrics.triangle_count,
            vertex_count: metrics.vertex_count,
            volume_mm3: metrics.volume,
            surface_area_mm2: metrics.surface_area,
            is_watertight: metrics.is_watertight,
            euler_characteristic: metrics.euler_characteristic,
            bbox_min: metrics.bbox_min,
            bbox_max: metrics.bbox_max,
        });
        next_obj_id += 1;
    }

    ThreeMfAssembly {
        unit: "millimeter".to_string(),
        title: title.map(str::to_string),
        materials,
        objects,
        total_triangles,
        total_vertices,
        total_volume_mm3: total_volume,
    }
}

/// Build a multi-material [`ThreeMfAssembly`] by partitioning a [`TriangleMesh`] by color.
pub fn build_3mf_assembly_from_mesh(mesh: &TriangleMesh, title: Option<&str>) -> ThreeMfAssembly {
    let groups = partition_mesh_by_color(mesh);
    build_3mf_assembly_from_groups(&groups, title)
}

/// Export a [`ThreeMfAssembly`] into a deterministic, AMS/MMU-slicer-ready OPC/ZIP 3MF archive.
///
/// Emits:
/// - `[Content_Types].xml`
/// - `_rels/.rels`
/// - `3D/3dmodel.model` containing `<basematerials id="1">` with sRGB `#RRGGBBAA` `<base>`
///   colors, one distinct `<object>` per color/material group referencing `pid="1" pindex="..."`,
///   and `<build><item objectid="..."/></build>` entries for every object.
pub fn export_3mf_assembly(assembly: &ThreeMfAssembly) -> Vec<u8> {
    let content_types = r#"<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>
"#;

    let rels = r#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
"#;

    let est_cap = 1024
        + assembly.total_vertices.saturating_mul(64)
        + assembly.total_triangles.saturating_mul(72);
    let mut model = String::with_capacity(est_cap);

    let unit = if assembly.unit.is_empty() {
        "millimeter"
    } else {
        assembly.unit.as_str()
    };

    model.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    let _ = writeln!(
        model,
        "<model unit=\"{}\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">",
        escape_xml_attr(unit)
    );
    model.push_str("  <metadata name=\"Application\">openscad-rs</metadata>\n");
    if let Some(ref title) = assembly.title {
        if !title.is_empty() {
            let _ = writeln!(
                model,
                "  <metadata name=\"Title\">{}</metadata>",
                escape_xml_text(title)
            );
        }
    }
    model.push_str("  <resources>\n");

    let has_materials = !assembly.materials.is_empty();
    if has_materials {
        model.push_str("    <basematerials id=\"1\">\n");
        for mat in &assembly.materials {
            let hex = format_rgba_hex(mat.rgba);
            let _ = writeln!(
                model,
                "      <base name=\"{}\" displaycolor=\"{hex}\"/>",
                escape_xml_attr(&mat.name)
            );
        }
        model.push_str("    </basematerials>\n");
    }

    let mut emitted_object_ids: Vec<usize> = Vec::with_capacity(assembly.objects.len());
    let mut next_fallback_id = if has_materials { 2usize } else { 1usize };

    for obj in &assembly.objects {
        let oid = if obj.object_id == 0 || (has_materials && obj.object_id == 1) {
            let assigned = next_fallback_id;
            next_fallback_id += 1;
            assigned
        } else {
            next_fallback_id = next_fallback_id.max(obj.object_id + 1);
            obj.object_id
        };
        emitted_object_ids.push(oid);

        let clean_name = escape_xml_attr(&obj.name);
        if let Some(pidx) = obj.material_index.filter(|&i| i < assembly.materials.len()) {
            let _ = writeln!(
                model,
                "    <object id=\"{oid}\" type=\"model\" name=\"{clean_name}\" pid=\"1\" pindex=\"{pidx}\">"
            );
        } else {
            let _ = writeln!(
                model,
                "    <object id=\"{oid}\" type=\"model\" name=\"{clean_name}\">"
            );
        }

        model.push_str("      <mesh>\n");
        model.push_str("        <vertices>\n");
        for v in &obj.mesh.vertices {
            let x = clean_zero(v.0);
            let y = clean_zero(v.1);
            let z = clean_zero(v.2);
            let _ = writeln!(
                model,
                "          <vertex x=\"{x:.6}\" y=\"{y:.6}\" z=\"{z:.6}\"/>"
            );
        }
        model.push_str("        </vertices>\n");
        model.push_str("        <triangles>\n");
        let valid_pidx = obj.material_index.filter(|&i| i < assembly.materials.len());
        let v_len = obj.mesh.vertices.len();
        for &[i0, i1, i2] in &obj.mesh.triangles {
            if i0 < v_len && i1 < v_len && i2 < v_len {
                if let Some(pidx) = valid_pidx {
                    let _ = writeln!(
                        model,
                        "          <triangle v1=\"{i0}\" v2=\"{i1}\" v3=\"{i2}\" pid=\"1\" pindex=\"{pidx}\"/>"
                    );
                } else {
                    let _ = writeln!(
                        model,
                        "          <triangle v1=\"{i0}\" v2=\"{i1}\" v3=\"{i2}\"/>"
                    );
                }
            }
        }
        model.push_str("        </triangles>\n");
        model.push_str("      </mesh>\n");
        model.push_str("    </object>\n");
    }

    // Emit an empty fallback object if the assembly had zero non-empty parts so the 3MF remains valid.
    if emitted_object_ids.is_empty() {
        let oid = if has_materials { 2 } else { 1 };
        let _ = writeln!(model, "    <object id=\"{oid}\" type=\"model\">");
        model.push_str("      <mesh>\n");
        model.push_str("        <vertices/>\n");
        model.push_str("        <triangles/>\n");
        model.push_str("      </mesh>\n");
        model.push_str("    </object>\n");
        emitted_object_ids.push(oid);
    }

    model.push_str("  </resources>\n");
    model.push_str("  <build>\n");
    for oid in emitted_object_ids {
        let _ = writeln!(model, "    <item objectid=\"{oid}\"/>");
    }
    model.push_str("  </build>\n");
    model.push_str("</model>\n");

    let entries: [(&str, &[u8]); 3] = [
        ("[Content_Types].xml", content_types.as_bytes()),
        ("_rels/.rels", rels.as_bytes()),
        ("3D/3dmodel.model", model.as_bytes()),
    ];
    build_deterministic_zip(&entries)
}

/// Convenience helper: partition a colored [`TriangleMesh`] into distinct `<object>` entries
/// referencing `<basematerials>` and export as an AMS/MMU-ready 3MF archive.
pub fn export_3mf_multi(mesh: &TriangleMesh) -> Vec<u8> {
    let assembly = build_3mf_assembly_from_mesh(mesh, None);
    export_3mf_assembly(&assembly)
}

#[derive(Debug, Clone)]
struct ParsedBaseEntry {
    name: String,
    rgba: Option<[u8; 4]>,
}

#[derive(Debug, Clone)]
struct ParsedObject {
    id: String,
    name: Option<String>,
    default_mat: Option<(String, usize)>,
    mesh: Option<TriangleMesh>,
    components: Vec<(String, Mat4)>,
}

/// Parse a multi-object, multi-material 3MF (OPC ZIP + XML) archive into a [`ThreeMfAssembly`],
/// preserving every `<basematerials>` palette entry, separate `<object>` mesh, `<build><item>`
/// transform, `<components>` hierarchy, and exact per-object triangle counts and volumes.
///
/// Enforces all security guards from [`crate::import_3mf`]: archive size, zip-bomb ratio and
/// uncompressed caps, CRC32 integrity, internal path confinement, vertex/triangle caps, and
/// component recursion depth limits.
pub fn import_3mf_assembly(bytes: &[u8]) -> ScadResult<ThreeMfAssembly> {
    if bytes.is_empty() {
        return Err(ScadError::ExportError("empty 3MF archive".to_string()));
    }
    if bytes.len() > MAX_3MF_ARCHIVE_BYTES {
        return Err(ScadError::LimitExceeded(format!(
            "3MF archive size {} exceeds safety limit ({MAX_3MF_ARCHIVE_BYTES} bytes)",
            bytes.len()
        )));
    }

    let entries = extract_zip_entries(bytes)?;
    let model_path = resolve_3mf_model_path(&entries)?;
    let model_bytes = entries.get(&model_path).ok_or_else(|| {
        ScadError::ExportError(format!(
            "3MF model entry '{model_path}' not found in archive"
        ))
    })?;
    let xml = std::str::from_utf8(model_bytes)
        .map_err(|_| ScadError::ExportError("3MF model XML is not valid UTF-8".to_string()))?;

    parse_3mf_assembly_xml(xml)
}

fn unit_scale_to_mm(unit: &str) -> f64 {
    match unit.trim().to_ascii_lowercase().as_str() {
        "micron" => 0.001,
        "centimeter" => 10.0,
        "inch" => 25.4,
        "foot" => 304.8,
        "meter" => 1000.0,
        _ => 1.0,
    }
}

fn parse_3mf_assembly_xml(xml: &str) -> ScadResult<ThreeMfAssembly> {
    let tokens = tokenize_xml_tags(xml);

    let mut unit = "millimeter".to_string();
    let mut unit_scale = 1.0f64;
    let mut material_groups: BTreeMap<String, Vec<ParsedBaseEntry>> = BTreeMap::new();
    let mut material_order: Vec<(String, usize)> = Vec::new();
    let mut objects: BTreeMap<String, ParsedObject> = BTreeMap::new();
    let mut object_order: Vec<String> = Vec::new();
    let mut build_items: Vec<(String, Mat4)> = Vec::new();

    let mut cur_mat_id: Option<String> = None;
    let mut cur_obj_id: Option<String> = None;
    let mut cur_obj_name: Option<String> = None;
    let mut cur_obj_default_mat: Option<(String, usize)> = None;
    let mut cur_vertices: Vec<Vec3> = Vec::new();
    let mut cur_triangles: Vec<[usize; 3]> = Vec::new();
    let mut cur_tri_colors: Vec<Option<[u8; 4]>> = Vec::new();
    let mut cur_has_mesh = false;
    let mut cur_components: Vec<(String, Mat4)> = Vec::new();
    let mut in_mesh = false;
    let mut in_build = false;

    for tok in tokens {
        match tok {
            XmlToken::Start {
                name,
                attrs,
                self_closing,
            } => match name.as_str() {
                "model" => {
                    if let Some(u) = attrs.get("unit") {
                        unit = u.clone();
                        unit_scale = unit_scale_to_mm(u);
                    }
                }
                "basematerials" => {
                    if let Some(id) = attrs.get("id") {
                        material_groups.entry(id.clone()).or_default();
                        if !self_closing {
                            cur_mat_id = Some(id.clone());
                        }
                    }
                }
                "base" => {
                    if let Some(ref mid) = cur_mat_id {
                        let color = attrs
                            .get("displaycolor")
                            .and_then(|c| parse_hex_color_rgba(c));
                        let list = material_groups.entry(mid.clone()).or_default();
                        let entry_idx = list.len();
                        let mat_name = attrs
                            .get("name")
                            .map(|s| unescape_xml_attr(s))
                            .unwrap_or_else(|| format!("material_{entry_idx}"));
                        list.push(ParsedBaseEntry {
                            name: mat_name,
                            rgba: color,
                        });
                        material_order.push((mid.clone(), entry_idx));
                    }
                }
                "object" => {
                    if let Some(id) = attrs.get("id") {
                        cur_obj_id = Some(id.clone());
                        cur_obj_name = attrs.get("name").map(|s| unescape_xml_attr(s));
                        cur_obj_default_mat = match (attrs.get("pid"), attrs.get("pindex")) {
                            (Some(pid), Some(pidx)) => {
                                pidx.parse::<usize>().ok().map(|idx| (pid.clone(), idx))
                            }
                            _ => None,
                        };
                        cur_vertices.clear();
                        cur_triangles.clear();
                        cur_tri_colors.clear();
                        cur_has_mesh = false;
                        cur_components.clear();
                        if self_closing {
                            cur_obj_id = None;
                        }
                    }
                }
                "mesh" => {
                    if cur_obj_id.is_some() && !self_closing {
                        in_mesh = true;
                        cur_has_mesh = true;
                    }
                }
                "vertex" if in_mesh => {
                    if cur_vertices.len() >= MAX_3MF_VERTICES {
                        return Err(ScadError::LimitExceeded(
                            "3MF vertex count exceeds safety limit".to_string(),
                        ));
                    }
                    let x = parse_attr_f64(&attrs, "x")?;
                    let y = parse_attr_f64(&attrs, "y")?;
                    let z = parse_attr_f64(&attrs, "z")?;
                    cur_vertices.push(Vec3(x, y, z));
                }
                "triangle" if in_mesh => {
                    if cur_triangles.len() >= MAX_3MF_TRIANGLES {
                        return Err(ScadError::LimitExceeded(
                            "3MF triangle count exceeds safety limit".to_string(),
                        ));
                    }
                    let v1 = parse_attr_usize(&attrs, "v1")?;
                    let v2 = parse_attr_usize(&attrs, "v2")?;
                    let v3 = parse_attr_usize(&attrs, "v3")?;
                    if v1 >= cur_vertices.len()
                        || v2 >= cur_vertices.len()
                        || v3 >= cur_vertices.len()
                    {
                        return Err(ScadError::ExportError(format!(
                            "3MF triangle vertex index ({v1}, {v2}, {v3}) out of bounds (vertices={})",
                            cur_vertices.len()
                        )));
                    }
                    cur_triangles.push([v1, v2, v3]);
                    let tri_mat = match (
                        attrs.get("pid"),
                        attrs.get("pindex").or_else(|| attrs.get("p1")),
                    ) {
                        (Some(pid), Some(pidx)) => {
                            pidx.parse::<usize>().ok().map(|idx| (pid.clone(), idx))
                        }
                        _ => None,
                    };
                    let resolved_rgba =
                        tri_mat
                            .as_ref()
                            .or(cur_obj_default_mat.as_ref())
                            .and_then(|(pid, idx)| {
                                material_groups.get(pid)?.get(*idx).and_then(|e| e.rgba)
                            });
                    cur_tri_colors.push(resolved_rgba);
                }
                "component" if cur_obj_id.is_some() => {
                    if let Some(oid) = attrs.get("objectid") {
                        let mat = match attrs.get("transform") {
                            Some(t) => parse_3mf_transform(t)?,
                            None => Mat4::identity(),
                        };
                        cur_components.push((oid.clone(), mat));
                    }
                }
                "build" => {
                    if !self_closing {
                        in_build = true;
                    }
                }
                "item" if in_build => {
                    if let Some(oid) = attrs.get("objectid") {
                        let mat = match attrs.get("transform") {
                            Some(t) => parse_3mf_transform(t)?,
                            None => Mat4::identity(),
                        };
                        build_items.push((oid.clone(), mat));
                    }
                }
                _ => {}
            },
            XmlToken::End { name } => match name.as_str() {
                "basematerials" => {
                    cur_mat_id = None;
                }
                "mesh" => {
                    in_mesh = false;
                }
                "object" => {
                    if let Some(oid) = cur_obj_id.take() {
                        let mesh = if cur_has_mesh && !cur_triangles.is_empty() {
                            let has_any_color = cur_tri_colors.iter().any(Option::is_some);
                            Some(TriangleMesh {
                                vertices: std::mem::take(&mut cur_vertices),
                                triangles: std::mem::take(&mut cur_triangles),
                                triangle_colors: if has_any_color {
                                    std::mem::take(&mut cur_tri_colors)
                                } else {
                                    Vec::new()
                                },
                            })
                        } else {
                            cur_vertices.clear();
                            cur_triangles.clear();
                            cur_tri_colors.clear();
                            None
                        };
                        if !objects.contains_key(&oid) {
                            object_order.push(oid.clone());
                        }
                        objects.insert(
                            oid.clone(),
                            ParsedObject {
                                id: oid,
                                name: cur_obj_name.take(),
                                default_mat: cur_obj_default_mat.take(),
                                mesh,
                                components: std::mem::take(&mut cur_components),
                            },
                        );
                    }
                    in_mesh = false;
                }
                "build" => {
                    in_build = false;
                }
                _ => {}
            },
        }
    }

    if objects.is_empty() {
        return Err(ScadError::ExportError(
            "3MF model contains no <object> definitions".to_string(),
        ));
    }

    // Build unified material table preserving palette order.
    let mut materials: Vec<ThreeMfMaterial> = Vec::new();
    let mut key_to_mat_idx: BTreeMap<(String, usize), usize> = BTreeMap::new();
    let mut rgba_to_mat_idx: BTreeMap<[u8; 4], usize> = BTreeMap::new();
    for (gid, idx) in material_order {
        if let Some(entry) = material_groups.get(&gid).and_then(|v| v.get(idx)) {
            if let Some(rgba) = entry.rgba {
                let mat_idx = materials.len();
                let display_color = format_rgba_hex(rgba);
                materials.push(ThreeMfMaterial {
                    index: mat_idx,
                    name: entry.name.clone(),
                    rgba,
                    display_color,
                });
                key_to_mat_idx.insert((gid, idx), mat_idx);
                rgba_to_mat_idx.entry(rgba).or_insert(mat_idx);
            }
        }
    }

    let root_mat = if (unit_scale - 1.0).abs() > 1e-12 {
        Mat4::scale(unit_scale, unit_scale, unit_scale)
    } else {
        Mat4::identity()
    };

    let mut collected_parts: Vec<ThreeMfObjectPart> = Vec::new();
    let mut total_tris = 0usize;
    let mut next_auto_id = if materials.is_empty() { 1usize } else { 2usize };

    let mut ctx = CollectAssemblyCtx {
        objects: &objects,
        materials: &materials,
        key_to_mat_idx: &key_to_mat_idx,
        rgba_to_mat_idx: &rgba_to_mat_idx,
        total_tris: &mut total_tris,
        next_auto_id: &mut next_auto_id,
        out: &mut collected_parts,
    };

    if build_items.is_empty() {
        for oid in &object_order {
            collect_assembly_object(oid, &root_mat, 0, &mut ctx)?;
        }
    } else {
        for (oid, item_mat) in &build_items {
            let mat = root_mat.mul(item_mat);
            collect_assembly_object(oid, &mat, 0, &mut ctx)?;
        }
    }

    let total_triangles: usize = collected_parts.iter().map(|o| o.triangle_count).sum();
    let total_vertices: usize = collected_parts.iter().map(|o| o.vertex_count).sum();
    let total_volume_mm3: f64 = collected_parts.iter().map(|o| o.volume_mm3).sum();

    Ok(ThreeMfAssembly {
        unit,
        title: None,
        materials,
        objects: collected_parts,
        total_triangles,
        total_vertices,
        total_volume_mm3,
    })
}

struct CollectAssemblyCtx<'a> {
    objects: &'a BTreeMap<String, ParsedObject>,
    materials: &'a [ThreeMfMaterial],
    key_to_mat_idx: &'a BTreeMap<(String, usize), usize>,
    rgba_to_mat_idx: &'a BTreeMap<[u8; 4], usize>,
    total_tris: &'a mut usize,
    next_auto_id: &'a mut usize,
    out: &'a mut Vec<ThreeMfObjectPart>,
}

fn collect_assembly_object(
    oid: &str,
    transform: &Mat4,
    depth: usize,
    ctx: &mut CollectAssemblyCtx<'_>,
) -> ScadResult<()> {
    if depth > MAX_3MF_COMPONENT_DEPTH {
        return Err(ScadError::LimitExceeded(format!(
            "3MF component nesting depth exceeded safety limit ({MAX_3MF_COMPONENT_DEPTH})"
        )));
    }
    let Some(obj) = ctx.objects.get(oid) else {
        return Err(ScadError::ExportError(format!(
            "3MF references unknown object id '{oid}'"
        )));
    };

    if let Some(ref raw_mesh) = obj.mesh {
        *ctx.total_tris = ctx.total_tris.saturating_add(raw_mesh.triangles.len());
        if *ctx.total_tris > MAX_3MF_TRIANGLES {
            return Err(ScadError::LimitExceeded(
                "3MF expanded triangle count exceeds safety limit".to_string(),
            ));
        }

        let mut inst = raw_mesh.clone();
        if !transform.is_identity(1e-12) {
            inst.transform(transform);
        }
        let welded = weld_mesh(&inst);
        if !welded.is_empty() {
            let metrics = analyze_mesh(&welded);
            let parsed_oid = obj.id.parse::<usize>().ok().unwrap_or(*ctx.next_auto_id);
            *ctx.next_auto_id = (*ctx.next_auto_id).max(parsed_oid + 1);

            let mat_idx = obj
                .default_mat
                .as_ref()
                .and_then(|k| ctx.key_to_mat_idx.get(k).copied())
                .or_else(|| {
                    welded
                        .triangle_colors
                        .iter()
                        .flatten()
                        .next()
                        .and_then(|rgba| ctx.rgba_to_mat_idx.get(rgba).copied())
                });
            let rgba = mat_idx
                .and_then(|i| ctx.materials.get(i).map(|m| m.rgba))
                .or_else(|| welded.triangle_colors.iter().flatten().next().copied());
            let color_hex = rgba
                .map(format_rgba_hex)
                .unwrap_or_else(|| "default".to_string());
            let part_name = obj
                .name
                .clone()
                .unwrap_or_else(|| format!("object_{parsed_oid}"));

            ctx.out.push(ThreeMfObjectPart {
                object_id: parsed_oid,
                name: part_name,
                material_index: mat_idx,
                rgba,
                color_hex,
                mesh: welded,
                triangle_count: metrics.triangle_count,
                vertex_count: metrics.vertex_count,
                volume_mm3: metrics.volume,
                surface_area_mm2: metrics.surface_area,
                is_watertight: metrics.is_watertight,
                euler_characteristic: metrics.euler_characteristic,
                bbox_min: metrics.bbox_min,
                bbox_max: metrics.bbox_max,
            });
        }
    }

    for (child_id, child_mat) in &obj.components {
        let next_mat = transform.mul(child_mat);
        collect_assembly_object(child_id, &next_mat, depth + 1, ctx)?;
    }

    Ok(())
}

#[inline]
fn clean_zero(v: f64) -> f64 {
    if v.abs() < 1e-12 {
        0.0
    } else {
        v
    }
}

fn escape_xml_attr(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            c => out.push(c),
        }
    }
    out
}

fn escape_xml_text(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            c => out.push(c),
        }
    }
    out
}

fn unescape_xml_attr(s: &str) -> String {
    s.replace("&quot;", "\"")
        .replace("&apos;", "'")
        .replace("&lt;", "<")
        .replace("&gt;", ">")
        .replace("&amp;", "&")
}
