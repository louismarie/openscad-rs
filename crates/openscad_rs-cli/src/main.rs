#![forbid(unsafe_code)]

use clap::{Parser, Subcommand, ValueEnum};
use openscad_rs_core::{
    analyze_geometry_2d, analyze_mesh, arrange_build_plate, build_assembly_bom, check_printability,
    compile_scad_file_ordered, export_3mf, export_3mf_assembly, export_3mf_multi, export_dxf,
    export_obj, export_off, export_stl_ascii, export_stl_binary, export_svg,
    extract_customizer_params, import_3mf, import_obj, import_off, import_stl, parse_bed_spec,
    parse_camera, parse_define_arg, parse_imgsize, parse_projection, parse_shading,
    render_contact_sheet_png, render_mesh_png, simplify_mesh, CameraSpec, CompileOutput, ParamType,
    ParamValue, PlateOptions, PrintCheckOptions, ProjectionMode, RenderOptions, ShadingMode,
    SimplifyOptions,
};
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::thread;
use std::time::{Duration, Instant, SystemTime};

#[derive(Debug, Clone, Copy, ValueEnum)]
enum ExportFormat {
    Binstl,
    Asciistl,
    Stl,
    Obj,
    Off,
    #[value(name = "3mf")]
    Threemf,
    Svg,
    Dxf,
    Png,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Extract OpenSCAD/Thingiverse Customizer parameter metadata from a .scad file
    Params {
        /// Input .scad script file
        #[arg(value_name = "INPUT.scad")]
        input: PathBuf,

        /// Emit structured Customizer metadata as JSON
        #[arg(long = "json")]
        json: bool,
    },

    /// Render a pure-Rust headless 3D PNG preview without GPU or X11
    Preview {
        /// Input .scad script file
        #[arg(value_name = "INPUT.scad")]
        input: PathBuf,

        /// Output PNG file path
        #[arg(short = 'o', long = "output", value_name = "OUT.png")]
        output: PathBuf,

        /// Image dimensions WIDTH,HEIGHT (default: 800,600)
        #[arg(long = "imgsize", default_value = "800,600", value_name = "W,H")]
        imgsize: String,

        /// OpenSCAD camera: 6 values (eyex,eyey,eyez,cx,cy,cz) or 7 values (tx,ty,tz,rx,ry,rz,dist)
        #[arg(long = "camera", value_name = "SPEC")]
        camera: Option<String>,

        /// Projection mode: perspective (p) or ortho (o)
        #[arg(long = "projection", default_value = "perspective")]
        projection: String,

        /// Surface shading mode: phong, flat, or wireframe
        #[arg(long = "shading", default_value = "phong")]
        shading: String,

        /// Overlay triangle edges / wireframe lines on top of shaded surface
        #[arg(long = "edges")]
        edges: bool,

        /// Render a 2x2 4-view orthographic + isometric contact sheet (Front / Top / Right / Iso)
        #[arg(long = "sheet")]
        sheet: bool,

        /// Override top-level variables (`-D var=val`), repeatable in order
        #[arg(short = 'D', long = "define", value_name = "VAR=VAL")]
        defines: Vec<String>,

        /// Print compile + PNG render metrics as JSON
        #[arg(long = "stats")]
        stats: bool,
    },

    /// Analyze a .scad model for FDM/SLA 3D-printability (watertightness, overhangs, wall thickness, islands, build plate, filament mass/cost)
    CheckPrint {
        /// Input .scad script file
        #[arg(value_name = "INPUT.scad")]
        input: PathBuf,

        /// Maximum unsupported overhang angle from vertical in degrees (default: 45)
        #[arg(long = "max-overhang-deg", default_value_t = 45.0)]
        max_overhang_deg: f64,

        /// Minimum acceptable wall thickness in mm (default: 0.8)
        #[arg(long = "min-wall-mm", default_value_t = 0.8)]
        min_wall_mm: f64,

        /// Effective material fill percentage for filament mass/cost estimate (default: 100)
        #[arg(long = "infill-pct", default_value_t = 100.0)]
        infill_pct: f64,

        /// Override top-level variables (`-D var=val`), repeatable in order
        #[arg(short = 'D', long = "define", value_name = "VAR=VAL")]
        defines: Vec<String>,

        /// Emit full 3D-printability preflight report as structured JSON
        #[arg(long = "json")]
        json: bool,
    },

    /// Display engine metadata, or inspect a .scad model with geometry, Customizer params, and parametric assembly BOM
    Info {
        /// Optional input .scad script file to inspect (if omitted, prints engine capabilities)
        #[arg(value_name = "INPUT.scad")]
        input: Option<PathBuf>,

        /// Override top-level variables (`-D var=val`), repeatable in order
        #[arg(short = 'D', long = "define", value_name = "VAR=VAL")]
        defines: Vec<String>,

        /// Emit structured JSON output
        #[arg(long = "json")]
        json: bool,
    },

    /// Auto-arrange all multi-part components flat onto Z=0 inside a 3D-printer build bed with 2D MaxRects bin packing & Assembly BOM
    Plate {
        /// Input .scad script file
        #[arg(value_name = "INPUT.scad")]
        input: PathBuf,

        /// Build-bed dimensions WxD or WxDxH in mm (default: 220x220)
        #[arg(long = "bed", default_value = "220x220", value_name = "WxD")]
        bed: String,

        /// Minimum XY spacing margin between adjacent parts in mm (default: 4)
        #[arg(long = "spacing", default_value_t = 4.0, value_name = "MM")]
        spacing: f64,

        /// Output arranged build-plate mesh (.stl, .3mf, .obj, or .off)
        #[arg(short = 'o', long = "output", value_name = "OUT.stl")]
        output: Option<PathBuf>,

        /// Explicit export format for -o output (defaults to extension)
        #[arg(long = "export-format", value_enum)]
        export_format: Option<ExportFormat>,

        /// Emit arranged Assembly BOM & bed placement coordinates as JSON to stdout
        #[arg(long = "bom-json")]
        bom_json: bool,

        /// Optional file path to write the arranged Assembly BOM JSON
        #[arg(long = "bom-out", value_name = "BOM.json")]
        bom_out: Option<PathBuf>,

        /// Disable 90-degree Z-axis rotation during 2D bin packing
        #[arg(long = "no-rotate")]
        no_rotate: bool,

        /// Maximum unsupported overhang angle in degrees for per-part BOM overhang % (default: 45)
        #[arg(long = "max-overhang-deg", default_value_t = 45.0)]
        max_overhang_deg: f64,

        /// Write partial plate mesh even when one or more parts overflow the build bed
        #[arg(long = "allow-overflow")]
        allow_overflow: bool,

        /// Override top-level variables (`-D var=val`), repeatable in order
        #[arg(short = 'D', long = "define", value_name = "VAR=VAL")]
        defines: Vec<String>,
    },

    /// Decimate a .scad or mesh (.stl/.obj/.off/.3mf) using watertight Garland-Heckbert QEM simplification
    Simplify {
        /// Input .scad script or 3D mesh (.stl, .obj, .off, .3mf)
        #[arg(value_name = "INPUT")]
        input: PathBuf,

        /// Target fraction of triangles to keep in (0.0, 1.0] (default: 0.5)
        #[arg(long = "target-ratio", default_value_t = 0.5, value_name = "RATIO")]
        target_ratio: f64,

        /// Explicit target triangle count (overrides --target-ratio when specified)
        #[arg(long = "target-triangles", value_name = "COUNT")]
        target_triangles: Option<usize>,

        /// Optional maximum per-collapse quadric error threshold
        #[arg(long = "max-error", value_name = "ERR")]
        max_error: Option<f64>,

        /// Minimum normal cosine similarity to accept a collapse (default: 0.25)
        #[arg(long = "min-normal-dot", default_value_t = 0.25)]
        min_normal_dot: f64,

        /// Disable local Lindstrom-Turk volume-preservation placement constraint
        #[arg(long = "no-preserve-volume")]
        no_preserve_volume: bool,

        /// Allow collapsing open boundary edges on non-watertight meshes
        #[arg(long = "allow-boundary-collapse")]
        allow_boundary_collapse: bool,

        /// Output simplified 3D mesh file (.stl, .3mf, .obj, .off, or .png)
        #[arg(short = 'o', long = "output", value_name = "OUT.stl")]
        output: Option<PathBuf>,

        /// Explicit export format for -o output (defaults to extension)
        #[arg(long = "export-format", value_enum)]
        export_format: Option<ExportFormat>,

        /// Override top-level variables (`-D var=val`) when input is a .scad file
        #[arg(short = 'D', long = "define", value_name = "VAR=VAL")]
        defines: Vec<String>,

        /// Emit simplification geometry/topology report as JSON
        #[arg(long = "json")]
        json: bool,
    },

    /// Watch a .scad file and all its include/use/import dependencies, re-rendering on changes
    Watch {
        /// Input .scad script file
        #[arg(value_name = "INPUT.scad")]
        input: PathBuf,

        /// Output file path (.stl, .obj, .off, .3mf, .svg, .dxf, or .png)
        #[arg(short = 'o', long = "output", value_name = "FILE")]
        output: PathBuf,

        /// Explicit export format (defaults to output extension)
        #[arg(long = "export-format", value_enum)]
        export_format: Option<ExportFormat>,

        /// Override top-level variables (`-D var=val`), repeatable in order
        #[arg(short = 'D', long = "define", value_name = "VAR=VAL")]
        defines: Vec<String>,

        /// Polling interval in milliseconds (default: 200)
        #[arg(long = "interval-ms", default_value_t = 200)]
        interval_ms: u64,

        /// Optional PNG image size when watching to .png output (default: 800,600)
        #[arg(long = "imgsize", default_value = "800,600", value_name = "W,H")]
        imgsize: String,

        /// Optional OpenSCAD camera spec when watching to .png output
        #[arg(long = "camera", value_name = "SPEC")]
        camera: Option<String>,

        /// Projection mode for .png output: perspective (p) or ortho (o)
        #[arg(long = "projection", default_value = "perspective")]
        projection: String,

        /// Surface shading mode for .png output: phong, flat, or wireframe
        #[arg(long = "shading", default_value = "phong")]
        shading: String,

        /// Overlay wireframe edges for .png output
        #[arg(long = "edges")]
        edges: bool,

        /// Stop automatically after N renders (useful for scripting/testing; unlimited if omitted)
        #[arg(long = "max-renders")]
        max_renders: Option<usize>,

        /// Print JSON stats after each successful render
        #[arg(long = "stats")]
        stats: bool,
    },
}

#[derive(Debug, Parser)]
#[command(
    name = "openscad-rs",
    version,
    about = "Pure-Rust .scad compiler, BVH-accelerated BSP CSG engine, headless 3D PNG renderer, live watcher, Customizer extractor, and STL/OBJ/OFF/3MF/SVG/DXF exporter compatible with OpenSCAD.",
    args_conflicts_with_subcommands = true
)]
struct Cli {
    #[command(subcommand)]
    command: Option<Command>,

    /// Output file path (.stl, .obj, .off, .3mf, .svg, .dxf, or .png)
    #[arg(short = 'o', long = "output", value_name = "FILE")]
    output: Option<PathBuf>,

    /// Override top-level variables (`-D var=val`), repeatable in order
    #[arg(short = 'D', long = "define", value_name = "VAR=VAL")]
    defines: Vec<String>,

    /// Explicit export format (defaults to extension: .stl -> binstl, .obj -> obj, .off -> off, .3mf -> 3mf, .svg -> svg, .dxf -> dxf, .png -> png)
    #[arg(long = "export-format", value_enum)]
    export_format: Option<ExportFormat>,

    /// Image dimensions WIDTH,HEIGHT when exporting .png (default: 800,600)
    #[arg(long = "imgsize", default_value = "800,600", value_name = "W,H")]
    imgsize: String,

    /// OpenSCAD camera spec when exporting .png
    #[arg(long = "camera", value_name = "SPEC")]
    camera: Option<String>,

    /// Projection mode when exporting .png: perspective (p) or ortho (o)
    #[arg(long = "projection", default_value = "perspective")]
    projection: String,

    /// Shading mode when exporting .png: phong, flat, or wireframe
    #[arg(long = "shading", default_value = "phong")]
    shading: String,

    /// Overlay wireframe edges when exporting .png
    #[arg(long = "edges")]
    edges: bool,

    /// Render a 2x2 4-view orthographic + isometric contact sheet when exporting .png
    #[arg(long = "sheet")]
    sheet: bool,

    /// Print mesh geometry & topology metrics as JSON
    #[arg(long = "stats")]
    stats: bool,

    /// Print target upstream compatibility info
    #[arg(long = "info")]
    info: bool,

    /// Input .scad script file
    #[arg(value_name = "INPUT.scad")]
    input: Option<PathBuf>,
}

fn parse_defines(raw: &[String]) -> Result<Vec<(String, String)>, String> {
    let mut ordered = Vec::with_capacity(raw.len());
    for entry in raw {
        let pair = parse_define_arg(entry).map_err(|e| e.to_string())?;
        ordered.push(pair);
    }
    Ok(ordered)
}

fn build_render_options(
    imgsize: &str,
    camera: Option<&str>,
    projection: &str,
    shading: &str,
    edges: bool,
) -> Result<RenderOptions, String> {
    let (width, height) = parse_imgsize(imgsize).map_err(|e| e.to_string())?;
    let camera_spec = match camera {
        Some(spec) => parse_camera(spec).map_err(|e| e.to_string())?,
        None => CameraSpec::Auto,
    };
    let proj: ProjectionMode = parse_projection(projection).map_err(|e| e.to_string())?;
    let shade: ShadingMode = parse_shading(shading).map_err(|e| e.to_string())?;
    Ok(RenderOptions {
        width,
        height,
        camera: camera_spec,
        projection: proj,
        shading: shade,
        draw_edges: edges,
        ..RenderOptions::default()
    })
}

fn infer_format(output: &Path, explicit: Option<ExportFormat>) -> ExportFormat {
    if let Some(fmt) = explicit {
        return fmt;
    }
    match output
        .extension()
        .and_then(|e| e.to_str())
        .map(str::to_ascii_lowercase)
        .as_deref()
    {
        Some("obj") => ExportFormat::Obj,
        Some("off") => ExportFormat::Off,
        Some("3mf") => ExportFormat::Threemf,
        Some("svg") => ExportFormat::Svg,
        Some("dxf") => ExportFormat::Dxf,
        Some("png") => ExportFormat::Png,
        _ => ExportFormat::Binstl,
    }
}

fn write_atomic(path: &Path, bytes: &[u8]) -> Result<(), String> {
    let tmp_name = format!(
        ".{}.tmp.{}",
        path.file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("openscad_rs_out"),
        std::process::id()
    );
    let tmp_path = path.with_file_name(tmp_name);
    if fs::write(&tmp_path, bytes).is_ok() && fs::rename(&tmp_path, path).is_ok() {
        return Ok(());
    }
    let _ = fs::remove_file(&tmp_path);
    fs::write(path, bytes).map_err(|e| format!("failed to write '{}': {e}", path.display()))
}

fn export_compiled(
    compiled: &CompileOutput,
    input_path: &Path,
    out_path: &Path,
    fmt: ExportFormat,
    render_opts: &RenderOptions,
    sheet: bool,
) -> Result<Option<serde_json::Value>, String> {
    let solid_name = input_path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("openscad_model");
    match fmt {
        ExportFormat::Binstl | ExportFormat::Stl => {
            let bytes = export_stl_binary(&compiled.mesh);
            write_atomic(out_path, &bytes)?;
            Ok(None)
        }
        ExportFormat::Asciistl => {
            let text = export_stl_ascii(&compiled.mesh, solid_name);
            write_atomic(out_path, text.as_bytes())?;
            Ok(None)
        }
        ExportFormat::Obj => {
            let text = export_obj(&compiled.mesh);
            write_atomic(out_path, text.as_bytes())?;
            Ok(None)
        }
        ExportFormat::Off => {
            let text = export_off(&compiled.mesh);
            write_atomic(out_path, text.as_bytes())?;
            Ok(None)
        }
        ExportFormat::Threemf => {
            let bytes = if !compiled.color_groups.is_empty() || compiled.mesh.has_colors() {
                let assembly = compiled.to_3mf_assembly(Some(solid_name));
                export_3mf_assembly(&assembly)
            } else {
                export_3mf(&compiled.mesh)
            };
            write_atomic(out_path, &bytes)?;
            Ok(None)
        }
        ExportFormat::Svg => {
            if compiled.geometry_2d.is_empty() {
                return Err("Current top level object is not a 2D object.".to_string());
            }
            let text = export_svg(&compiled.geometry_2d);
            write_atomic(out_path, text.as_bytes())?;
            Ok(None)
        }
        ExportFormat::Dxf => {
            if compiled.geometry_2d.is_empty() {
                return Err("Current top level object is not a 2D object.".to_string());
            }
            let text = export_dxf(&compiled.geometry_2d);
            write_atomic(out_path, text.as_bytes())?;
            Ok(None)
        }
        ExportFormat::Png => {
            let t_ren = Instant::now();
            if sheet {
                let rendered = render_contact_sheet_png(&compiled.mesh, render_opts)
                    .map_err(|e| e.to_string())?;
                let render_ms = t_ren.elapsed().as_secs_f64() * 1000.0;
                write_atomic(out_path, &rendered.png_bytes)?;
                Ok(Some(serde_json::json!({
                    "sheet": true,
                    "width": rendered.width,
                    "height": rendered.height,
                    "png_bytes": rendered.png_bytes.len(),
                    "render_ms": (render_ms * 1000.0).round() / 1000.0,
                    "rendered_triangles": rendered.rendered_triangles,
                    "covered_pixels": rendered.covered_pixels,
                    "coverage_pct": (rendered.coverage_ratio * 10_000.0).round() / 100.0,
                    "distinct_colors": rendered.distinct_colors,
                    "views": rendered.views,
                })))
            } else {
                let rendered =
                    render_mesh_png(&compiled.mesh, render_opts).map_err(|e| e.to_string())?;
                let render_ms = t_ren.elapsed().as_secs_f64() * 1000.0;
                write_atomic(out_path, &rendered.png_bytes)?;
                Ok(Some(serde_json::json!({
                    "sheet": false,
                    "width": rendered.width,
                    "height": rendered.height,
                    "png_bytes": rendered.png_bytes.len(),
                    "render_ms": (render_ms * 1000.0).round() / 1000.0,
                    "rendered_triangles": rendered.rendered_triangles,
                    "covered_pixels": rendered.covered_pixels,
                    "coverage_pct": (rendered.coverage_ratio * 10_000.0).round() / 100.0,
                    "distinct_colors": rendered.distinct_colors,
                })))
            }
        }
    }
}

fn format_param_value(v: &ParamValue) -> String {
    match v {
        ParamValue::Number(n) => {
            if (n - n.round()).abs() < 1e-12 && n.abs() < 1e15 {
                format!("{}", n.round() as i64)
            } else {
                format!("{n}")
            }
        }
        ParamValue::Bool(b) => b.to_string(),
        ParamValue::String(s) => format!("{s:?}"),
        ParamValue::Vector(items) => {
            let parts: Vec<String> = items.iter().map(format_param_value).collect();
            format!("[{}]", parts.join(", "))
        }
    }
}

fn run_params(input: PathBuf, as_json: bool) -> Result<(), String> {
    let src = fs::read_to_string(&input)
        .map_err(|e| format!("failed to read '{}': {e}", input.display()))?;
    let spec = extract_customizer_params(&src);

    if as_json {
        let payload = serde_json::json!({
            "file": input.display().to_string(),
            "tabs": spec.tabs,
            "parameters": spec.parameters,
        });
        let pretty = serde_json::to_string_pretty(&payload)
            .map_err(|e| format!("failed to serialize Customizer JSON: {e}"))?;
        println!("{pretty}");
        return Ok(());
    }

    for tab in &spec.tabs {
        println!("[{tab}]");
        for p in spec.parameters.iter().filter(|p| &p.tab == tab) {
            let ty = match p.param_type {
                ParamType::Number => "number",
                ParamType::Boolean => "boolean",
                ParamType::String => "string",
                ParamType::Vector => "vector",
            };
            let mut meta = Vec::new();
            if let (Some(mn), Some(mx)) = (p.min, p.max) {
                if let Some(st) = p.step {
                    meta.push(format!("range=[{mn}:{st}:{mx}]"));
                } else {
                    meta.push(format!("range=[{mn}:{mx}]"));
                }
            } else if let Some(st) = p.step {
                meta.push(format!("step={st}"));
            }
            if let Some(ml) = p.max_length {
                meta.push(format!("max_length={ml}"));
            }
            if let Some(ref opts) = p.options {
                let labels: Vec<String> = opts
                    .iter()
                    .map(|o| format!("{} ({})", o.label, format_param_value(&o.value)))
                    .collect();
                meta.push(format!("options=[{}]", labels.join(", ")));
            }
            let meta_str = if meta.is_empty() {
                String::new()
            } else {
                format!("  {}", meta.join(" "))
            };
            println!(
                "  {} ({}) = {}{}",
                p.name,
                ty,
                format_param_value(&p.default),
                meta_str
            );
            if let Some(ref desc) = p.description {
                println!("    # {desc}");
            }
        }
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_preview(
    input: PathBuf,
    output: PathBuf,
    imgsize: String,
    camera: Option<String>,
    projection: String,
    shading: String,
    edges: bool,
    sheet: bool,
    raw_defines: Vec<String>,
    stats: bool,
) -> Result<(), String> {
    let defines = parse_defines(&raw_defines)?;
    let render_opts =
        build_render_options(&imgsize, camera.as_deref(), &projection, &shading, edges)?;

    let t0 = Instant::now();
    let compiled = compile_scad_file_ordered(&input, &defines).map_err(|e| e.to_string())?;
    let compile_ms = t0.elapsed().as_secs_f64() * 1000.0;

    for line in &compiled.echoes {
        eprintln!("{line}");
    }

    let png_meta = export_compiled(
        &compiled,
        &input,
        &output,
        ExportFormat::Png,
        &render_opts,
        sheet,
    )?;

    if stats {
        let metrics = analyze_mesh(&compiled.mesh);
        let summary = serde_json::json!({
            "input": input.display().to_string(),
            "output": output.display().to_string(),
            "compile_ms": (compile_ms * 1000.0).round() / 1000.0,
            "preview": png_meta,
            "metrics": metrics,
        });
        let pretty = serde_json::to_string_pretty(&summary)
            .map_err(|e| format!("failed to format preview stats: {e}"))?;
        println!("{pretty}");
    }
    Ok(())
}

fn run_check_print(
    input: PathBuf,
    max_overhang_deg: f64,
    min_wall_mm: f64,
    infill_pct: f64,
    raw_defines: Vec<String>,
    as_json: bool,
) -> Result<(), String> {
    if !max_overhang_deg.is_finite() || !(0.0..=90.0).contains(&max_overhang_deg) {
        return Err(format!(
            "invalid --max-overhang-deg '{max_overhang_deg}': expected value in 0..=90"
        ));
    }
    if !min_wall_mm.is_finite() || min_wall_mm < 0.0 {
        return Err(format!(
            "invalid --min-wall-mm '{min_wall_mm}': expected non-negative finite value"
        ));
    }
    if !infill_pct.is_finite() || !(0.0..=100.0).contains(&infill_pct) {
        return Err(format!(
            "invalid --infill-pct '{infill_pct}': expected value in 0..=100"
        ));
    }

    let defines = parse_defines(&raw_defines)?;
    let t0 = Instant::now();
    let compiled = compile_scad_file_ordered(&input, &defines).map_err(|e| e.to_string())?;
    let compile_ms = t0.elapsed().as_secs_f64() * 1000.0;

    for line in &compiled.echoes {
        eprintln!("{line}");
    }

    let t1 = Instant::now();
    let opts = PrintCheckOptions {
        max_overhang_deg,
        min_wall_mm,
        infill_pct,
        ..PrintCheckOptions::default()
    };
    let report = check_printability(&compiled.mesh, &opts);
    let check_ms = t1.elapsed().as_secs_f64() * 1000.0;

    if as_json {
        let payload = serde_json::json!({
            "file": input.display().to_string(),
            "compile_ms": (compile_ms * 1000.0).round() / 1000.0,
            "check_ms": (check_ms * 1000.0).round() / 1000.0,
            "report": report,
        });
        let pretty = serde_json::to_string_pretty(&payload)
            .map_err(|e| format!("failed to format check-print JSON: {e}"))?;
        println!("{pretty}");
        return Ok(());
    }

    let status = if report.ready_without_supports {
        "READY (no supports needed)"
    } else if report.printable {
        "PRINTABLE (warnings / supports recommended)"
    } else {
        "NOT PRINTABLE (topology errors)"
    };
    println!(
        "3D-Printability Preflight: {}  [{}]",
        input.display(),
        status
    );
    println!(
        "  Geometry:  {} tris, {} verts | watertight={} manifold={} euler={} genus={:?}",
        report.metrics.triangle_count,
        report.metrics.vertex_count,
        report.metrics.is_watertight,
        report.metrics.is_manifold,
        report.metrics.euler_characteristic,
        report.metrics.genus
    );
    println!(
        "  Size:      {:.2} x {:.2} x {:.2} mm | volume={:.2} mm^3 ({:.2} cm^3)",
        report.dimensions_mm[0],
        report.dimensions_mm[1],
        report.dimensions_mm[2],
        report.volume_mm3,
        report.volume_cm3
    );
    println!(
        "  Bodies:    {} component(s), {} floating island(s) | bed contact={:.2} mm^2",
        report.connected_components, report.floating_islands, report.overhangs.bed_contact_area_mm2
    );
    println!(
        "  Overhangs: max={:.1} deg (limit {:.1} deg) | area={:.2} mm^2 ({:.2}%, {} tris) | supports={}",
        report.overhangs.worst_overhang_deg,
        report.overhangs.threshold_deg,
        report.overhangs.overhang_area_mm2,
        report.overhangs.overhang_area_pct,
        report.overhangs.overhang_triangles,
        report.overhangs.needs_supports
    );
    println!(
        "  Walls:     min={:?} mm, median={:?} mm (limit {:.2} mm) | thin={:.2}% ({} sampled facets)",
        report.wall_thickness.min_wall_mm,
        report.wall_thickness.median_wall_mm,
        report.wall_thickness.threshold_mm,
        report.wall_thickness.thin_wall_area_pct,
        report.wall_thickness.sampled_facets
    );
    for bp in &report.build_plates {
        println!(
            "  Plate {}: fits={} (rotated_xy={})",
            bp.name, bp.fits, bp.fits_rotated_xy
        );
    }
    println!("  Filament ({:.0}% fill):", infill_pct);
    for f in &report.filament_estimates {
        println!(
            "    {:<4}: {:>6.2} g | {:>5.2} m (1.75mm) | ~${:.3}",
            f.material, f.mass_g, f.filament_length_m_175mm, f.estimated_cost_usd
        );
    }
    if !report.issues.is_empty() {
        println!("  Issues ({}):", report.issues.len());
        for issue in &report.issues {
            println!("    [{}] {}: {}", issue.severity, issue.code, issue.message);
        }
    }
    Ok(())
}

fn run_info(input: Option<PathBuf>, raw_defines: Vec<String>, as_json: bool) -> Result<(), String> {
    let engine_meta = serde_json::json!({
        "name": "openscad-rs",
        "version": env!("CARGO_PKG_VERSION"),
        "target": "openscad/openscad (C++/CGAL)",
        "unsafe_code": "forbidden",
        "export_formats": ["stl", "binstl", "asciistl", "obj", "off", "3mf", "svg", "dxf", "png"],
        "subcommands": ["preview", "check-print", "plate", "simplify", "info", "params", "watch"],
        "features": [
            "csg_scene_graph_optimizer",
            "bvh_csg_booleans",
            "multi_material_3mf_assembly",
            "watertight_qem_simplifier",
            "headless_png_renderer",
            "4view_contact_sheet",
            "3d_printability_preflight",
            "multi_part_plate_arranger",
            "parametric_assembly_bom",
            "customizer_params",
            "live_watch"
        ]
    });

    let Some(input_path) = input else {
        if as_json {
            let pretty = serde_json::to_string_pretty(&engine_meta)
                .map_err(|e| format!("failed to serialize info JSON: {e}"))?;
            println!("{pretty}");
        } else {
            println!(
                "openscad-rs v{} targeting compatibility with openscad/openscad (C++/CGAL)",
                env!("CARGO_PKG_VERSION")
            );
            println!(
                "  Export formats: stl, obj, off, 3mf, svg, dxf, png (single & 4-view --sheet)"
            );
            println!("  Subcommands:    preview, check-print, plate, info, params, watch");
        }
        return Ok(());
    };

    let defines = parse_defines(&raw_defines)?;
    let src = fs::read_to_string(&input_path)
        .map_err(|e| format!("failed to read '{}': {e}", input_path.display()))?;
    let customizer = extract_customizer_params(&src);

    let t0 = Instant::now();
    let compiled = compile_scad_file_ordered(&input_path, &defines).map_err(|e| e.to_string())?;
    let compile_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let metrics = analyze_mesh(&compiled.mesh);
    let bom = build_assembly_bom(&compiled.mesh);
    let printability = check_printability(&compiled.mesh, &PrintCheckOptions::default());
    let threemf_summary = compiled
        .to_3mf_assembly(input_path.file_stem().and_then(|s| s.to_str()))
        .summary();

    if as_json {
        let payload = serde_json::json!({
            "engine": engine_meta,
            "file": input_path.display().to_string(),
            "compile_ms": (compile_ms * 1000.0).round() / 1000.0,
            "echoes": compiled.echoes,
            "dependencies": compiled.dependencies.iter().map(|p| p.display().to_string()).collect::<Vec<_>>(),
            "area_2d": compiled.geometry_2d.total_area(),
            "metrics": metrics,
            "csg_opt": compiled.csg_opt_stats,
            "threemf_assembly": threemf_summary,
            "bom": bom,
            "printability": printability,
            "customizer": customizer,
        });
        let pretty = serde_json::to_string_pretty(&payload)
            .map_err(|e| format!("failed to serialize model info JSON: {e}"))?;
        println!("{pretty}");
        return Ok(());
    }

    println!(
        "Model Info: {} ({:.2} ms)",
        input_path.display(),
        compile_ms
    );
    println!(
        "  Assembly BOM: {} part(s), {} tris, {:.2} mm^3 ({:.2} cm^3), PLA {:.2} g, PETG {:.2} g",
        bom.total_parts,
        bom.total_triangles,
        bom.total_volume_mm3,
        bom.total_volume_cm3,
        bom.pla_mass_g,
        bom.petg_mass_g
    );
    for part in &bom.parts {
        println!(
            "    {} [{}]: {:.1}x{:.1}x{:.1} mm | {:.2} mm^3 | PLA {:.2} g",
            part.part_id,
            part.color_hex,
            part.dimensions_mm[0],
            part.dimensions_mm[1],
            part.dimensions_mm[2],
            part.volume_mm3,
            part.pla_mass_g
        );
    }
    println!(
        "  Printability: printable={} ready_without_supports={} overhangs={:.2}% islands={}",
        printability.printable,
        printability.ready_without_supports,
        printability.overhangs.overhang_area_pct,
        printability.floating_islands
    );
    println!(
        "  Customizer:   {} tab(s), {} parameter(s)",
        customizer.tabs.len(),
        customizer.parameters.len()
    );
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_plate(
    input: PathBuf,
    bed: String,
    spacing: f64,
    output: Option<PathBuf>,
    explicit_fmt: Option<ExportFormat>,
    bom_json: bool,
    bom_out: Option<PathBuf>,
    no_rotate: bool,
    max_overhang_deg: f64,
    allow_overflow: bool,
    raw_defines: Vec<String>,
) -> Result<(), String> {
    let defines = parse_defines(&raw_defines)?;
    let (bed_w, bed_d, bed_h) = parse_bed_spec(&bed).map_err(|e| e.to_string())?;
    let opts = PlateOptions {
        bed_width_mm: bed_w,
        bed_depth_mm: bed_d,
        bed_height_mm: bed_h,
        spacing_mm: spacing,
        allow_rotation_90: !no_rotate,
        max_overhang_deg,
    };

    let t0 = Instant::now();
    let compiled = compile_scad_file_ordered(&input, &defines).map_err(|e| e.to_string())?;
    let compile_ms = t0.elapsed().as_secs_f64() * 1000.0;
    for line in &compiled.echoes {
        eprintln!("{line}");
    }

    let t_pack = Instant::now();
    let result = arrange_build_plate(&compiled.mesh, &opts).map_err(|e| e.to_string())?;
    let pack_ms = t_pack.elapsed().as_secs_f64() * 1000.0;

    let payload = serde_json::json!({
        "file": input.display().to_string(),
        "output": output.as_ref().map(|p| p.display().to_string()),
        "compile_ms": (compile_ms * 1000.0).round() / 1000.0,
        "pack_ms": (pack_ms * 1000.0).round() / 1000.0,
        "bom": result.bom,
    });
    let pretty_json = serde_json::to_string_pretty(&payload)
        .map_err(|e| format!("failed to serialize plate BOM JSON: {e}"))?;

    if let Some(ref bom_path) = bom_out {
        write_atomic(bom_path, pretty_json.as_bytes())?;
    }

    if let Some(ref out_path) = output {
        if result.bom.all_fit || allow_overflow {
            let fmt = infer_format(out_path, explicit_fmt);
            let stem = input
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("plate");
            match fmt {
                ExportFormat::Binstl | ExportFormat::Stl => {
                    write_atomic(out_path, &export_stl_binary(&result.mesh))?;
                }
                ExportFormat::Asciistl => {
                    write_atomic(out_path, export_stl_ascii(&result.mesh, stem).as_bytes())?;
                }
                ExportFormat::Obj => {
                    write_atomic(out_path, export_obj(&result.mesh).as_bytes())?;
                }
                ExportFormat::Off => {
                    write_atomic(out_path, export_off(&result.mesh).as_bytes())?;
                }
                ExportFormat::Threemf => {
                    let bytes = if result.mesh.has_colors() {
                        export_3mf_multi(&result.mesh)
                    } else {
                        export_3mf(&result.mesh)
                    };
                    write_atomic(out_path, &bytes)?;
                }
                ExportFormat::Png => {
                    let rendered = render_mesh_png(&result.mesh, &RenderOptions::default())
                        .map_err(|e| e.to_string())?;
                    write_atomic(out_path, &rendered.png_bytes)?;
                }
                ExportFormat::Svg | ExportFormat::Dxf => {
                    return Err(
                        "plate output requires a 3D mesh format (.stl, .3mf, .obj, .off) or .png"
                            .to_string(),
                    );
                }
            }
        }
    }

    if bom_json {
        println!("{pretty_json}");
    } else {
        println!(
            "Build-Plate Auto-Arranger: {} -> bed {:.1}x{:.1} mm (spacing {:.1} mm) [{:.2} ms]",
            input.display(),
            result.bom.bed_width_mm,
            result.bom.bed_depth_mm,
            result.bom.spacing_mm,
            pack_ms
        );
        println!(
            "  Parts: {}/{} placed (overflow={}), floating_eliminated={}, zero_overlaps={}, bed_contained={}",
            result.bom.placed_parts,
            result.bom.total_parts,
            result.bom.overflow_parts,
            result.bom.floating_parts_eliminated,
            result.bom.zero_overlaps_verified,
            result.bom.bed_contained_verified
        );
        println!(
            "  Usage: {:.1}x{:.1} mm ({:.2}% bed) | {:.2} mm^3 ({:.2} cm^3) | PLA {:.2} g | PETG {:.2} g",
            result.bom.used_footprint_mm[0],
            result.bom.used_footprint_mm[1],
            result.bom.bed_utilization_pct,
            result.bom.total_volume_mm3,
            result.bom.total_volume_cm3,
            result.bom.total_pla_mass_g,
            result.bom.total_petg_mass_g
        );
        for part in &result.bom.parts {
            println!(
                "    {} [{}]: {:.1}x{:.1}x{:.1} mm @ [{:.1},{:.1}]..[{:.1},{:.1}] (rot90={}, dropZ={:.1}mm) | {:.1} mm^3 | PLA {:.2} g | ovh {:.1}%",
                part.part_id,
                part.color_hex,
                part.dimensions_mm[0],
                part.dimensions_mm[1],
                part.dimensions_mm[2],
                part.bed_bbox_min[0],
                part.bed_bbox_min[1],
                part.bed_bbox_max[0],
                part.bed_bbox_max[1],
                part.rotated_90_z,
                part.z_dropped_mm,
                part.volume_mm3,
                part.pla_mass_g,
                part.overhang_area_pct
            );
        }
        if !result.bom.overflows.is_empty() {
            println!("  Overflow ({}):", result.bom.overflows.len());
            for ov in &result.bom.overflows {
                println!(
                    "    {}: {:.1}x{:.1}x{:.1} mm — {}",
                    ov.part_id,
                    ov.dimensions_mm[0],
                    ov.dimensions_mm[1],
                    ov.dimensions_mm[2],
                    ov.reason
                );
            }
        }
    }

    if !result.bom.all_fit && !allow_overflow {
        let summary = result
            .bom
            .overflows
            .iter()
            .map(|o| format!("{} ({})", o.part_id, o.reason))
            .collect::<Vec<_>>()
            .join("; ");
        return Err(format!(
            "build-plate overflow: {} of {} part(s) did not fit on {:.1}x{:.1} mm bed: {summary}",
            result.bom.overflow_parts,
            result.bom.total_parts,
            result.bom.bed_width_mm,
            result.bom.bed_depth_mm
        ));
    }

    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_simplify(
    input: PathBuf,
    target_ratio: f64,
    target_triangles: Option<usize>,
    max_error: Option<f64>,
    min_normal_dot: f64,
    no_preserve_volume: bool,
    allow_boundary_collapse: bool,
    output: Option<PathBuf>,
    explicit_fmt: Option<ExportFormat>,
    raw_defines: Vec<String>,
    as_json: bool,
) -> Result<(), String> {
    let t0 = Instant::now();
    let ext = input
        .extension()
        .and_then(|e| e.to_str())
        .map(str::to_ascii_lowercase);
    let mesh = match ext.as_deref() {
        Some("stl") => {
            let raw = fs::read(&input)
                .map_err(|e| format!("failed to read '{}': {e}", input.display()))?;
            import_stl(&raw).map_err(|e| e.to_string())?
        }
        Some("obj") => {
            let raw = fs::read(&input)
                .map_err(|e| format!("failed to read '{}': {e}", input.display()))?;
            import_obj(&raw).map_err(|e| e.to_string())?
        }
        Some("off") => {
            let raw = fs::read(&input)
                .map_err(|e| format!("failed to read '{}': {e}", input.display()))?;
            import_off(&raw).map_err(|e| e.to_string())?
        }
        Some("3mf") => {
            let raw = fs::read(&input)
                .map_err(|e| format!("failed to read '{}': {e}", input.display()))?;
            import_3mf(&raw).map_err(|e| e.to_string())?
        }
        _ => {
            let defines = parse_defines(&raw_defines)?;
            let compiled =
                compile_scad_file_ordered(&input, &defines).map_err(|e| e.to_string())?;
            for line in &compiled.echoes {
                eprintln!("{line}");
            }
            compiled.mesh
        }
    };
    let load_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let sopts = SimplifyOptions {
        target_ratio,
        target_triangles,
        max_error,
        min_normal_dot,
        preserve_volume: !no_preserve_volume,
        preserve_boundary: !allow_boundary_collapse,
    };

    let t1 = Instant::now();
    let result = simplify_mesh(&mesh, &sopts).map_err(|e| e.to_string())?;
    let simplify_ms = t1.elapsed().as_secs_f64() * 1000.0;

    if let Some(ref out_path) = output {
        let fmt = infer_format(out_path, explicit_fmt);
        let solid_name = input
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("simplified_mesh");
        match fmt {
            ExportFormat::Binstl | ExportFormat::Stl => {
                let bytes = export_stl_binary(&result.mesh);
                write_atomic(out_path, &bytes)?;
            }
            ExportFormat::Asciistl => {
                let text = export_stl_ascii(&result.mesh, solid_name);
                write_atomic(out_path, text.as_bytes())?;
            }
            ExportFormat::Obj => {
                let text = export_obj(&result.mesh);
                write_atomic(out_path, text.as_bytes())?;
            }
            ExportFormat::Off => {
                let text = export_off(&result.mesh);
                write_atomic(out_path, text.as_bytes())?;
            }
            ExportFormat::Threemf => {
                let bytes = if result.mesh.has_colors() {
                    export_3mf_multi(&result.mesh)
                } else {
                    export_3mf(&result.mesh)
                };
                write_atomic(out_path, &bytes)?;
            }
            ExportFormat::Png => {
                let rendered = render_mesh_png(&result.mesh, &RenderOptions::default())
                    .map_err(|e| e.to_string())?;
                write_atomic(out_path, &rendered.png_bytes)?;
            }
            ExportFormat::Svg | ExportFormat::Dxf => {
                return Err(
                    "simplify output requires a 3D mesh format (.stl, .3mf, .obj, .off) or .png"
                        .to_string(),
                );
            }
        }
    }

    if as_json {
        let payload = serde_json::json!({
            "input": input.display().to_string(),
            "output": output.as_ref().map(|p| p.display().to_string()),
            "load_ms": (load_ms * 1000.0).round() / 1000.0,
            "simplify_ms": (simplify_ms * 1000.0).round() / 1000.0,
            "report": result.report,
        });
        let pretty = serde_json::to_string_pretty(&payload)
            .map_err(|e| format!("failed to format simplify JSON: {e}"))?;
        println!("{pretty}");
    } else {
        let r = &result.report;
        println!(
            "Watertight QEM Simplify: {} -> {} tris ({:.1}% reduction, ratio={:.3}) [{:.2} ms]",
            input.display(),
            r.simplified_triangles,
            r.reduction_pct,
            r.achieved_ratio,
            simplify_ms
        );
        println!(
            "  Original:   {} verts, {} tris, vol={:.3}, area={:.3}, wt={}, manifold={}, chi={}",
            r.original_vertices,
            r.original_triangles,
            r.original_volume,
            r.original_surface_area,
            r.original_watertight,
            r.original_manifold,
            r.original_euler
        );
        println!(
            "  Simplified: {} verts, {} tris, vol={:.3} (dV={:.3}%), area={:.3}, wt={}, manifold={}, chi={}",
            r.simplified_vertices,
            r.simplified_triangles,
            r.simplified_volume,
            r.volume_error_pct,
            r.simplified_surface_area,
            r.simplified_watertight,
            r.simplified_manifold,
            r.simplified_euler
        );
        println!(
            "  Collapses:  applied={}, rejected_topology={}, rejected_normal={}, max_err={:.3e}",
            r.collapses_applied,
            r.collapses_rejected_topology,
            r.collapses_rejected_normal,
            r.max_applied_error
        );
    }

    Ok(())
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct FileStamp {
    modified: Option<SystemTime>,
    len: u64,
    content_hash: u64,
}

fn fnv1a_64(bytes: &[u8]) -> u64 {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        hash ^= u64::from(b);
        hash = hash.wrapping_mul(0x0100_0000_01b3);
    }
    hash
}

fn read_file_stamp(path: &Path) -> Option<FileStamp> {
    let meta = fs::metadata(path).ok()?;
    let modified = meta.modified().ok();
    let len = meta.len();
    let bytes = fs::read(path).ok()?;
    Some(FileStamp {
        modified,
        len,
        content_hash: fnv1a_64(&bytes),
    })
}

fn snapshot_stamps(paths: &BTreeSet<PathBuf>) -> BTreeMap<PathBuf, Option<FileStamp>> {
    paths
        .iter()
        .map(|p| (p.clone(), read_file_stamp(p)))
        .collect()
}

#[allow(clippy::too_many_arguments)]
fn run_watch(
    input: PathBuf,
    output: PathBuf,
    explicit_fmt: Option<ExportFormat>,
    raw_defines: Vec<String>,
    interval_ms: u64,
    imgsize: String,
    camera: Option<String>,
    projection: String,
    shading: String,
    edges: bool,
    max_renders: Option<usize>,
    stats: bool,
) -> Result<(), String> {
    let defines = parse_defines(&raw_defines)?;
    let fmt = infer_format(&output, explicit_fmt);
    let render_opts =
        build_render_options(&imgsize, camera.as_deref(), &projection, &shading, edges)?;
    let poll_sleep = Duration::from_millis(interval_ms.max(20));

    let root_canon = fs::canonicalize(&input).unwrap_or_else(|_| input.clone());
    let mut watched: BTreeSet<PathBuf> = BTreeSet::new();
    watched.insert(root_canon.clone());

    let mut render_count = 0usize;
    let mut last_stamps: BTreeMap<PathBuf, Option<FileStamp>> = BTreeMap::new();

    loop {
        let current_stamps = snapshot_stamps(&watched);
        if render_count == 0 || current_stamps != last_stamps {
            let t0 = Instant::now();
            match compile_scad_file_ordered(&input, &defines) {
                Ok(compiled) => {
                    let compile_ms = t0.elapsed().as_secs_f64() * 1000.0;
                    for line in &compiled.echoes {
                        eprintln!("{line}");
                    }
                    // Refresh watched set with all resolved include/use/import dependencies.
                    watched.clear();
                    watched.insert(root_canon.clone());
                    for dep in &compiled.dependencies {
                        watched.insert(dep.clone());
                    }

                    match export_compiled(&compiled, &input, &output, fmt, &render_opts, false) {
                        Ok(png_meta) => {
                            render_count += 1;
                            eprintln!(
                                "[watch #{render_count}] {} -> {} ({} tris, {:.2} ms, watching {} file(s))",
                                input.display(),
                                output.display(),
                                compiled.mesh.triangles.len(),
                                compile_ms,
                                watched.len()
                            );
                            if stats {
                                let metrics = analyze_mesh(&compiled.mesh);
                                let payload = serde_json::json!({
                                    "render": render_count,
                                    "input": input.display().to_string(),
                                    "output": output.display().to_string(),
                                    "compile_ms": (compile_ms * 1000.0).round() / 1000.0,
                                    "watched_files": watched.len(),
                                    "preview": png_meta,
                                    "metrics": metrics,
                                });
                                if let Ok(pretty) = serde_json::to_string_pretty(&payload) {
                                    println!("{pretty}");
                                }
                            }
                        }
                        Err(e) => {
                            eprintln!("[watch] export error: {e}");
                        }
                    }
                }
                Err(e) => {
                    eprintln!("[watch] compile error: {e}");
                    if render_count == 0 && max_renders == Some(1) {
                        return Err(e.to_string());
                    }
                }
            }
            last_stamps = snapshot_stamps(&watched);
            if let Some(limit) = max_renders {
                if render_count >= limit {
                    return Ok(());
                }
            }
        }
        thread::sleep(poll_sleep);
    }
}

fn run(cli: Cli) -> Result<(), String> {
    if let Some(cmd) = cli.command {
        return match cmd {
            Command::Params { input, json } => run_params(input, json),
            Command::Preview {
                input,
                output,
                imgsize,
                camera,
                projection,
                shading,
                edges,
                sheet,
                defines,
                stats,
            } => run_preview(
                input, output, imgsize, camera, projection, shading, edges, sheet, defines, stats,
            ),
            Command::CheckPrint {
                input,
                max_overhang_deg,
                min_wall_mm,
                infill_pct,
                defines,
                json,
            } => run_check_print(
                input,
                max_overhang_deg,
                min_wall_mm,
                infill_pct,
                defines,
                json,
            ),
            Command::Info {
                input,
                defines,
                json,
            } => run_info(input, defines, json),
            Command::Plate {
                input,
                bed,
                spacing,
                output,
                export_format,
                bom_json,
                bom_out,
                no_rotate,
                max_overhang_deg,
                allow_overflow,
                defines,
            } => run_plate(
                input,
                bed,
                spacing,
                output,
                export_format,
                bom_json,
                bom_out,
                no_rotate,
                max_overhang_deg,
                allow_overflow,
                defines,
            ),
            Command::Simplify {
                input,
                target_ratio,
                target_triangles,
                max_error,
                min_normal_dot,
                no_preserve_volume,
                allow_boundary_collapse,
                output,
                export_format,
                defines,
                json,
            } => run_simplify(
                input,
                target_ratio,
                target_triangles,
                max_error,
                min_normal_dot,
                no_preserve_volume,
                allow_boundary_collapse,
                output,
                export_format,
                defines,
                json,
            ),
            Command::Watch {
                input,
                output,
                export_format,
                defines,
                interval_ms,
                imgsize,
                camera,
                projection,
                shading,
                edges,
                max_renders,
                stats,
            } => run_watch(
                input,
                output,
                export_format,
                defines,
                interval_ms,
                imgsize,
                camera,
                projection,
                shading,
                edges,
                max_renders,
                stats,
            ),
        };
    }

    if cli.info {
        println!(
            "openscad-rs v{} targeting compatibility with openscad/openscad (C++/CGAL)",
            env!("CARGO_PKG_VERSION")
        );
        return Ok(());
    }

    let Some(input_path) = cli.input else {
        return Err(
            "missing input .scad file (usage: openscad-rs -o out.stl input.scad [-D var=val]... | openscad-rs preview input.scad -o out.png | openscad-rs watch input.scad -o out.stl | openscad-rs params input.scad --json)"
                .to_string(),
        );
    };

    let defines = parse_defines(&cli.defines)?;
    let render_opts = build_render_options(
        &cli.imgsize,
        cli.camera.as_deref(),
        &cli.projection,
        &cli.shading,
        cli.edges,
    )?;

    let t0 = Instant::now();
    let compiled = compile_scad_file_ordered(&input_path, &defines).map_err(|e| e.to_string())?;
    let compile_ms = t0.elapsed().as_secs_f64() * 1000.0;

    for line in &compiled.echoes {
        eprintln!("{line}");
    }

    let mut png_meta = None;
    if let Some(ref out_path) = cli.output {
        let fmt = infer_format(out_path, cli.export_format);
        png_meta = export_compiled(
            &compiled,
            &input_path,
            out_path,
            fmt,
            &render_opts,
            cli.sheet,
        )?;
    }

    if cli.stats || cli.output.is_none() {
        let metrics = analyze_mesh(&compiled.mesh);
        let metrics_2d =
            (!compiled.geometry_2d.is_empty()).then(|| analyze_geometry_2d(&compiled.geometry_2d));
        let summary = serde_json::json!({
            "input": input_path.display().to_string(),
            "output": cli.output.as_ref().map(|p| p.display().to_string()),
            "compile_ms": (compile_ms * 1000.0).round() / 1000.0,
            "echoes": compiled.echoes,
            "area_2d": compiled.geometry_2d.total_area(),
            "metrics_2d": metrics_2d,
            "csg_opt": compiled.csg_opt_stats,
            "preview": png_meta,
            "metrics": metrics,
        });
        let pretty = serde_json::to_string_pretty(&summary)
            .map_err(|e| format!("failed to format stats: {e}"))?;
        println!("{pretty}");
    }

    Ok(())
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    match run(cli) {
        Ok(()) => ExitCode::SUCCESS,
        Err(msg) => {
            eprintln!("error: {msg}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_defines_valid_and_invalid() {
        let defs = parse_defines(&[
            "count=8".to_string(),
            "size=[10,20,30]".to_string(),
            "label=\"V2\"".to_string(),
            "hollow=true".to_string(),
            "count=12".to_string(),
        ])
        .unwrap();
        assert_eq!(defs.len(), 5);
        assert_eq!(defs[0], ("count".to_string(), "8".to_string()));
        assert_eq!(defs[1], ("size".to_string(), "[10,20,30]".to_string()));
        assert_eq!(defs[2], ("label".to_string(), "\"V2\"".to_string()));
        assert_eq!(defs[3], ("hollow".to_string(), "true".to_string()));
        assert_eq!(defs[4], ("count".to_string(), "12".to_string()));
        assert!(parse_defines(&["bad_define".to_string()]).is_err());
        assert!(parse_defines(&["123=5".to_string()]).is_err());
    }

    #[test]
    fn test_cli_flags_match_openscad() {
        let cli = Cli::try_parse_from([
            "openscad-rs",
            "-o",
            "part.stl",
            "-D",
            "r=5",
            "-D",
            "h=20",
            "--stats",
            "part.scad",
        ])
        .unwrap();
        assert!(cli.command.is_none());
        assert_eq!(cli.output, Some(PathBuf::from("part.stl")));
        assert_eq!(cli.input, Some(PathBuf::from("part.scad")));
        assert_eq!(cli.defines, vec!["r=5", "h=20"]);
        assert!(cli.stats);
    }

    #[test]
    fn test_cli_params_subcommand() {
        let cli = Cli::try_parse_from(["openscad-rs", "params", "box.scad", "--json"]).unwrap();
        match cli.command {
            Some(Command::Params { input, json }) => {
                assert_eq!(input, PathBuf::from("box.scad"));
                assert!(json);
            }
            _ => panic!("expected params subcommand"),
        }
    }

    #[test]
    fn test_cli_preview_subcommand() {
        let cli = Cli::try_parse_from([
            "openscad-rs",
            "preview",
            "gear.scad",
            "-o",
            "gear.png",
            "--imgsize",
            "800,600",
            "--camera",
            "0,0,0,55,0,25,120",
            "--projection",
            "ortho",
            "--edges",
        ])
        .unwrap();
        match cli.command {
            Some(Command::Preview {
                input,
                output,
                imgsize,
                camera,
                projection,
                edges,
                ..
            }) => {
                assert_eq!(input, PathBuf::from("gear.scad"));
                assert_eq!(output, PathBuf::from("gear.png"));
                assert_eq!(imgsize, "800,600");
                assert_eq!(camera.as_deref(), Some("0,0,0,55,0,25,120"));
                assert_eq!(projection, "ortho");
                assert!(edges);
            }
            _ => panic!("expected preview subcommand"),
        }
    }

    #[test]
    fn test_cli_watch_subcommand() {
        let cli = Cli::try_parse_from([
            "openscad-rs",
            "watch",
            "model.scad",
            "-o",
            "model.stl",
            "--interval-ms",
            "100",
            "--max-renders",
            "1",
        ])
        .unwrap();
        match cli.command {
            Some(Command::Watch {
                input,
                output,
                interval_ms,
                max_renders,
                ..
            }) => {
                assert_eq!(input, PathBuf::from("model.scad"));
                assert_eq!(output, PathBuf::from("model.stl"));
                assert_eq!(interval_ms, 100);
                assert_eq!(max_renders, Some(1));
            }
            _ => panic!("expected watch subcommand"),
        }
    }

    #[test]
    fn test_infer_format_extensions() {
        assert!(matches!(
            infer_format(Path::new("a.stl"), None),
            ExportFormat::Binstl
        ));
        assert!(matches!(
            infer_format(Path::new("a.obj"), None),
            ExportFormat::Obj
        ));
        assert!(matches!(
            infer_format(Path::new("a.off"), None),
            ExportFormat::Off
        ));
        assert!(matches!(
            infer_format(Path::new("a.3mf"), None),
            ExportFormat::Threemf
        ));
        assert!(matches!(
            infer_format(Path::new("a.svg"), None),
            ExportFormat::Svg
        ));
        assert!(matches!(
            infer_format(Path::new("a.dxf"), None),
            ExportFormat::Dxf
        ));
        assert!(matches!(
            infer_format(Path::new("a.png"), None),
            ExportFormat::Png
        ));
        assert!(matches!(
            infer_format(Path::new("out.bin"), Some(ExportFormat::Dxf)),
            ExportFormat::Dxf
        ));
        assert!(matches!(
            infer_format(Path::new("out.bin"), Some(ExportFormat::Svg)),
            ExportFormat::Svg
        ));
    }

    #[test]
    fn test_cli_export_format_dxf_and_svg_flags() {
        let cli_dxf = Cli::try_parse_from([
            "openscad-rs",
            "--export-format",
            "dxf",
            "-o",
            "slice.dxf",
            "part.scad",
        ])
        .unwrap();
        assert!(matches!(cli_dxf.export_format, Some(ExportFormat::Dxf)));

        let cli_svg = Cli::try_parse_from([
            "openscad-rs",
            "--export-format",
            "svg",
            "-o",
            "slice.svg",
            "part.scad",
        ])
        .unwrap();
        assert!(matches!(cli_svg.export_format, Some(ExportFormat::Svg)));
    }

    #[test]
    fn test_cli_check_print_and_info_and_sheet_subcommands() {
        let cp = Cli::try_parse_from([
            "openscad-rs",
            "check-print",
            "bracket.scad",
            "--max-overhang-deg",
            "40",
            "--min-wall-mm",
            "1.2",
            "--json",
        ])
        .unwrap();
        match cp.command {
            Some(Command::CheckPrint {
                input,
                max_overhang_deg,
                min_wall_mm,
                json,
                ..
            }) => {
                assert_eq!(input, PathBuf::from("bracket.scad"));
                assert!((max_overhang_deg - 40.0).abs() < 1e-9);
                assert!((min_wall_mm - 1.2).abs() < 1e-9);
                assert!(json);
            }
            _ => panic!("expected check-print subcommand"),
        }

        let info = Cli::try_parse_from(["openscad-rs", "info", "assembly.scad", "--json"]).unwrap();
        match info.command {
            Some(Command::Info { input, json, .. }) => {
                assert_eq!(input, Some(PathBuf::from("assembly.scad")));
                assert!(json);
            }
            _ => panic!("expected info subcommand"),
        }

        let sheet_cli = Cli::try_parse_from([
            "openscad-rs",
            "preview",
            "part.scad",
            "-o",
            "sheet.png",
            "--sheet",
        ])
        .unwrap();
        match sheet_cli.command {
            Some(Command::Preview { sheet, .. }) => assert!(sheet),
            _ => panic!("expected preview --sheet"),
        }

        let plate_cli = Cli::try_parse_from([
            "openscad-rs",
            "plate",
            "kit.scad",
            "--bed",
            "220x220",
            "--spacing",
            "4",
            "-o",
            "plate.stl",
            "--bom-json",
        ])
        .unwrap();
        match plate_cli.command {
            Some(Command::Plate {
                input,
                bed,
                spacing,
                output,
                bom_json,
                ..
            }) => {
                assert_eq!(input, PathBuf::from("kit.scad"));
                assert_eq!(bed, "220x220");
                assert!((spacing - 4.0).abs() < 1e-9);
                assert_eq!(output, Some(PathBuf::from("plate.stl")));
                assert!(bom_json);
            }
            _ => panic!("expected plate subcommand"),
        }
    }

    #[test]
    fn test_cli_simplify_subcommand_scad_and_stl() {
        let cli = Cli::try_parse_from([
            "openscad-rs",
            "simplify",
            "torus.scad",
            "--target-ratio",
            "0.45",
            "-o",
            "torus_decimated.stl",
            "--json",
        ])
        .unwrap();
        match cli.command {
            Some(Command::Simplify {
                input,
                target_ratio,
                output,
                json,
                ..
            }) => {
                assert_eq!(input, PathBuf::from("torus.scad"));
                assert!((target_ratio - 0.45).abs() < 1e-9);
                assert_eq!(output, Some(PathBuf::from("torus_decimated.stl")));
                assert!(json);
            }
            _ => panic!("expected simplify subcommand"),
        }

        // End-to-end .scad -> simplified .stl -> simplified again from .stl
        let dir =
            std::env::temp_dir().join(format!("openscad_rs_simplify_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let scad_path = dir.join("sphere.scad");
        let stl1_path = dir.join("sphere_half.stl");
        let stl2_path = dir.join("sphere_quarter.stl");
        fs::write(&scad_path, "sphere(r = 12, $fn = 36);\n").unwrap();

        run_simplify(
            scad_path,
            0.5,
            None,
            None,
            0.25,
            false,
            false,
            Some(stl1_path.clone()),
            None,
            Vec::new(),
            false,
        )
        .unwrap();
        let m1 = analyze_mesh(&import_stl(&fs::read(&stl1_path).unwrap()).unwrap());
        assert!(m1.is_watertight && m1.is_manifold && m1.euler_characteristic == 2);

        run_simplify(
            stl1_path,
            0.6,
            None,
            None,
            0.25,
            false,
            false,
            Some(stl2_path.clone()),
            None,
            Vec::new(),
            true,
        )
        .unwrap();
        let m2 = analyze_mesh(&import_stl(&fs::read(&stl2_path).unwrap()).unwrap());
        assert!(m2.is_watertight && m2.is_manifold && m2.euler_characteristic == 2);
        assert!(m2.triangle_count < m1.triangle_count);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_watch_rerenders_on_include_dependency_change() {
        let dir =
            std::env::temp_dir().join(format!("openscad_rs_watch_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let lib_path = dir.join("dims.scad");
        let main_path = dir.join("main.scad");
        let out_path = dir.join("out.stl");

        fs::write(&lib_path, "W = 10;\n").unwrap();
        fs::write(&main_path, "include <dims.scad>\ncube([W, 10, 10]);\n").unwrap();

        let lib_clone = lib_path.clone();
        let handle = thread::spawn(move || {
            thread::sleep(Duration::from_millis(80));
            write_atomic(&lib_clone, b"W = 25;\n").unwrap();
        });

        run_watch(
            main_path,
            out_path.clone(),
            None,
            Vec::new(),
            25,
            "320,240".to_string(),
            None,
            "perspective".to_string(),
            "phong".to_string(),
            false,
            Some(2),
            false,
        )
        .unwrap();
        handle.join().unwrap();

        let stl = fs::read(&out_path).unwrap();
        let mesh = openscad_rs_core::import_stl(&stl).unwrap();
        let metrics = analyze_mesh(&mesh);
        assert!(
            (metrics.volume - 2500.0).abs() < 1e-2,
            "expected updated volume 2500 after include change, got {}",
            metrics.volume
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_cli_multi_material_3mf_export_and_roundtrip() {
        let dir = std::env::temp_dir().join(format!(
            "openscad_rs_multi3mf_cli_test_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let scad_path = dir.join("badge.scad");
        let out_3mf = dir.join("badge.3mf");
        fs::write(
            &scad_path,
            r##"
            color("#1D3557") cube([30, 20, 4]);
            color("#E63946") translate([4, 4, 4]) cube([10, 12, 2]);
            color("#F1FAEE") translate([16, 4, 4]) cube([10, 12, 2]);
            "##,
        )
        .unwrap();

        let cli = Cli::try_parse_from([
            "openscad-rs",
            "-o",
            out_3mf.to_str().unwrap(),
            scad_path.to_str().unwrap(),
        ])
        .unwrap();
        run(cli).unwrap();

        let raw = fs::read(&out_3mf).unwrap();
        let asm = openscad_rs_core::import_3mf_assembly(&raw).unwrap();
        assert_eq!(asm.objects.len(), 3);
        assert_eq!(asm.materials.len(), 3);
        assert!(asm.all_watertight());
        assert!((asm.total_volume_mm3 - (2400.0 + 240.0 + 240.0)).abs() < 1e-2);

        let _ = fs::remove_dir_all(&dir);
    }
}
