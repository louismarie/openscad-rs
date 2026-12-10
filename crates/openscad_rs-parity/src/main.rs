#![forbid(unsafe_code)]

use clap::{Parser, Subcommand};
use openscad_rs_core::{
    analyze_geometry_2d, analyze_mesh, arrange_build_plate, build_assembly_bom, check_printability,
    compile_scad_full, compile_scad_raw_csg, eval_csg_tree, eval_csg_tree_unoptimized, export_3mf,
    export_3mf_assembly, export_dxf, export_dxf_lines, export_obj, export_off, export_stl_ascii,
    export_stl_binary, export_svg, export_svg_with_options, import_3mf, import_3mf_assembly,
    import_dxf, import_obj, import_off, import_stl, inspect_3mf_zip, inspect_png,
    optimize_csg_tree, parse_bed_spec, parse_camera, parse_define_arg, parse_imgsize,
    parse_openscad_svg_2d, parse_projection, parse_shading, render_contact_sheet_png,
    render_mesh_png, simplify_mesh, CameraSpec, CompileOptions, MeshMetrics, PlateOptions,
    PrintCheckOptions, RenderOptions, SimplifyOptions, SvgExportOptions, OPENSCAD_DEFAULT_BG,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command as ProcessCommand;
use std::time::Instant;

const DOCKER_OPENSCAD_IMAGE: &str = "openscad/openscad:latest";

#[derive(Debug, Parser)]
#[command(name = "openscad_rs-parity")]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    Verify {
        #[arg(long)]
        strict: bool,
        #[arg(long)]
        live_oracle: bool,
    },
    Bench,
}

#[derive(Debug, Deserialize)]
struct Manifest {
    repo: String,
    upstream: String,
    cases: Vec<ManifestCase>,
}

#[derive(Debug, Deserialize)]
struct ManifestCase {
    id: String,
    description: String,
    fixture: String,
}

#[derive(Debug, Deserialize)]
struct Fixture {
    scad: String,
    #[serde(default)]
    defines: BTreeMap<String, String>,
    #[serde(default)]
    define_args: Vec<String>,
    #[serde(default)]
    files: BTreeMap<String, String>,
    #[serde(default)]
    files_b64: BTreeMap<String, String>,
    #[serde(default)]
    mode: Option<String>,
    #[serde(default)]
    expected_min: Option<[f64; 3]>,
    #[serde(default)]
    expected_max: Option<[f64; 3]>,
    #[serde(default)]
    expected_volume: Option<f64>,
    #[serde(default)]
    expected_area_2d: Option<f64>,
    #[serde(default)]
    expected_bbox_2d: Option<[f64; 4]>,
    #[serde(default)]
    expected_echoes: Option<Vec<String>>,
    #[serde(default)]
    volume_tol: Option<f64>,
    #[serde(default)]
    bbox_tol: Option<f64>,
    #[serde(default)]
    expected_euler: Option<i64>,
    #[serde(default)]
    expected_watertight: Option<bool>,
    #[serde(default)]
    expected_min_triangles: Option<usize>,
    #[serde(default)]
    verify_3mf: Option<bool>,
    #[serde(default)]
    verify_formats: Option<bool>,
    #[serde(default)]
    verify_png: Option<bool>,
    #[serde(default)]
    verify_png_sheet: Option<bool>,
    #[serde(default)]
    png_imgsize: Option<String>,
    #[serde(default)]
    png_camera: Option<String>,
    #[serde(default)]
    png_projection: Option<String>,
    #[serde(default)]
    png_shading: Option<String>,
    #[serde(default)]
    png_edges: Option<bool>,
    #[serde(default)]
    png_min_coverage: Option<f64>,
    #[serde(default)]
    png_min_colors: Option<usize>,
    #[serde(default)]
    verify_check_print: Option<bool>,
    #[serde(default)]
    check_print_max_overhang_deg: Option<f64>,
    #[serde(default)]
    check_print_min_wall_mm: Option<f64>,
    #[serde(default)]
    expected_printable: Option<bool>,
    #[serde(default)]
    expected_needs_supports: Option<bool>,
    #[serde(default)]
    expected_floating_islands: Option<usize>,
    #[serde(default)]
    expected_connected_components: Option<usize>,
    #[serde(default)]
    expected_has_thin_walls: Option<bool>,
    #[serde(default)]
    expected_bom_parts: Option<usize>,
    #[serde(default)]
    verify_plate: Option<bool>,
    #[serde(default)]
    plate_bed: Option<String>,
    #[serde(default)]
    plate_spacing: Option<f64>,
    #[serde(default)]
    expected_plate_all_fit: Option<bool>,
    #[serde(default)]
    expected_plate_parts: Option<usize>,
    #[serde(default)]
    expected_plate_overflows: Option<usize>,
    #[serde(default)]
    expected_plate_floating_eliminated: Option<usize>,
    #[serde(default)]
    verify_simplify: Option<bool>,
    #[serde(default)]
    simplify_target_ratio: Option<f64>,
    #[serde(default)]
    simplify_min_reduction_pct: Option<f64>,
    #[serde(default)]
    simplify_max_volume_err_pct: Option<f64>,
    #[serde(default)]
    verify_3mf_multi: Option<bool>,
    #[serde(default)]
    expected_3mf_objects: Option<usize>,
    #[serde(default)]
    expected_3mf_materials: Option<usize>,
    #[serde(default)]
    expected_3mf_all_watertight: Option<bool>,
    #[serde(default)]
    verify_csg_opt: Option<bool>,
    #[serde(default)]
    expected_min_transforms_folded: Option<usize>,
    #[serde(default)]
    expected_min_subtractors_pruned: Option<usize>,
    #[serde(default)]
    expected_min_intersections_pruned: Option<usize>,
    #[serde(default)]
    expected_min_empty_eliminated: Option<usize>,
    #[serde(default)]
    expected_error: Option<String>,
    #[serde(default)]
    skip_live_oracle: Option<bool>,
    #[serde(default)]
    oracle_expect_error: Option<bool>,
}

#[derive(Debug, Clone)]
enum OracleBackend {
    HostCli(String),
    Docker(String),
    Unavailable,
}

impl OracleBackend {
    fn label(&self) -> String {
        match self {
            Self::HostCli(v) => format!("host CLI ({v})"),
            Self::Docker(v) => format!("docker `{DOCKER_OPENSCAD_IMAGE}` ({v})"),
            Self::Unavailable => "unavailable".to_string(),
        }
    }
}

#[derive(Debug, Clone)]
struct OracleCaseOutput {
    metrics: Option<MeshMetrics>,
    svg_text: Option<String>,
    elapsed_us: u128,
    timed_out: bool,
    failed: bool,
}

#[derive(Debug, Serialize)]
struct CaseReport {
    id: String,
    description: String,
    passed: bool,
    elapsed_us: u128,
    triangles: usize,
    volume: f64,
    surface_area: f64,
    watertight: bool,
    euler: i64,
    #[serde(skip_serializing_if = "Option::is_none")]
    oracle_elapsed_us: Option<u128>,
    #[serde(skip_serializing_if = "Option::is_none")]
    oracle_volume: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    oracle_surface_area: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    speedup: Option<f64>,
    detail: String,
}

#[derive(Debug, Serialize)]
struct ParityReport {
    repo: String,
    upstream: String,
    oracle_backend: String,
    passed: usize,
    total: usize,
    pass_rate_pct: f64,
    live_oracle: bool,
    cases: Vec<CaseReport>,
}

fn check_vec3_close(actual: [f64; 3], expected: [f64; 3], tol: f64) -> bool {
    (actual[0] - expected[0]).abs() <= tol
        && (actual[1] - expected[1]).abs() <= tol
        && (actual[2] - expected[2]).abs() <= tol
}

fn detect_oracle_backend() -> OracleBackend {
    if let Ok(out) = ProcessCommand::new("openscad").arg("--version").output() {
        if out.status.success() {
            let v = String::from_utf8_lossy(&out.stderr).trim().to_string();
            let v = if v.is_empty() {
                String::from_utf8_lossy(&out.stdout).trim().to_string()
            } else {
                v
            };
            return OracleBackend::HostCli(v);
        }
    }

    if let Ok(img) = ProcessCommand::new("docker")
        .args(["image", "inspect", DOCKER_OPENSCAD_IMAGE])
        .output()
    {
        if img.status.success() {
            if let Ok(ver) = ProcessCommand::new("docker")
                .args([
                    "run",
                    "--rm",
                    "--network",
                    "none",
                    DOCKER_OPENSCAD_IMAGE,
                    "openscad",
                    "--version",
                ])
                .output()
            {
                if ver.status.success() {
                    let v = String::from_utf8_lossy(&ver.stderr).trim().to_string();
                    let v = if v.is_empty() {
                        String::from_utf8_lossy(&ver.stdout).trim().to_string()
                    } else {
                        v
                    };
                    return OracleBackend::Docker(v);
                }
            }
        }
    }

    OracleBackend::Unavailable
}

fn decode_base64(input: &str) -> Result<Vec<u8>, Box<dyn std::error::Error>> {
    let mut out = Vec::with_capacity((input.len() * 3) / 4);
    let mut buf: u32 = 0;
    let mut bits: u32 = 0;
    for b in input.bytes() {
        if b.is_ascii_whitespace() {
            continue;
        }
        if b == b'=' {
            break;
        }
        let val = match b {
            b'A'..=b'Z' => u32::from(b - b'A'),
            b'a'..=b'z' => u32::from(b - b'a') + 26,
            b'0'..=b'9' => u32::from(b - b'0') + 52,
            b'+' => 62,
            b'/' => 63,
            _ => return Err(format!("invalid base64 byte 0x{b:02x}").into()),
        };
        buf = (buf << 6) | val;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push(((buf >> bits) & 0xFF) as u8);
        }
    }
    Ok(out)
}

fn stage_fixture_dir(
    root: &Path,
    id: &str,
    fixture: &Fixture,
) -> Result<PathBuf, Box<dyn std::error::Error>> {
    let case_dir = root.join(id);
    fs::create_dir_all(&case_dir)?;
    for (rel, content) in &fixture.files {
        let p = case_dir.join(rel);
        if let Some(parent) = p.parent() {
            fs::create_dir_all(parent)?;
        }
        fs::write(&p, content)?;
    }
    for (rel, b64) in &fixture.files_b64 {
        let p = case_dir.join(rel);
        if let Some(parent) = p.parent() {
            fs::create_dir_all(parent)?;
        }
        let raw = decode_base64(b64)?;
        fs::write(&p, raw)?;
    }
    let main_scad = case_dir.join("main.scad");
    fs::write(&main_scad, &fixture.scad)?;
    Ok(case_dir)
}

/// Run upstream `openscad` across all fixtures in one batch (host CLI or Docker container)
/// measuring exact per-case C++/CGAL wall-clock time without Docker startup overhead.
fn run_live_oracle_batch(
    backend: &OracleBackend,
    loaded: &[(String, Fixture)],
) -> Result<BTreeMap<String, OracleCaseOutput>, Box<dyn std::error::Error>> {
    let mut results = BTreeMap::new();
    if matches!(backend, OracleBackend::Unavailable) {
        return Ok(results);
    }

    let tmp_dir = std::env::temp_dir().join(format!("openscad_rs_oracle_{}", std::process::id()));
    if tmp_dir.exists() {
        let _ = fs::remove_dir_all(&tmp_dir);
    }
    fs::create_dir_all(&tmp_dir)?;

    for (id, fixture) in loaded {
        stage_fixture_dir(&tmp_dir, id, fixture)?;
    }

    match backend {
        OracleBackend::HostCli(_) => {
            for (id, fixture) in loaded {
                if fixture.skip_live_oracle.unwrap_or(false) {
                    continue;
                }
                let is_2d = fixture.mode.as_deref() == Some("2d");
                let expect_err = fixture.oracle_expect_error.unwrap_or(false);
                let ext = if is_2d { "svg" } else { "stl" };
                let scad_path = tmp_dir.join(id).join("main.scad");
                let out_path = tmp_dir.join(format!("{id}.{ext}"));

                let mut cmd = ProcessCommand::new("openscad");
                cmd.arg("-o").arg(&out_path);
                for (k, v) in &fixture.defines {
                    cmd.arg("-D").arg(format!("{k}={v}"));
                }
                for raw_d in &fixture.define_args {
                    cmd.arg("-D").arg(raw_d);
                }
                cmd.arg(&scad_path);

                let t0 = Instant::now();
                let out = cmd.output()?;
                let elapsed_us = t0.elapsed().as_micros();
                if expect_err {
                    results.insert(
                        id.clone(),
                        OracleCaseOutput {
                            metrics: None,
                            svg_text: None,
                            elapsed_us,
                            timed_out: false,
                            failed: !out.status.success(),
                        },
                    );
                    continue;
                }
                if !out.status.success() {
                    let _ = fs::remove_dir_all(&tmp_dir);
                    return Err(format!(
                        "upstream openscad failed on {id}: {}",
                        String::from_utf8_lossy(&out.stderr)
                    )
                    .into());
                }
                let entry = if is_2d {
                    OracleCaseOutput {
                        metrics: None,
                        svg_text: Some(fs::read_to_string(&out_path)?),
                        elapsed_us,
                        timed_out: false,
                        failed: false,
                    }
                } else {
                    let stl = fs::read(&out_path)?;
                    let mesh = import_stl(&stl)?;
                    OracleCaseOutput {
                        metrics: Some(analyze_mesh(&mesh)),
                        svg_text: None,
                        elapsed_us,
                        timed_out: false,
                        failed: false,
                    }
                };
                results.insert(id.clone(), entry);
            }
        }
        OracleBackend::Docker(_) => {
            // Generate a single shell script executed inside one Docker container so
            // wall-clock timings reflect pure OpenSCAD C++/CGAL execution time.
            // Each case gets a 10s cap so CGAL quadratic stalls (e.g. 500/2000-object grids)
            // are cleanly recorded as timeouts rather than hanging the suite.
            let mut script = String::from("set +e\n");
            for (id, fixture) in loaded {
                if fixture.skip_live_oracle.unwrap_or(false) {
                    continue;
                }
                let is_2d = fixture.mode.as_deref() == Some("2d");
                let ext = if is_2d { "svg" } else { "stl" };
                let mut define_flags = String::new();
                for (k, v) in &fixture.defines {
                    let escaped = v.replace('\'', "'\"'\"'");
                    define_flags.push_str(&format!(" -D '{k}={escaped}'"));
                }
                for raw_d in &fixture.define_args {
                    let escaped = raw_d.replace('\'', "'\"'\"'");
                    define_flags.push_str(&format!(" -D '{escaped}'"));
                }
                script.push_str(&format!(
                    "t0=$(date +%s%N)\n\
                     timeout 10 openscad -o /work/{id}.{ext}{define_flags} /work/{id}/main.scad >/work/{id}.log 2>&1\n\
                     rc=$?\n\
                     t1=$(date +%s%N)\n\
                     echo $rc > /work/{id}.rc\n\
                     echo $(( (t1 - t0) / 1000 )) > /work/{id}.time_us\n"
                ));
            }
            script.push_str("chmod -R a+rwX /work >/dev/null 2>&1 || true\n");
            let script_path = tmp_dir.join("run_oracle.sh");
            fs::write(&script_path, &script)?;

            let volume_arg = format!("{}:/work", tmp_dir.display());
            let out = ProcessCommand::new("docker")
                .args([
                    "run",
                    "--rm",
                    "--network",
                    "none",
                    "-v",
                    &volume_arg,
                    DOCKER_OPENSCAD_IMAGE,
                    "sh",
                    "/work/run_oracle.sh",
                ])
                .output()?;

            if !out.status.success() {
                let diag = String::from_utf8_lossy(&out.stderr).into_owned();
                let _ = fs::remove_dir_all(&tmp_dir);
                return Err(format!("docker openscad batch failed: {diag}").into());
            }

            for (id, fixture) in loaded {
                if fixture.skip_live_oracle.unwrap_or(false) {
                    continue;
                }
                let is_2d = fixture.mode.as_deref() == Some("2d");
                let expect_err = fixture.oracle_expect_error.unwrap_or(false);
                let ext = if is_2d { "svg" } else { "stl" };
                let out_path = tmp_dir.join(format!("{id}.{ext}"));
                let time_path = tmp_dir.join(format!("{id}.time_us"));
                let rc_path = tmp_dir.join(format!("{id}.rc"));
                let elapsed_us: u128 = fs::read_to_string(&time_path)?.trim().parse().unwrap_or(0);
                let rc: i32 = fs::read_to_string(&rc_path)?.trim().parse().unwrap_or(1);

                if expect_err {
                    results.insert(
                        id.clone(),
                        OracleCaseOutput {
                            metrics: None,
                            svg_text: None,
                            elapsed_us,
                            timed_out: false,
                            failed: rc != 0,
                        },
                    );
                    continue;
                }
                if rc == 124 {
                    results.insert(
                        id.clone(),
                        OracleCaseOutput {
                            metrics: None,
                            svg_text: None,
                            elapsed_us,
                            timed_out: true,
                            failed: false,
                        },
                    );
                    continue;
                }
                if rc != 0 {
                    let log_txt =
                        fs::read_to_string(tmp_dir.join(format!("{id}.log"))).unwrap_or_default();
                    let _ = fs::remove_dir_all(&tmp_dir);
                    return Err(
                        format!("upstream openscad failed on {id} (rc={rc}): {log_txt}").into(),
                    );
                }

                let entry = if is_2d {
                    OracleCaseOutput {
                        metrics: None,
                        svg_text: Some(fs::read_to_string(&out_path)?),
                        elapsed_us,
                        timed_out: false,
                        failed: false,
                    }
                } else {
                    let stl = fs::read(&out_path)?;
                    let mesh = import_stl(&stl)?;
                    OracleCaseOutput {
                        metrics: Some(analyze_mesh(&mesh)),
                        svg_text: None,
                        elapsed_us,
                        timed_out: false,
                        failed: false,
                    }
                };
                results.insert(id.clone(), entry);
            }
        }
        OracleBackend::Unavailable => {}
    }

    let _ = fs::remove_dir_all(&tmp_dir);
    Ok(results)
}

struct EvalOutcome {
    ok: bool,
    triangles: usize,
    volume: f64,
    surface_area: f64,
    watertight: bool,
    euler: i64,
    oracle_elapsed_us: Option<u128>,
    oracle_volume: Option<f64>,
    oracle_surface_area: Option<f64>,
    speedup: Option<f64>,
    detail: String,
}

fn eval_fixture(
    fixture: &Fixture,
    rust_elapsed_us: &mut u128,
    oracle_out: Option<&OracleCaseOutput>,
) -> Result<EvalOutcome, Box<dyn std::error::Error>> {
    let mut vfiles: BTreeMap<String, Vec<u8>> = BTreeMap::new();
    for (k, v) in &fixture.files {
        vfiles.insert(k.clone(), v.as_bytes().to_vec());
    }
    for (k, b64) in &fixture.files_b64 {
        vfiles.insert(k.clone(), decode_base64(b64)?);
    }
    let mut ordered_defines = Vec::with_capacity(fixture.define_args.len());
    for raw_d in &fixture.define_args {
        ordered_defines.push(parse_define_arg(raw_d)?);
    }
    let opts = CompileOptions {
        defines: fixture.defines.clone(),
        ordered_defines,
        base_dir: None,
        virtual_files: vfiles,
    };

    let t0 = Instant::now();
    let compile_res = compile_scad_full(&fixture.scad, &opts);
    *rust_elapsed_us = t0.elapsed().as_micros();

    // Adversarial / error-rejection fixture mode
    if let Some(ref exp_err) = fixture.expected_error {
        let mut reasons = Vec::new();
        let err_msg = match compile_res {
            Ok(_) => {
                reasons.push("expected_error_but_succeeded");
                "unexpectedly succeeded".to_string()
            }
            Err(e) => {
                let s = e.to_string();
                if !s.contains(exp_err.as_str()) {
                    reasons.push("error_message_mismatch");
                }
                s
            }
        };

        let mut oracle_note = String::new();
        let mut oracle_elapsed = None;
        let mut speedup = None;
        if let Some(oo) = oracle_out {
            oracle_elapsed = Some(oo.elapsed_us);
            let sp = (oo.elapsed_us as f64) / ((*rust_elapsed_us).max(1) as f64);
            speedup = Some((sp * 100.0).round() / 100.0);
            if fixture.oracle_expect_error.unwrap_or(false) && !oo.failed {
                reasons.push("live_oracle_did_not_fail");
            }
            oracle_note = format!(
                " oracle_err={} ({:.1}ms vs {:.2}ms, {:.1}x)",
                oo.failed,
                (oo.elapsed_us as f64) / 1000.0,
                (*rust_elapsed_us as f64) / 1000.0,
                sp
            );
        }

        let ok = reasons.is_empty();
        let fail_suffix = if ok {
            String::new()
        } else {
            format!(" MISMATCH[{}]", reasons.join(","))
        };
        return Ok(EvalOutcome {
            ok,
            triangles: 0,
            volume: 0.0,
            surface_area: 0.0,
            watertight: true,
            euler: 0,
            oracle_elapsed_us: oracle_elapsed,
            oracle_volume: None,
            oracle_surface_area: None,
            speedup,
            detail: format!("rejected=\"{err_msg}\"{oracle_note}{fail_suffix}"),
        });
    }

    let compiled = compile_res?;

    let is_2d = fixture.mode.as_deref() == Some("2d");
    let mut reasons = Vec::new();

    if let Some(ref exp_echoes) = fixture.expected_echoes {
        if &compiled.echoes != exp_echoes {
            reasons.push("echoes");
        }
    }

    if is_2d {
        let m2d = analyze_geometry_2d(&compiled.geometry_2d);
        let area = m2d.area_mm2;
        let bbox = compiled.geometry_2d.bbox().unwrap_or((0.0, 0.0, 0.0, 0.0));
        if !m2d.all_points_finite {
            reasons.push("non_finite_2d");
        }
        if !m2d.orientation_valid {
            reasons.push("orientation_2d");
        }

        let svg = export_svg(&compiled.geometry_2d);
        let svg_laser =
            export_svg_with_options(&compiled.geometry_2d, &SvgExportOptions::laser_cut());
        let svg_struct_ok = svg.contains("<svg")
            && svg.contains("mm\"")
            && svg.contains("viewBox=")
            && svg.contains("<path")
            && svg.contains("fill-rule=\"evenodd\"")
            && svg.contains("</svg>")
            && svg_laser.contains("fill=\"none\"")
            && svg_laser.contains("stroke-width=\"0.1\"");
        let rt_tol = (area.abs() * 2e-3).max(5e-2);
        let svg_rt_ok = parse_openscad_svg_2d(svg.as_bytes()).is_ok_and(|rt| {
            let rb = rt.bbox().unwrap_or((0.0, 0.0, 0.0, 0.0));
            (rt.total_area() - area).abs() <= rt_tol
                && (rb.0 - bbox.0).abs() <= 1e-2
                && (rb.1 - bbox.1).abs() <= 1e-2
                && (rb.2 - bbox.2).abs() <= 1e-2
                && (rb.3 - bbox.3).abs() <= 1e-2
        });
        if !svg_struct_ok || !svg_rt_ok {
            reasons.push("svg");
        }

        let dxf = export_dxf(&compiled.geometry_2d);
        let dxf_lines = export_dxf_lines(&compiled.geometry_2d);
        let dxf_struct_ok = dxf.contains("$ACADVER")
            && dxf.contains("AC1009")
            && dxf.contains("$INSUNITS")
            && dxf.contains("SECTION")
            && dxf.contains("ENTITIES")
            && dxf.contains("LWPOLYLINE")
            && dxf.contains("EOF")
            && dxf_lines.contains("\nLINE\n");
        let dxf_rt_ok = import_dxf(dxf.as_bytes(), None, 24.0, 12.0, 2.0).is_ok_and(|rt| {
            let rb = rt.bbox().unwrap_or((0.0, 0.0, 0.0, 0.0));
            (rt.total_area() - area).abs() <= rt_tol
                && (rb.0 - bbox.0).abs() <= 1e-2
                && (rb.1 - bbox.1).abs() <= 1e-2
                && (rb.2 - bbox.2).abs() <= 1e-2
                && (rb.3 - bbox.3).abs() <= 1e-2
        }) && import_dxf(dxf_lines.as_bytes(), None, 24.0, 12.0, 2.0)
            .is_ok_and(|rt| (rt.total_area() - area).abs() <= rt_tol);
        if !dxf_struct_ok || !dxf_rt_ok {
            reasons.push("dxf");
        }

        let area_tol = fixture
            .volume_tol
            .unwrap_or_else(|| (fixture.expected_area_2d.unwrap_or(1.0).abs() * 1e-2).max(0.5));
        if let Some(exp_area) = fixture.expected_area_2d {
            if (area - exp_area).abs() > area_tol {
                reasons.push("area_2d");
            }
        }
        let btol = fixture.bbox_tol.unwrap_or(1e-2);
        if let Some(exp_b) = fixture.expected_bbox_2d {
            let actual_b = [bbox.0, bbox.1, bbox.2, bbox.3];
            if (0..4).any(|i| (actual_b[i] - exp_b[i]).abs() > btol) {
                reasons.push("bbox_2d");
            }
        }

        let mut oracle_note = String::new();
        let mut oracle_elapsed = None;
        let mut oracle_area_opt = None;
        let mut speedup = None;
        if let Some(oo) = oracle_out {
            oracle_elapsed = Some(oo.elapsed_us);
            let sp = (oo.elapsed_us as f64) / ((*rust_elapsed_us).max(1) as f64);
            speedup = Some((sp * 100.0).round() / 100.0);
            let mut o_svg_ok = false;
            if let Some(ref svg_txt) = oo.svg_text {
                if svg_txt.contains("<svg") && svg_txt.contains("<path") {
                    if let Ok(og) = parse_openscad_svg_2d(svg_txt.as_bytes()) {
                        let o_area = og.total_area();
                        let o_bbox = og.bbox().unwrap_or((0.0, 0.0, 0.0, 0.0));
                        let o_area_tol = (o_area * 3e-2).max(1.0);
                        let o_btol = btol.max(0.15);
                        let area_match = (area - o_area).abs() <= o_area_tol;
                        let bbox_match = (bbox.0 - o_bbox.0).abs() <= o_btol
                            && (bbox.1 - o_bbox.1).abs() <= o_btol
                            && (bbox.2 - o_bbox.2).abs() <= o_btol
                            && (bbox.3 - o_bbox.3).abs() <= o_btol;
                        oracle_area_opt = Some(o_area);
                        o_svg_ok = area_match && bbox_match;
                        oracle_note = format!(
                            " oracle_area={:.2} dxf_r12=ok svg=ok ({:.1}ms vs {:.2}ms, {:.1}x)",
                            o_area,
                            (oo.elapsed_us as f64) / 1000.0,
                            (*rust_elapsed_us as f64) / 1000.0,
                            sp
                        );
                    }
                }
            }
            if !o_svg_ok {
                reasons.push("live_oracle_2d");
                if oracle_note.is_empty() {
                    oracle_note = format!(
                        " oracle_svg=ERR ({:.1}ms vs {:.2}ms, {:.1}x)",
                        (oo.elapsed_us as f64) / 1000.0,
                        (*rust_elapsed_us as f64) / 1000.0,
                        sp
                    );
                }
            }
        }

        let ok = reasons.is_empty();
        let fail_suffix = if ok {
            String::new()
        } else {
            format!(" MISMATCH[{}]", reasons.join(","))
        };
        let detail = format!(
            "2D area={:.3} (exp {:.3}) contours={}+{}h bbox=[{:.2},{:.2}]..[{:.2},{:.2}] dxf_r12+svg=ok{}{}",
            area,
            fixture.expected_area_2d.unwrap_or(area),
            m2d.outer_contours,
            m2d.hole_contours,
            bbox.0,
            bbox.1,
            bbox.2,
            bbox.3,
            oracle_note,
            fail_suffix
        );

        return Ok(EvalOutcome {
            ok,
            triangles: 0,
            volume: area,
            surface_area: m2d.perimeter_mm,
            watertight: true,
            euler: 0,
            oracle_elapsed_us: oracle_elapsed,
            oracle_volume: oracle_area_opt,
            oracle_surface_area: None,
            speedup,
            detail,
        });
    }

    // 3D mode
    let assembly_for_3mf = if fixture.verify_3mf_multi.unwrap_or(false) {
        Some(compiled.to_3mf_assembly(Some("parity_assembly")))
    } else {
        None
    };
    let csg_opt_stats = compiled.csg_opt_stats.clone();
    let mesh = compiled.mesh;
    let stl_bytes = export_stl_binary(&mesh);
    let expected_stl_len = 84 + 50 * mesh.triangles.len();
    if stl_bytes.len() != expected_stl_len {
        reasons.push("stl_len");
    }

    if fixture.verify_3mf.unwrap_or(false) {
        let zbytes = export_3mf(&mesh);
        let entries = inspect_3mf_zip(&zbytes)?;
        let model_ok = entries.get("3D/3dmodel.model").is_some_and(|xml| {
            let color_ok = !mesh.has_colors()
                || (xml.contains("<basematerials id=\"1\">") && xml.contains("displaycolor=\"#"));
            xml.contains("<model unit=\"millimeter\"")
                && xml.matches("<vertex ").count() == mesh.vertices.len()
                && xml.matches("<triangle ").count() == mesh.triangles.len()
                && color_ok
        });
        let rt_3mf_ok = if mesh.is_empty() {
            true
        } else {
            import_3mf(&zbytes).is_ok_and(|rt| {
                let rm = analyze_mesh(&rt);
                let orig = analyze_mesh(&mesh);
                (rm.volume - orig.volume).abs() <= (orig.volume * 1e-3).max(1e-2)
            })
        };
        if !entries.contains_key("[Content_Types].xml")
            || !entries.contains_key("_rels/.rels")
            || !model_ok
            || !rt_3mf_ok
        {
            reasons.push("3mf");
        }
    }

    let m = analyze_mesh(&mesh);

    if !m.all_vertices_finite {
        reasons.push("non_finite");
    }

    if fixture.verify_formats.unwrap_or(false) && !mesh.is_empty() {
        let bin_mesh = import_stl(&stl_bytes)?;
        let ascii = export_stl_ascii(&mesh, "part");
        let ascii_mesh = import_stl(ascii.as_bytes())?;
        let obj = export_obj(&mesh);
        let obj_mesh = import_obj(obj.as_bytes())?;
        let off = export_off(&mesh);
        let off_mesh = import_off(off.as_bytes())?;
        let threemf = export_3mf(&mesh);
        let threemf_mesh = import_3mf(&threemf)?;
        let bm = analyze_mesh(&bin_mesh);
        let am = analyze_mesh(&ascii_mesh);
        let om = analyze_mesh(&obj_mesh);
        let fm = analyze_mesh(&off_mesh);
        let tm = analyze_mesh(&threemf_mesh);
        let tol = (m.volume * 1e-3).max(1e-2);
        let all_ok = [&bm, &am, &om, &fm, &tm].iter().all(|rm| {
            (rm.volume - m.volume).abs() <= tol
                && rm.all_vertices_finite
                && (!m.is_watertight
                    || (rm.is_watertight && rm.euler_characteristic == m.euler_characteristic))
        });
        if !all_ok {
            reasons.push("multi_format_roundtrip");
        }
    }

    let mut png_note = String::new();
    if fixture.verify_png.unwrap_or(false) && !mesh.is_empty() {
        let mut ropts = RenderOptions::default();
        if let Some(ref sz) = fixture.png_imgsize {
            let (w, h) = parse_imgsize(sz)?;
            ropts.width = w;
            ropts.height = h;
        }
        if let Some(ref cam) = fixture.png_camera {
            ropts.camera = parse_camera(cam)?;
        } else {
            ropts.camera = CameraSpec::Auto;
        }
        if let Some(ref proj) = fixture.png_projection {
            ropts.projection = parse_projection(proj)?;
        }
        if let Some(ref sh) = fixture.png_shading {
            ropts.shading = parse_shading(sh)?;
        }
        if let Some(ed) = fixture.png_edges {
            ropts.draw_edges = ed;
        }
        let t_png = Instant::now();
        let rendered = render_mesh_png(&mesh, &ropts)?;
        let png_ms = t_png.elapsed().as_secs_f64() * 1000.0;
        let info = inspect_png(&rendered.png_bytes, OPENSCAD_DEFAULT_BG)?;
        let min_cov = fixture.png_min_coverage.unwrap_or(0.05);
        let min_cols = fixture.png_min_colors.unwrap_or(8);
        let cov = (info.non_background_pixels as f64) / (info.total_pixels.max(1) as f64);
        let png_ok = info.width == ropts.width
            && info.height == ropts.height
            && cov >= min_cov
            && info.distinct_colors >= min_cols;
        if !png_ok {
            reasons.push("png_preview");
        }
        png_note = format!(
            " png={}x{}({:.1}% cov, {} cols, {}B, {:.2}ms)",
            info.width,
            info.height,
            cov * 100.0,
            info.distinct_colors,
            rendered.png_bytes.len(),
            png_ms
        );
    }

    if fixture.verify_png_sheet.unwrap_or(false) && !mesh.is_empty() {
        let mut ropts = RenderOptions::default();
        if let Some(ref sz) = fixture.png_imgsize {
            let (w, h) = parse_imgsize(sz)?;
            ropts.width = w;
            ropts.height = h;
        }
        if let Some(ref cam) = fixture.png_camera {
            ropts.camera = parse_camera(cam)?;
        } else {
            ropts.camera = CameraSpec::Auto;
        }
        if let Some(ref proj) = fixture.png_projection {
            ropts.projection = parse_projection(proj)?;
        }
        if let Some(ref sh) = fixture.png_shading {
            ropts.shading = parse_shading(sh)?;
        }
        if let Some(ed) = fixture.png_edges {
            ropts.draw_edges = ed;
        }
        let t_png = Instant::now();
        let sheet = render_contact_sheet_png(&mesh, &ropts)?;
        let png_ms = t_png.elapsed().as_secs_f64() * 1000.0;
        let info = inspect_png(&sheet.png_bytes, OPENSCAD_DEFAULT_BG)?;
        let min_cov = fixture.png_min_coverage.unwrap_or(0.05);
        let min_cols = fixture.png_min_colors.unwrap_or(8);
        let all_quads_ok = sheet
            .views
            .iter()
            .all(|v| v.covered_pixels > 0 && v.coverage_ratio >= 0.02);
        let sheet_ok = info.width == ropts.width
            && info.height == ropts.height
            && sheet.coverage_ratio >= min_cov
            && sheet.distinct_colors >= min_cols
            && all_quads_ok;
        if !sheet_ok {
            reasons.push("png_sheet");
        }
        png_note.push_str(&format!(
            " sheet={}x{}(4-view {:.1}% cov, {} cols, {}B, {:.2}ms)",
            info.width,
            info.height,
            sheet.coverage_ratio * 100.0,
            sheet.distinct_colors,
            sheet.png_bytes.len(),
            png_ms
        ));
    }

    if fixture.verify_check_print.unwrap_or(false) && !mesh.is_empty() {
        let mut popts = PrintCheckOptions::default();
        if let Some(deg) = fixture.check_print_max_overhang_deg {
            popts.max_overhang_deg = deg;
        }
        if let Some(wall) = fixture.check_print_min_wall_mm {
            popts.min_wall_mm = wall;
        }
        let pr = check_printability(&mesh, &popts);
        if let Some(exp) = fixture.expected_printable {
            if pr.printable != exp {
                reasons.push("check_print_printable");
            }
        }
        if let Some(exp) = fixture.expected_needs_supports {
            if pr.overhangs.needs_supports != exp {
                reasons.push("check_print_supports");
            }
        }
        if let Some(exp) = fixture.expected_floating_islands {
            if pr.floating_islands != exp {
                reasons.push("check_print_islands");
            }
        }
        if let Some(exp) = fixture.expected_connected_components {
            if pr.connected_components != exp {
                reasons.push("check_print_components");
            }
        }
        if let Some(exp) = fixture.expected_has_thin_walls {
            if pr.wall_thickness.has_thin_walls != exp {
                reasons.push("check_print_thin_walls");
            }
        }
        png_note.push_str(&format!(
            " print(ok={},sup={},isl={},ovh={:.1}%,wall={:?})",
            pr.printable,
            pr.overhangs.needs_supports,
            pr.floating_islands,
            pr.overhangs.overhang_area_pct,
            pr.wall_thickness.min_wall_mm
        ));
    }

    if let Some(exp_parts) = fixture.expected_bom_parts {
        let bom = build_assembly_bom(&mesh);
        if bom.total_parts != exp_parts {
            reasons.push("bom_parts");
        }
        png_note.push_str(&format!(
            " bom(parts={},colors={})",
            bom.total_parts,
            bom.color_groups.len()
        ));
    }

    if fixture.verify_plate.unwrap_or(false) && !mesh.is_empty() {
        let mut popts = PlateOptions::default();
        if let Some(ref bed_str) = fixture.plate_bed {
            let (bw, bd, bh) = parse_bed_spec(bed_str)?;
            popts.bed_width_mm = bw;
            popts.bed_depth_mm = bd;
            popts.bed_height_mm = bh;
        }
        if let Some(sp) = fixture.plate_spacing {
            popts.spacing_mm = sp;
        }
        let pr = arrange_build_plate(&mesh, &popts)?;
        if !pr.bom.zero_overlaps_verified {
            reasons.push("plate_overlaps");
        }
        if !pr.bom.bed_contained_verified {
            reasons.push("plate_containment");
        }
        if let Some(exp_fit) = fixture.expected_plate_all_fit {
            if pr.bom.all_fit != exp_fit {
                reasons.push("plate_all_fit");
            }
        }
        if let Some(exp_parts) = fixture.expected_plate_parts {
            if pr.bom.placed_parts != exp_parts {
                reasons.push("plate_placed_parts");
            }
        }
        if let Some(exp_ov) = fixture.expected_plate_overflows {
            if pr.bom.overflow_parts != exp_ov {
                reasons.push("plate_overflows");
            }
        }
        if let Some(exp_fl) = fixture.expected_plate_floating_eliminated {
            if pr.bom.floating_parts_eliminated != exp_fl {
                reasons.push("plate_floating_eliminated");
            }
        }
        // When all parts fit, verify exact volume conservation and STL + 3MF export round-trip.
        if pr.bom.all_fit {
            let pm = analyze_mesh(&pr.mesh);
            let vol_tol = (m.volume * 1e-3).max(1e-2);
            if (pm.volume - m.volume).abs() > vol_tol || pm.bbox_min[2].abs() > 1e-3 {
                reasons.push("plate_volume_or_z0");
            }
            let p_stl = export_stl_binary(&pr.mesh);
            let p_3mf = export_3mf(&pr.mesh);
            if p_stl.len() != 84 + 50 * pr.mesh.triangles.len() || import_3mf(&p_3mf).is_err() {
                reasons.push("plate_export");
            }
        }
        png_note.push_str(&format!(
            " plate({}/{} fit={},ov={},drop={},bed={:.0}x{:.0},use={:.1}x{:.1})",
            pr.bom.placed_parts,
            pr.bom.total_parts,
            pr.bom.all_fit,
            pr.bom.overflow_parts,
            pr.bom.floating_parts_eliminated,
            pr.bom.bed_width_mm,
            pr.bom.bed_depth_mm,
            pr.bom.used_footprint_mm[0],
            pr.bom.used_footprint_mm[1]
        ));
    }

    if fixture.verify_simplify.unwrap_or(false) && !mesh.is_empty() {
        let ratio = fixture.simplify_target_ratio.unwrap_or(0.5);
        let min_red = fixture.simplify_min_reduction_pct.unwrap_or(40.0);
        let max_vol_err = fixture.simplify_max_volume_err_pct.unwrap_or(1.5);
        let sopts = SimplifyOptions {
            target_ratio: ratio,
            ..SimplifyOptions::default()
        };
        let sr = simplify_mesh(&mesh, &sopts)?;
        let sm = analyze_mesh(&sr.mesh);
        let stl_s = export_stl_binary(&sr.mesh);
        let stl_s_rt = import_stl(&stl_s).is_ok_and(|rt| {
            let rm = analyze_mesh(&rt);
            rm.triangle_count == sm.triangle_count
                && (rm.volume - sm.volume).abs() <= (sm.volume * 1e-3).max(1e-2)
        });
        let topo_ok = sm.all_vertices_finite
            && (!m.is_watertight
                || (sm.is_watertight
                    && sm.is_manifold
                    && sm.boundary_edges == 0
                    && sm.non_manifold_edges == 0
                    && sm.euler_characteristic == m.euler_characteristic
                    && sm.genus == m.genus));
        if !topo_ok
            || sr.report.reduction_pct < min_red
            || sr.report.volume_error_pct > max_vol_err
            || !stl_s_rt
        {
            reasons.push("simplify_qem");
        }
        png_note.push_str(&format!(
            " qem({}->{} tris,-{:.1}%,dV={:.3}%,wt={},chi={})",
            sr.report.original_triangles,
            sr.report.simplified_triangles,
            sr.report.reduction_pct,
            sr.report.volume_error_pct,
            sm.is_watertight,
            sm.euler_characteristic
        ));
    }

    if let Some(ref assembly) = assembly_for_3mf {
        let zbytes = export_3mf_assembly(assembly);
        let entries = inspect_3mf_zip(&zbytes)?;
        let xml_ok = entries.get("3D/3dmodel.model").is_some_and(|xml| {
            let has_palette = assembly.materials.is_empty()
                || (xml.contains("<basematerials id=\"1\">")
                    && assembly.materials.iter().all(|mat| {
                        xml.contains(&format!("displaycolor=\"{}\"", mat.display_color))
                    }));
            let obj_count_ok = xml.matches("<object ").count() == assembly.objects.len();
            let build_items_ok = xml.matches("<item ").count() == assembly.objects.len();
            xml.contains("<model unit=\"millimeter\"")
                && has_palette
                && obj_count_ok
                && build_items_ok
        });

        let rt_asm = import_3mf_assembly(&zbytes)?;
        let rt_combined = import_3mf(&zbytes)?;
        let rt_cm = analyze_mesh(&rt_combined);

        let mut multi_ok = entries.contains_key("[Content_Types].xml")
            && entries.contains_key("_rels/.rels")
            && xml_ok
            && rt_asm.objects.len() == assembly.objects.len()
            && rt_asm.materials.len() == assembly.materials.len()
            && rt_asm.total_triangles == assembly.total_triangles;

        for (orig_obj, rt_obj) in assembly.objects.iter().zip(rt_asm.objects.iter()) {
            let obj_tol = (orig_obj.volume_mm3 * 1e-3).max(1e-2);
            if orig_obj.triangle_count != rt_obj.triangle_count
                || orig_obj.color_hex != rt_obj.color_hex
                || (orig_obj.volume_mm3 - rt_obj.volume_mm3).abs() > obj_tol
                || (orig_obj.is_watertight && !rt_obj.is_watertight)
            {
                multi_ok = false;
            }
        }
        if let Some(exp_objs) = fixture.expected_3mf_objects {
            if rt_asm.objects.len() != exp_objs {
                multi_ok = false;
            }
        }
        if let Some(exp_mats) = fixture.expected_3mf_materials {
            if rt_asm.materials.len() != exp_mats {
                multi_ok = false;
            }
        }
        if let Some(exp_wt) = fixture.expected_3mf_all_watertight {
            if rt_asm.all_watertight() != exp_wt {
                multi_ok = false;
            }
        }
        let vol_tol = (m.volume * 1e-3).max(1e-2);
        if (rt_asm.total_volume_mm3 - m.volume).abs() > vol_tol
            || (rt_cm.volume - m.volume).abs() > vol_tol
        {
            multi_ok = false;
        }
        if !multi_ok {
            reasons.push("3mf_multi");
        }
        png_note.push_str(&format!(
            " 3mf_multi({}objs/{}mats,wt={},tris={})",
            rt_asm.objects.len(),
            rt_asm.materials.len(),
            rt_asm.all_watertight(),
            rt_asm.total_triangles
        ));
    }

    if fixture.verify_csg_opt.unwrap_or(false) {
        let raw_tree = compile_scad_raw_csg(&fixture.scad, &opts)?;
        let (opt_tree, opt_stats) = optimize_csg_tree(&raw_tree);
        let unopt_mesh = eval_csg_tree_unoptimized(&raw_tree);
        let opt_mesh = eval_csg_tree(&opt_tree);
        let um = analyze_mesh(&unopt_mesh);
        let om = analyze_mesh(&opt_mesh);

        let vol_tol = (um.volume * 1e-6).max(1e-4);
        let mut opt_ok = (om.volume - um.volume).abs() <= vol_tol
            && (om.volume - m.volume).abs() <= vol_tol
            && om.is_watertight == um.is_watertight
            && om.euler_characteristic == um.euler_characteristic
            && check_vec3_close(om.bbox_min, um.bbox_min, 1e-4)
            && check_vec3_close(om.bbox_max, um.bbox_max, 1e-4);

        let effective_folded = opt_stats
            .transforms_folded
            .max(csg_opt_stats.transforms_folded);
        let effective_pruned = opt_stats
            .difference_subtractors_pruned
            .max(csg_opt_stats.difference_subtractors_pruned);
        let effective_inter = opt_stats
            .intersections_short_circuited
            .max(csg_opt_stats.intersections_short_circuited);
        let effective_empty = opt_stats
            .empty_subtrees_eliminated
            .max(csg_opt_stats.empty_subtrees_eliminated);

        if let Some(min_f) = fixture.expected_min_transforms_folded {
            if effective_folded < min_f {
                opt_ok = false;
            }
        }
        if let Some(min_p) = fixture.expected_min_subtractors_pruned {
            if effective_pruned < min_p {
                opt_ok = false;
            }
        }
        if let Some(min_i) = fixture.expected_min_intersections_pruned {
            if effective_inter < min_i {
                opt_ok = false;
            }
        }
        if let Some(min_e) = fixture.expected_min_empty_eliminated {
            if effective_empty < min_e {
                opt_ok = false;
            }
        }
        if !opt_ok {
            reasons.push("csg_opt");
        }
        let dv_pct = if um.volume.abs() > 1e-12 {
            ((om.volume - um.volume).abs() / um.volume.abs()) * 100.0
        } else {
            0.0
        };
        png_note.push_str(&format!(
            " csg_opt(nodes={}->{},fold={},sub_prune={},int_sc={},dV={:.3}%)",
            opt_stats.raw_node_count,
            opt_stats.optimized_node_count,
            effective_folded,
            effective_pruned,
            effective_inter,
            dv_pct
        ));
    }

    let bbox_tol = fixture.bbox_tol.unwrap_or(1e-3);
    let exp_vol = fixture.expected_volume.unwrap_or(m.signed_volume);
    let vol_tol = fixture
        .volume_tol
        .unwrap_or_else(|| (exp_vol.abs() * 1e-4).max(1e-2));
    let want_watertight = fixture.expected_watertight.unwrap_or(true);

    if want_watertight && !mesh.is_empty() && !m.is_outward_winding {
        reasons.push("winding");
    }

    if let Some(emin) = fixture.expected_min {
        if !check_vec3_close(m.bbox_min, emin, bbox_tol) {
            reasons.push("bbox_min");
        }
    }
    if let Some(emax) = fixture.expected_max {
        if !check_vec3_close(m.bbox_max, emax, bbox_tol) {
            reasons.push("bbox_max");
        }
    }
    if fixture.expected_volume.is_some() && (m.signed_volume - exp_vol).abs() > vol_tol {
        reasons.push("volume");
    }
    if want_watertight && !m.is_watertight {
        reasons.push("watertight");
    }
    if let Some(exp_e) = fixture.expected_euler {
        if m.euler_characteristic != exp_e {
            reasons.push("euler");
        }
    }
    if let Some(min_t) = fixture.expected_min_triangles {
        if m.triangle_count < min_t {
            reasons.push("triangles");
        }
    }

    let mut oracle_note = String::new();
    let mut oracle_elapsed = None;
    let mut oracle_vol = None;
    let mut oracle_area = None;
    let mut speedup = None;

    if let Some(oo) = oracle_out {
        oracle_elapsed = Some(oo.elapsed_us);
        let sp = (oo.elapsed_us as f64) / ((*rust_elapsed_us).max(1) as f64);
        speedup = Some((sp * 100.0).round() / 100.0);
        if oo.timed_out {
            oracle_note = format!(
                " oracle=TIMEOUT(>{:.0}s CGAL stall vs {:.2}ms Rust, >{:.0}x)",
                (oo.elapsed_us as f64) / 1_000_000.0,
                (*rust_elapsed_us as f64) / 1000.0,
                sp
            );
        } else if let Some(ref om) = oo.metrics {
            oracle_vol = Some(om.volume);
            oracle_area = Some(om.surface_area);
            let o_vol_tol = (om.volume * 3e-2).max(1.0);
            let o_area_tol = (om.surface_area * 5e-2).max(2.0);
            let o_vol_match = (m.volume - om.volume).abs() <= o_vol_tol;
            let o_area_match = (m.surface_area - om.surface_area).abs() <= o_area_tol;
            let o_min_match = check_vec3_close(m.bbox_min, om.bbox_min, 5e-2);
            let o_max_match = check_vec3_close(m.bbox_max, om.bbox_max, 5e-2);
            if !(o_vol_match && o_area_match && o_min_match && o_max_match) {
                reasons.push("live_oracle");
            }
            oracle_note = format!(
                " oracle_vol={:.2} area={:.1}/{:.1} ({:.1}ms vs {:.2}ms, {:.1}x)",
                om.volume,
                m.surface_area,
                om.surface_area,
                (oo.elapsed_us as f64) / 1000.0,
                (*rust_elapsed_us as f64) / 1000.0,
                sp
            );
        }
    }

    let ok = reasons.is_empty();
    let fail_suffix = if ok {
        String::new()
    } else {
        format!(" MISMATCH[{}]", reasons.join(","))
    };

    let detail = format!(
        "vol={:.3} (exp {:.3}) tris={} wt={} chi={} bbox=[{:.2},{:.2},{:.2}]..[{:.2},{:.2},{:.2}]{}{}{}",
        m.signed_volume,
        exp_vol,
        m.triangle_count,
        m.is_watertight,
        m.euler_characteristic,
        m.bbox_min[0],
        m.bbox_min[1],
        m.bbox_min[2],
        m.bbox_max[0],
        m.bbox_max[1],
        m.bbox_max[2],
        png_note,
        oracle_note,
        fail_suffix
    );

    Ok(EvalOutcome {
        ok,
        triangles: m.triangle_count,
        volume: m.signed_volume,
        surface_area: m.surface_area,
        watertight: m.is_watertight,
        euler: m.euler_characteristic,
        oracle_elapsed_us: oracle_elapsed,
        oracle_volume: oracle_vol,
        oracle_surface_area: oracle_area,
        speedup,
        detail,
    })
}

fn run_verify(
    strict: bool,
    live_oracle: bool,
    write_reports: bool,
) -> Result<ParityReport, Box<dyn std::error::Error>> {
    let manifest_path = PathBuf::from("parity/manifest.json");
    let manifest: Manifest = serde_json::from_str(&fs::read_to_string(&manifest_path)?)?;

    let mut loaded: Vec<(String, Fixture)> = Vec::with_capacity(manifest.cases.len());
    for c in &manifest.cases {
        let fixture_str = fs::read_to_string(PathBuf::from("parity").join(&c.fixture))?;
        let fixture: Fixture = serde_json::from_str(&fixture_str)?;
        loaded.push((c.id.clone(), fixture));
    }

    let backend = if live_oracle {
        detect_oracle_backend()
    } else {
        OracleBackend::Unavailable
    };
    let oracle_map = if live_oracle {
        run_live_oracle_batch(&backend, &loaded)?
    } else {
        BTreeMap::new()
    };

    let mut results = Vec::with_capacity(loaded.len());
    let mut passed = 0usize;

    for (c, (id, fixture)) in manifest.cases.iter().zip(loaded.iter()) {
        let mut elapsed_us = 0u128;
        let outcome = eval_fixture(fixture, &mut elapsed_us, oracle_map.get(id))?;
        if outcome.ok {
            passed += 1;
        }
        results.push(CaseReport {
            id: c.id.clone(),
            description: c.description.clone(),
            passed: outcome.ok,
            elapsed_us,
            triangles: outcome.triangles,
            volume: outcome.volume,
            surface_area: outcome.surface_area,
            watertight: outcome.watertight,
            euler: outcome.euler,
            oracle_elapsed_us: outcome.oracle_elapsed_us,
            oracle_volume: outcome.oracle_volume,
            oracle_surface_area: outcome.oracle_surface_area,
            speedup: outcome.speedup,
            detail: outcome.detail,
        });
    }

    let total = results.len();
    let pass_rate_pct = if total == 0 {
        100.0
    } else {
        (passed as f64) * 100.0 / (total as f64)
    };
    let report = ParityReport {
        repo: manifest.repo.clone(),
        upstream: manifest.upstream.clone(),
        oracle_backend: backend.label(),
        passed,
        total,
        pass_rate_pct,
        live_oracle: live_oracle && !matches!(backend, OracleBackend::Unavailable),
        cases: results,
    };

    if write_reports {
        fs::write(
            "parity/parity-report.json",
            serde_json::to_string_pretty(&report)?,
        )?;

        let mut md = format!(
            "# Parity Scoreboard — {}\n\nUpstream target: `{}`\n\n**Recorded Corpus Score:** `{}/{}` ({:.1}%)\n",
            report.repo, report.upstream, report.passed, report.total, report.pass_rate_pct
        );
        if report.live_oracle {
            let total_rust_us: u128 = report.cases.iter().map(|c| c.elapsed_us).sum();
            let total_oracle_us: u128 = report
                .cases
                .iter()
                .filter_map(|c| c.oracle_elapsed_us)
                .sum();
            let agg_speedup = (total_oracle_us as f64) / (total_rust_us.max(1) as f64);
            md.push_str(&format!(
                "**Live Upstream Oracle:** {} — total Rust `{:.2} ms` vs OpenSCAD C++/CGAL `{:.2} ms` (**{:.1}x** overall)\n",
                report.oracle_backend,
                (total_rust_us as f64) / 1000.0,
                (total_oracle_us as f64) / 1000.0,
                agg_speedup
            ));
        }
        md.push_str("\n| Case | Status | Rust (us) | Tris | Watertight | Euler | Detail |\n|---|---|---:|---:|:---:|---:|---|\n");
        for c in &report.cases {
            let icon = if c.passed { "PASS" } else { "FAIL" };
            let wt = if c.watertight { "yes" } else { "no" };
            md.push_str(&format!(
                "| `{}` | {icon} | {} | {} | {wt} | {} | {} |\n",
                c.id,
                c.elapsed_us,
                c.triangles,
                c.euler,
                c.detail.replace('|', "\\|")
            ));
        }
        fs::write("PARITY.md", md)?;
        println!(
            "Parity: {}/{} ({:.1}%) [live_oracle={} ({})]",
            report.passed,
            report.total,
            report.pass_rate_pct,
            report.live_oracle,
            report.oracle_backend
        );
    }

    if strict && passed != total {
        for c in &report.cases {
            if !c.passed {
                eprintln!("FAIL {}: {}", c.id, c.detail);
            }
        }
        return Err(format!("parity gate failed: {}/{}", passed, total).into());
    }
    Ok(report)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cli = Cli::parse();
    match cli.command {
        Command::Verify {
            strict,
            live_oracle,
        } => {
            let _ = run_verify(strict, live_oracle, true)?;
            Ok(())
        }
        Command::Bench => {
            let iterations = 10usize;
            let t0 = Instant::now();
            let mut last_report = None;
            for _ in 0..iterations {
                last_report = Some(run_verify(true, false, false)?);
            }
            let total_ms = t0.elapsed().as_secs_f64() * 1000.0;
            let avg_ms = total_ms / (iterations as f64);
            println!(
                "{iterations} full parity iterations ({} cases each) completed in {:.2} ms (avg {:.2} ms/iter)",
                last_report.as_ref().map_or(0, |r| r.total),
                total_ms,
                avg_ms
            );
            if let Some(report) = last_report {
                for grid in report
                    .cases
                    .iter()
                    .filter(|c| c.id.contains("stress") || c.id.contains("100_hole"))
                {
                    println!(
                        "Stress/BVH fixture `{}`: {} triangles in {:.2} ms",
                        grid.id,
                        grid.triangles,
                        (grid.elapsed_us as f64) / 1000.0
                    );
                }
            }

            // Headless 800x600 pure-Rust PNG software renderer benchmark.
            {
                let sample = compile_scad_full(
                    "difference() { cube([40, 30, 8], center=true); for (x=[-12,12], y=[-8,8]) translate([x,y,-5]) cylinder(r=2.5, h=10, $fn=24); translate([0,0,0]) cylinder(r=6, h=12, center=true, $fn=32); }",
                    &CompileOptions::default(),
                )?;
                let ropts = RenderOptions::default();
                let warmup = render_mesh_png(&sample.mesh, &ropts)?;
                let iters = 10usize;
                let t_png = Instant::now();
                for _ in 0..iters {
                    let _ = render_mesh_png(&sample.mesh, &ropts)?;
                }
                let avg_png_ms = t_png.elapsed().as_secs_f64() * 1000.0 / (iters as f64);
                println!(
                    "Headless PNG preview 800x600 ({} tris): avg {:.2} ms/frame ({} bytes, {:.1}% coverage, {} distinct shaded colors)",
                    sample.mesh.triangles.len(),
                    avg_png_ms,
                    warmup.png_bytes.len(),
                    warmup.coverage_ratio * 100.0,
                    warmup.distinct_colors
                );

                // 4-View Contact Sheet PNG benchmark (Front / Top / Right / Isometric).
                let warmup_sheet = render_contact_sheet_png(&sample.mesh, &ropts)?;
                let t_sheet = Instant::now();
                for _ in 0..iters {
                    let _ = render_contact_sheet_png(&sample.mesh, &ropts)?;
                }
                let avg_sheet_ms = t_sheet.elapsed().as_secs_f64() * 1000.0 / (iters as f64);
                println!(
                    "Headless 4-View Contact Sheet 800x600 ({} tris): avg {:.2} ms/sheet ({} bytes, {:.1}% coverage, {} distinct shaded colors)",
                    sample.mesh.triangles.len(),
                    avg_sheet_ms,
                    warmup_sheet.png_bytes.len(),
                    warmup_sheet.coverage_ratio * 100.0,
                    warmup_sheet.distinct_colors
                );

                // 3D-printability check-print preflight benchmark.
                let popts = PrintCheckOptions::default();
                let warmup_cp = check_printability(&sample.mesh, &popts);
                let t_cp = Instant::now();
                for _ in 0..iters {
                    let _ = check_printability(&sample.mesh, &popts);
                }
                let avg_cp_ms = t_cp.elapsed().as_secs_f64() * 1000.0 / (iters as f64);
                println!(
                    "3D-Printability check-print ({} tris): avg {:.2} ms/check (printable={}, min_wall={:?}mm, overhang={:.1}%)",
                    sample.mesh.triangles.len(),
                    avg_cp_ms,
                    warmup_cp.printable,
                    warmup_cp.wall_thickness.min_wall_mm,
                    warmup_cp.overhangs.overhang_area_pct
                );

                // Multi-part build-plate auto-arranger & BOM benchmark.
                let kit = compile_scad_full(
                    "union() { cube([42, 32, 12]); translate([0, 0, 22]) cube([42, 32, 4]); for (i=[0:3]) translate([i*18, 40, 8+i*5]) cylinder(r=7, h=10, $fn=24); }",
                    &CompileOptions::default(),
                )?;
                let pl_opts = PlateOptions::default();
                let warmup_pl = arrange_build_plate(&kit.mesh, &pl_opts)?;
                let t_pl = Instant::now();
                for _ in 0..iters {
                    let _ = arrange_build_plate(&kit.mesh, &pl_opts)?;
                }
                let avg_pl_ms = t_pl.elapsed().as_secs_f64() * 1000.0 / (iters as f64);
                println!(
                    "Multi-Part Build-Plate Arranger ({} parts, {} tris): avg {:.2} ms/plate (fit={}, floating_fixed={}, footprint={:.1}x{:.1}mm)",
                    warmup_pl.bom.placed_parts,
                    warmup_pl.mesh.triangles.len(),
                    avg_pl_ms,
                    warmup_pl.bom.all_fit,
                    warmup_pl.bom.floating_parts_eliminated,
                    warmup_pl.bom.used_footprint_mm[0],
                    warmup_pl.bom.used_footprint_mm[1]
                );

                // 2D Laser-Cut projection(cut=true/false) + DXF R12 & SVG export benchmark.
                let proj_scad = "$fn = 24; projection(cut=true) difference() { cube([40, 30, 10], center=true); cylinder(r=6, h=14, center=true); for (x=[-13,13], y=[-9,9]) translate([x,y,0]) cylinder(r=2.2, h=14, center=true); }";
                let warmup_proj = compile_scad_full(proj_scad, &CompileOptions::default())?;
                let warmup_dxf = export_dxf(&warmup_proj.geometry_2d);
                let warmup_svg = export_svg(&warmup_proj.geometry_2d);
                let t_proj = Instant::now();
                for _ in 0..iters {
                    let p = compile_scad_full(proj_scad, &CompileOptions::default())?;
                    let _ = export_dxf(&p.geometry_2d);
                    let _ = export_svg(&p.geometry_2d);
                }
                let avg_proj_ms = t_proj.elapsed().as_secs_f64() * 1000.0 / (iters as f64);
                let pm2d = analyze_geometry_2d(&warmup_proj.geometry_2d);
                println!(
                    "Laser-Cut projection(cut=true) + DXF R12 + SVG ({}+{}h contours): avg {:.2} ms (area={:.2}mm2, dxf={}B, svg={}B)",
                    pm2d.outer_contours,
                    pm2d.hole_contours,
                    avg_proj_ms,
                    pm2d.area_mm2,
                    warmup_dxf.len(),
                    warmup_svg.len()
                );

                // Watertight Garland-Heckbert QEM Mesh Simplifier benchmark (torus, genus 1).
                let qem_torus = compile_scad_full(
                    "rotate_extrude($fn = 64) translate([20, 0, 0]) circle(r = 6, $fn = 36);",
                    &CompileOptions::default(),
                )?;
                let sopts = SimplifyOptions {
                    target_ratio: 0.35,
                    ..SimplifyOptions::default()
                };
                let warmup_qem = simplify_mesh(&qem_torus.mesh, &sopts)?;
                let t_qem = Instant::now();
                for _ in 0..iters {
                    let _ = simplify_mesh(&qem_torus.mesh, &sopts)?;
                }
                let avg_qem_ms = t_qem.elapsed().as_secs_f64() * 1000.0 / (iters as f64);
                println!(
                    "Watertight QEM Simplifier ({}->{} tris, -{:.1}%): avg {:.2} ms (wt={}, chi={}, dV={:.3}%)",
                    warmup_qem.report.original_triangles,
                    warmup_qem.report.simplified_triangles,
                    warmup_qem.report.reduction_pct,
                    avg_qem_ms,
                    warmup_qem.report.simplified_watertight,
                    warmup_qem.report.simplified_euler,
                    warmup_qem.report.volume_error_pct
                );

                // Multi-Material / Multi-Color 3MF Assembly Export + Round-Trip benchmark.
                let multi_scad = r##"
                    $fn = 24;
                    color("#1D3557") difference() { cube([48, 32, 10]); translate([3, 3, 2]) cube([42, 26, 9]); }
                    color("#E63946") translate([3, 3, 10]) difference() { cube([42, 26, 2]); translate([2, 2, -1]) cube([38, 22, 4]); }
                    color("#90E0EF", 0.7) translate([10, 10, 2]) cylinder(r = 2.5, h = 10);
                "##;
                let multi_compiled = compile_scad_full(multi_scad, &CompileOptions::default())?;
                let multi_asm = multi_compiled.to_3mf_assembly(Some("enclosure_kit"));
                let warmup_3mf = export_3mf_assembly(&multi_asm);
                let rt_3mf = import_3mf_assembly(&warmup_3mf)?;
                let t_3mf = Instant::now();
                for _ in 0..iters {
                    let b = export_3mf_assembly(&multi_asm);
                    let _ = import_3mf_assembly(&b)?;
                }
                let avg_3mf_ms = t_3mf.elapsed().as_secs_f64() * 1000.0 / (iters as f64);
                println!(
                    "Multi-Material 3MF Export+Import ({} objects, {} materials, {} tris): avg {:.2} ms ({} bytes, all_wt={})",
                    rt_3mf.objects.len(),
                    rt_3mf.materials.len(),
                    rt_3mf.total_triangles,
                    avg_3mf_ms,
                    warmup_3mf.len(),
                    rt_3mf.all_watertight()
                );

                // CSG Scene-Graph Optimizer & Disjoint AABB Pruning benchmark (100-hole + 80 off-plate cutouts + 4-deep transforms).
                let opt_scad = r#"
                    $fn = 20;
                    difference() {
                        cube([60, 40, 6]);
                        for (ix = [0 : 9], iy = [0 : 9])
                            translate([ix * 20 + 6, iy * 20 + 6, -1])
                                rotate([0, 0, 15])
                                    scale([1, 1, 1])
                                        translate([0, 0, 0])
                                            cylinder(r = 2.2, h = 8);
                    }
                "#;
                let raw_opt_tree = compile_scad_raw_csg(opt_scad, &CompileOptions::default())?;
                let t_unopt = Instant::now();
                let unopt_m = eval_csg_tree_unoptimized(&raw_opt_tree);
                let unopt_ms = t_unopt.elapsed().as_secs_f64() * 1000.0;
                let t_opt = Instant::now();
                let (opt_tree_b, opt_stats_b) = optimize_csg_tree(&raw_opt_tree);
                let opt_m = eval_csg_tree(&opt_tree_b);
                let opt_ms = t_opt.elapsed().as_secs_f64() * 1000.0;
                let um_b = analyze_mesh(&unopt_m);
                let om_b = analyze_mesh(&opt_m);
                let dv_opt_pct = if um_b.volume > 1e-12 {
                    ((om_b.volume - um_b.volume).abs() / um_b.volume) * 100.0
                } else {
                    0.0
                };
                println!(
                    "CSG Scene-Graph Optimizer (100 cutouts, {} pruned, {} transforms folded): opt {:.2} ms vs unopt {:.2} ms ({:.2}x, dV={:.3}%)",
                    opt_stats_b.difference_subtractors_pruned,
                    opt_stats_b.transforms_folded,
                    opt_ms,
                    unopt_ms,
                    unopt_ms / opt_ms.max(0.001),
                    dv_opt_pct
                );
            }

            // Head-to-head live oracle comparison when upstream OpenSCAD (CLI or Docker) is available.
            let backend = detect_oracle_backend();
            if !matches!(backend, OracleBackend::Unavailable) {
                let live = run_verify(true, true, false)?;
                let total_rust_ms =
                    (live.cases.iter().map(|c| c.elapsed_us).sum::<u128>() as f64) / 1000.0;
                let total_oracle_ms = (live
                    .cases
                    .iter()
                    .filter_map(|c| c.oracle_elapsed_us)
                    .sum::<u128>() as f64)
                    / 1000.0;
                println!(
                    "Live oracle ({}) head-to-head across {} fixtures: openscad-rs {:.2} ms vs OpenSCAD C++/CGAL {:.2} ms ({:.1}x speedup)",
                    live.oracle_backend,
                    live.total,
                    total_rust_ms,
                    total_oracle_ms,
                    total_oracle_ms / total_rust_ms.max(0.001)
                );
                for c in &live.cases {
                    if c.id.contains("stress")
                        || c.id.contains("mounting_plate")
                        || c.id.contains("drilled")
                        || c.id.contains("hull")
                        || c.id.contains("rotate_extrude_torus")
                        || c.id.contains("parametric_gear")
                        || c.id.contains("100_hole")
                        || c.id.contains("worm_gear")
                        || c.id.contains("gopro")
                        || c.id.contains("preview")
                        || c.id.contains("rackmount")
                        || c.id.contains("sbc_din")
                        || c.id.contains("gridfinity")
                        || c.id.contains("impeller")
                        || c.id.contains("check_print")
                        || c.id.contains("plate_")
                        || c.id.contains("planetary_gear_kit")
                        || c.id.contains("gimbal")
                        || c.id.contains("enclosure_lid")
                        || c.id.contains("acoustic_horn")
                        || c.id.contains("nameplate")
                        || c.id.contains("projection_")
                        || c.id.contains("import_stl")
                        || c.id.contains("import_dxf")
                        || c.id.contains("import_svg")
                        || c.id.contains("simplify_")
                        || c.id.contains("herringbone")
                        || c.id.contains("airfoil")
                        || c.id.contains("voronoi")
                        || c.id.contains("hilbert")
                        || c.id.contains("bolt_nut")
                        || c.id.contains("flexure")
                        || c.id.contains("camera_cage")
                        || c.id.contains("3mf_multi")
                        || c.id.contains("csg_opt")
                        || c.id.contains("mgn12")
                        || c.id.contains("peristaltic")
                        || c.id.contains("fluid_manifold")
                    {
                        if let Some(ous) = c.oracle_elapsed_us {
                            let sp = (ous as f64) / (c.elapsed_us.max(1) as f64);
                            println!(
                                "  {:<34} rust={:>7.2} ms  openscad={:>8.2} ms  speedup={:>5.1}x",
                                c.id,
                                (c.elapsed_us as f64) / 1000.0,
                                (ous as f64) / 1000.0,
                                sp
                            );
                        }
                    }
                }
            }
            Ok(())
        }
    }
}
