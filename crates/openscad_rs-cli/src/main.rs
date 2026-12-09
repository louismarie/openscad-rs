#![forbid(unsafe_code)]

use clap::{Parser, ValueEnum};
use openscad_rs_core::{
    analyze_mesh, compile_scad_file, export_3mf, export_obj, export_stl_ascii, export_stl_binary,
    export_svg,
};
use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Instant;

#[derive(Debug, Clone, Copy, ValueEnum)]
enum ExportFormat {
    Binstl,
    Asciistl,
    Stl,
    Obj,
    #[value(name = "3mf")]
    Threemf,
    Svg,
}

#[derive(Debug, Parser)]
#[command(
    name = "openscad-rs",
    version,
    about = "Pure-Rust .scad compiler, parallel BSP CSG engine, and STL/OBJ/3MF/SVG exporter compatible with OpenSCAD."
)]
struct Cli {
    /// Output file path (.stl, .obj, .3mf, or .svg)
    #[arg(short = 'o', long = "output", value_name = "FILE")]
    output: Option<PathBuf>,

    /// Override top-level variables (`-D var=val`), repeatable
    #[arg(short = 'D', long = "define", value_name = "VAR=VAL")]
    defines: Vec<String>,

    /// Explicit export format (defaults to extension: .stl -> binstl, .obj -> obj, .3mf -> 3mf, .svg -> svg)
    #[arg(long = "export-format", value_enum)]
    export_format: Option<ExportFormat>,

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

fn parse_defines(raw: &[String]) -> Result<BTreeMap<String, String>, String> {
    let mut map = BTreeMap::new();
    for entry in raw {
        let Some((k, v)) = entry.split_once('=') else {
            return Err(format!(
                "invalid -D definition '{entry}': expected VAR=EXPR"
            ));
        };
        let key = k.trim();
        let val = v.trim();
        if key.is_empty() || val.is_empty() {
            return Err(format!(
                "invalid -D definition '{entry}': variable name and value must be non-empty"
            ));
        }
        map.insert(key.to_string(), val.to_string());
    }
    Ok(map)
}

fn infer_format(output: &std::path::Path, explicit: Option<ExportFormat>) -> ExportFormat {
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
        Some("3mf") => ExportFormat::Threemf,
        Some("svg") => ExportFormat::Svg,
        _ => ExportFormat::Binstl,
    }
}

fn run(cli: Cli) -> Result<(), String> {
    if cli.info {
        println!(
            "openscad-rs v{} targeting compatibility with openscad/openscad (C++/CGAL)",
            env!("CARGO_PKG_VERSION")
        );
        return Ok(());
    }

    let Some(input_path) = cli.input else {
        return Err(
            "missing input .scad file (usage: openscad-rs -o out.stl input.scad [-D var=val]... [--stats])"
                .to_string(),
        );
    };

    let defines = parse_defines(&cli.defines)?;
    let t0 = Instant::now();
    let compiled = compile_scad_file(&input_path, &defines).map_err(|e| e.to_string())?;
    let compile_ms = t0.elapsed().as_secs_f64() * 1000.0;

    for line in &compiled.echoes {
        eprintln!("{line}");
    }

    if let Some(ref out_path) = cli.output {
        let fmt = infer_format(out_path, cli.export_format);
        let solid_name = input_path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("openscad_model");
        match fmt {
            ExportFormat::Binstl | ExportFormat::Stl => {
                let bytes = export_stl_binary(&compiled.mesh);
                fs::write(out_path, bytes)
                    .map_err(|e| format!("failed to write '{}': {e}", out_path.display()))?;
            }
            ExportFormat::Asciistl => {
                let text = export_stl_ascii(&compiled.mesh, solid_name);
                fs::write(out_path, text)
                    .map_err(|e| format!("failed to write '{}': {e}", out_path.display()))?;
            }
            ExportFormat::Obj => {
                let text = export_obj(&compiled.mesh);
                fs::write(out_path, text)
                    .map_err(|e| format!("failed to write '{}': {e}", out_path.display()))?;
            }
            ExportFormat::Threemf => {
                let bytes = export_3mf(&compiled.mesh);
                fs::write(out_path, bytes)
                    .map_err(|e| format!("failed to write '{}': {e}", out_path.display()))?;
            }
            ExportFormat::Svg => {
                if compiled.geometry_2d.is_empty() {
                    return Err("Current top level object is not a 2D object.".to_string());
                }
                let text = export_svg(&compiled.geometry_2d);
                fs::write(out_path, text)
                    .map_err(|e| format!("failed to write '{}': {e}", out_path.display()))?;
            }
        }
    }

    if cli.stats || cli.output.is_none() {
        let metrics = analyze_mesh(&compiled.mesh);
        let summary = serde_json::json!({
            "input": input_path.display().to_string(),
            "output": cli.output.as_ref().map(|p| p.display().to_string()),
            "compile_ms": (compile_ms * 1000.0).round() / 1000.0,
            "echoes": compiled.echoes,
            "area_2d": compiled.geometry_2d.total_area(),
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
        let map = parse_defines(&["r=10".to_string(), "n = 5 * 2".to_string()]).unwrap();
        assert_eq!(map.get("r").map(String::as_str), Some("10"));
        assert_eq!(map.get("n").map(String::as_str), Some("5 * 2"));
        assert!(parse_defines(&["bad_define".to_string()]).is_err());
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
        assert_eq!(cli.output, Some(PathBuf::from("part.stl")));
        assert_eq!(cli.input, Some(PathBuf::from("part.scad")));
        assert_eq!(cli.defines, vec!["r=5", "h=20"]);
        assert!(cli.stats);
    }

    #[test]
    fn test_infer_format_extensions() {
        assert!(matches!(
            infer_format(std::path::Path::new("a.stl"), None),
            ExportFormat::Binstl
        ));
        assert!(matches!(
            infer_format(std::path::Path::new("a.obj"), None),
            ExportFormat::Obj
        ));
        assert!(matches!(
            infer_format(std::path::Path::new("a.3mf"), None),
            ExportFormat::Threemf
        ));
        assert!(matches!(
            infer_format(std::path::Path::new("a.svg"), None),
            ExportFormat::Svg
        ));
    }
}
