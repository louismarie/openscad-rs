#![forbid(unsafe_code)]

use clap::{Parser, Subcommand, ValueEnum};
use openscad_rs_core::{
    analyze_mesh, compile_scad_file_ordered, export_3mf, export_dxf, export_obj, export_off,
    export_stl_ascii, export_stl_binary, export_svg, extract_customizer_params, parse_define_arg,
    ParamType, ParamValue,
};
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
    Off,
    #[value(name = "3mf")]
    Threemf,
    Svg,
    Dxf,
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
}

#[derive(Debug, Parser)]
#[command(
    name = "openscad-rs",
    version,
    about = "Pure-Rust .scad compiler, parallel BSP CSG engine, Customizer metadata extractor, and STL/OBJ/OFF/3MF/SVG/DXF exporter compatible with OpenSCAD.",
    args_conflicts_with_subcommands = true
)]
struct Cli {
    #[command(subcommand)]
    command: Option<Command>,

    /// Output file path (.stl, .obj, .off, .3mf, .svg, or .dxf)
    #[arg(short = 'o', long = "output", value_name = "FILE")]
    output: Option<PathBuf>,

    /// Override top-level variables (`-D var=val`), repeatable in order
    #[arg(short = 'D', long = "define", value_name = "VAR=VAL")]
    defines: Vec<String>,

    /// Explicit export format (defaults to extension: .stl -> binstl, .obj -> obj, .off -> off, .3mf -> 3mf, .svg -> svg, .dxf -> dxf)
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

fn parse_defines(raw: &[String]) -> Result<Vec<(String, String)>, String> {
    let mut ordered = Vec::with_capacity(raw.len());
    for entry in raw {
        let pair = parse_define_arg(entry).map_err(|e| e.to_string())?;
        ordered.push(pair);
    }
    Ok(ordered)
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
        Some("off") => ExportFormat::Off,
        Some("3mf") => ExportFormat::Threemf,
        Some("svg") => ExportFormat::Svg,
        Some("dxf") => ExportFormat::Dxf,
        _ => ExportFormat::Binstl,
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

fn run(cli: Cli) -> Result<(), String> {
    if let Some(Command::Params { input, json }) = cli.command {
        return run_params(input, json);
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
            "missing input .scad file (usage: openscad-rs -o out.stl input.scad [-D var=val]... [--stats] | openscad-rs params input.scad --json)"
                .to_string(),
        );
    };

    let defines = parse_defines(&cli.defines)?;
    let t0 = Instant::now();
    let compiled = compile_scad_file_ordered(&input_path, &defines).map_err(|e| e.to_string())?;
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
            ExportFormat::Off => {
                let text = export_off(&compiled.mesh);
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
            ExportFormat::Dxf => {
                if compiled.geometry_2d.is_empty() {
                    return Err("Current top level object is not a 2D object.".to_string());
                }
                let text = export_dxf(&compiled.geometry_2d);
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
            None => panic!("expected params subcommand"),
        }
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
            infer_format(std::path::Path::new("a.off"), None),
            ExportFormat::Off
        ));
        assert!(matches!(
            infer_format(std::path::Path::new("a.3mf"), None),
            ExportFormat::Threemf
        ));
        assert!(matches!(
            infer_format(std::path::Path::new("a.svg"), None),
            ExportFormat::Svg
        ));
        assert!(matches!(
            infer_format(std::path::Path::new("a.dxf"), None),
            ExportFormat::Dxf
        ));
    }
}
