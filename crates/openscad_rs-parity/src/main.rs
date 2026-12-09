#![forbid(unsafe_code)]

use clap::{Parser, Subcommand};
use openscad_rs_core::{
    analyze_mesh, compile_scad_with_defines, export_stl_binary, import_stl, MeshMetrics,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::process::Command as ProcessCommand;
use std::time::Instant;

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
    expected_min: [f64; 3],
    expected_max: [f64; 3],
    expected_volume: f64,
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
}

#[derive(Debug, Serialize)]
struct CaseReport {
    id: String,
    description: String,
    passed: bool,
    elapsed_us: u128,
    triangles: usize,
    volume: f64,
    watertight: bool,
    euler: i64,
    detail: String,
}

#[derive(Debug, Serialize)]
struct ParityReport {
    repo: String,
    upstream: String,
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

fn run_live_oracle(
    id: &str,
    fixture: &Fixture,
) -> Result<Option<MeshMetrics>, Box<dyn std::error::Error>> {
    let tmp_dir = std::env::temp_dir().join("openscad_rs_oracle");
    fs::create_dir_all(&tmp_dir)?;
    let scad_path = tmp_dir.join(format!("{id}.scad"));
    let stl_path = tmp_dir.join(format!("{id}.stl"));
    fs::write(&scad_path, &fixture.scad)?;

    let mut cmd = ProcessCommand::new("openscad");
    cmd.arg("-o").arg(&stl_path);
    for (k, v) in &fixture.defines {
        cmd.arg("-D").arg(format!("{k}={v}"));
    }
    cmd.arg(&scad_path);

    let output = match cmd.output() {
        Ok(o) => o,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(Box::new(e)),
    };
    if !output.status.success() {
        return Err(format!(
            "upstream openscad failed on {id}: {}",
            String::from_utf8_lossy(&output.stderr)
        )
        .into());
    }
    let stl_bytes = fs::read(&stl_path)?;
    let oracle_mesh = import_stl(&stl_bytes)?;
    Ok(Some(analyze_mesh(&oracle_mesh)))
}

struct EvalOutcome {
    ok: bool,
    triangles: usize,
    volume: f64,
    watertight: bool,
    euler: i64,
    detail: String,
}

fn eval_fixture(
    id: &str,
    fixture: &Fixture,
    live_oracle: bool,
) -> Result<EvalOutcome, Box<dyn std::error::Error>> {
    let mesh = compile_scad_with_defines(&fixture.scad, &fixture.defines)?;
    let stl_bytes = export_stl_binary(&mesh);
    let expected_stl_len = 84 + 50 * mesh.triangles.len();
    let stl_ok = stl_bytes.len() == expected_stl_len;

    let m = analyze_mesh(&mesh);

    let bbox_tol = fixture.bbox_tol.unwrap_or(1e-3);
    let vol_tol = fixture
        .volume_tol
        .unwrap_or_else(|| (fixture.expected_volume.abs() * 1e-4).max(1e-2));
    let want_watertight = fixture.expected_watertight.unwrap_or(true);

    let min_ok = check_vec3_close(m.bbox_min, fixture.expected_min, bbox_tol);
    let max_ok = check_vec3_close(m.bbox_max, fixture.expected_max, bbox_tol);
    let vol_ok = (m.signed_volume - fixture.expected_volume).abs() <= vol_tol;
    let wt_ok = !want_watertight || m.is_watertight;
    let euler_ok = fixture
        .expected_euler
        .is_none_or(|e| m.euler_characteristic == e);
    let tri_ok = fixture
        .expected_min_triangles
        .is_none_or(|min_t| m.triangle_count >= min_t);

    let mut oracle_note = String::new();
    let mut oracle_ok = true;
    if live_oracle {
        if let Some(om) = run_live_oracle(id, fixture)? {
            let o_vol_tol = (om.volume * 2e-2).max(0.5);
            let o_vol_match = (m.volume - om.volume).abs() <= o_vol_tol;
            let o_min_match = check_vec3_close(m.bbox_min, om.bbox_min, 1e-2);
            let o_max_match = check_vec3_close(m.bbox_max, om.bbox_max, 1e-2);
            oracle_ok = o_vol_match && o_min_match && o_max_match;
            oracle_note = format!(" oracle_vol={:.3}", om.volume);
        } else {
            oracle_note = " oracle=unavailable".to_string();
        }
    }

    let ok = stl_ok && min_ok && max_ok && vol_ok && wt_ok && euler_ok && tri_ok && oracle_ok;

    let mut reasons = Vec::new();
    if !stl_ok {
        reasons.push("stl_len");
    }
    if !min_ok {
        reasons.push("bbox_min");
    }
    if !max_ok {
        reasons.push("bbox_max");
    }
    if !vol_ok {
        reasons.push("volume");
    }
    if !wt_ok {
        reasons.push("watertight");
    }
    if !euler_ok {
        reasons.push("euler");
    }
    if !tri_ok {
        reasons.push("triangles");
    }
    if !oracle_ok {
        reasons.push("live_oracle");
    }

    let fail_suffix = if reasons.is_empty() {
        String::new()
    } else {
        format!(" MISMATCH[{}]", reasons.join(","))
    };

    let detail = format!(
        "vol={:.3} (exp {:.3}) tris={} wt={} chi={} bbox=[{:.2},{:.2},{:.2}]..[{:.2},{:.2},{:.2}]{}{}",
        m.signed_volume,
        fixture.expected_volume,
        m.triangle_count,
        m.is_watertight,
        m.euler_characteristic,
        m.bbox_min[0],
        m.bbox_min[1],
        m.bbox_min[2],
        m.bbox_max[0],
        m.bbox_max[1],
        m.bbox_max[2],
        oracle_note,
        fail_suffix
    );

    Ok(EvalOutcome {
        ok,
        triangles: m.triangle_count,
        volume: m.signed_volume,
        watertight: m.is_watertight,
        euler: m.euler_characteristic,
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
    let mut results = Vec::new();
    let mut passed = 0usize;

    for c in &manifest.cases {
        let fixture_str = fs::read_to_string(PathBuf::from("parity").join(&c.fixture))?;
        let fixture: Fixture = serde_json::from_str(&fixture_str)?;
        let t0 = Instant::now();
        let outcome = eval_fixture(&c.id, &fixture, live_oracle)?;
        let elapsed_us = t0.elapsed().as_micros();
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
            watertight: outcome.watertight,
            euler: outcome.euler,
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
        passed,
        total,
        pass_rate_pct,
        live_oracle,
        cases: results,
    };

    if write_reports {
        fs::write(
            "parity/parity-report.json",
            serde_json::to_string_pretty(&report)?,
        )?;

        let mut md = format!(
            "# Parity Scoreboard — {}\n\nUpstream target: `{}`\n\n**Recorded Corpus Score:** `{}/{}` ({:.1}%)\n\n| Case | Status | Time (us) | Tris | Watertight | Euler | Detail |\n|---|---|---:|---:|:---:|---:|---|\n",
            report.repo, report.upstream, report.passed, report.total, report.pass_rate_pct
        );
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
            "Parity: {}/{} ({:.1}%)",
            report.passed, report.total, report.pass_rate_pct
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
            let iterations = 25usize;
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
                if let Some(grid) = report.cases.iter().find(|c| c.id.contains("stress")) {
                    println!(
                        "Stress fixture `{}`: {} triangles in {:.2} ms",
                        grid.id,
                        grid.triangles,
                        (grid.elapsed_us as f64) / 1000.0
                    );
                }
            }
            Ok(())
        }
    }
}
