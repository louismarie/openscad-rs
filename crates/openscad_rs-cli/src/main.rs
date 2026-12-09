#![forbid(unsafe_code)]

use clap::Parser;

#[derive(Debug, Parser)]
#[command(
    name = "openscad-rs",
    version,
    about = "Parallel Rust `.scad` compiler and CSG mesh engine compatible with OpenSCAD scripts."
)]
struct Cli {
    /// Print target upstream compatibility info
    #[arg(long)]
    info: bool,
}

fn main() {
    let cli = Cli::parse();
    if cli.info {
        println!("openscad-rs targeting compatibility with openscad/openscad (C++/CGAL)");
    } else {
        println!("openscad-rs v0.1.0 — run `cargo run -p openscad_rs-parity -- verify` for the differential parity harness.");
    }
}
