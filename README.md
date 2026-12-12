# openscad-rs — OpenSCAD compiler and headless 3D rendering in Rust

[![CI and parity checks](https://github.com/louismarie/openscad-rs/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/louismarie/openscad-rs/actions/workflows/ci.yml) · [CLI reference](REFERENCE.md) · [Compatibility report](PARITY.md) · [MIT license](LICENSE)

Compile `.scad` models into STL or 3MF files for 3D printing. Render PNG previews in CI, inspect a mesh or export a 2D projection as DXF or SVG.

**Export a 65,024-triangle sphere in 10.14 ms** on a GitHub Actions runner. Median of nine runs with the release binary.

[![OpenSCAD sphere to STL benchmark. 32 facets ($fn) in 1.34 ms, 128 facets ($fn) in 3.41 ms, 256 facets ($fn) in 10.14 ms.](benchmarks/latency.svg)](benchmarks/samples.json)

## Export a spacer

With stable Rust and Cargo installed, run these commands in a POSIX shell.

```sh
git clone https://github.com/louismarie/openscad-rs.git
cd openscad-rs
cargo build --locked --release --bin openscad-rs
./target/release/openscad-rs -o target/spacer.stl examples/spacer.scad
```

The file contains a 5 mm thick spacer with a central through-hole. Change `outer` or `bore` to adjust the diameters.

![Headless preview of the 20 mm spacer with a 6 mm through-hole](examples/spacer.png)

The [STL comparison](benchmarks/spacer.json) found the same 20 × 20 × 5 mm bounds and a volume of 1,425.346 mm³ to three decimal places in both exports. The meshes differ. OpenSCAD 2021.01 produced 384 triangles and openscad-rs produced 2,100. An independent reader checks edge pairing, winding, Euler characteristic and volume against the two 48-sided prisms.

To generate this preview and repeat the geometry check, use Python 3.9+ and Docker.

```sh
./target/release/openscad-rs preview examples/spacer.scad -o target/spacer.png --imgsize 640,400
python3 scripts/compare.py
```

[Example inputs](examples/) · [More commands and examples](REFERENCE.md)

## Performance benchmark

The benchmark changes the sphere resolution using `$fn`. It checks the binary STL size and triangle count for every run. Complex CSG operations and image rendering are separate workloads.

| Input | Median | Min–max |
|:---|---:|---:|
| 32 facets ($fn) | 1.34 ms | 1.32–1.37 ms |
| 128 facets ($fn) | 3.41 ms | 3.36–3.80 ms |
| 256 facets ($fn) | 10.14 ms | 9.96–10.63 ms |

[GitHub Actions run](https://github.com/louismarie/openscad-rs/actions/runs/49000387620) · [Raw timings](benchmarks/samples.json) · [Benchmark script](scripts/benchmark.py) · [Source at measurement](https://github.com/louismarie/openscad-rs/tree/787de9aa26a8b8b3b090ffb9c077f71a09d2fc4b)

Measured on 2026-12-12 with AMD EPYC 7763 64-Core Processor, Linux x86_64 and Rust 1.100.1. Each size gets one warm-up and nine timed processes. Elapsed time includes CLI startup, file I/O and output. Compilation, input generation and result checks happen outside the timer. Runner load and filesystem caching can affect results.

To repeat after building, use Python 3.9+ or [run the workflow](https://github.com/louismarie/openscad-rs/actions/workflows/benchmark.yml).

```sh
python3 scripts/benchmark.py
```

The script saves `samples.json` and `latency.svg` under `target/benchmark/`.

## Compatibility and limits

353 cases cover language constructs, solids and exports. The recorded OpenSCAD comparison checks geometry on a subset. Sphere resolution is capped at 256 fragments, and arbitrary CGAL models may differ.

[Browse test cases](parity/manifest.json) · [Read the results](PARITY.md) · [Verification script](scripts/verify-parity.sh)

This independent project has no affiliation with the upstream developers or trademark owners.
