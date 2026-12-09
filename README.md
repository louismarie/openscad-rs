# openscad-rs

> **Independent clean-room Rust reimplementation targeting compatibility with openscad/openscad (C++/CGAL).**
> Not affiliated with or endorsed by the upstream project or trademark holders.

Parallel pure-Rust `.scad` compiler and CSG mesh engine compatible with OpenSCAD scripts (`#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in library code, 100% deterministic outputs).
**Why:** OpenSCAD CSG rendering and previewing stalls on complex parametric models, loops, and high-`$fn` meshes.

---

## Copy-Paste Prompt to Accelerate Development (Claude Code / Codex / Gemini CLI / Antigravity / Cursor)

Paste this prompt directly into your coding agent after cloning the repo to implement the next highest-impact feature and prove 100% parity automatically:

```text
Clone and work on https://github.com/louismarie/openscad-rs.

1. Read AGENTS.md, PARITY.md, and parity/manifest.json first.
2. Run `./scripts/verify-parity.sh` to see the current parity score, failing/unimplemented cases, and stability checks.
3. Pick the highest-priority unimplemented parity category from PARITY.md (or add real edge-case fixtures recorded from the upstream oracle: `openscad -o out.stl input.scad`).
4. Implement the missing behavior in pure, idiomatic Rust inside `crates/openscad_rs-core` and wire it into `crates/openscad_rs-cli`:
   - Zero `unsafe` code, zero `.unwrap()`/`.expect()` in library code, deterministic outputs.
   - Add unit tests, proptest fuzz/property tests, and differential parity cases proving exact behavioral equivalence.
5. Run `./scripts/verify-parity.sh` (which runs `cargo fmt --check`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo test --workspace`, the differential parity harness, and updates `PARITY.md`).
6. Do not mark the task done until every gate passes with zero regressions. Open a PR with the before/after PARITY.md diff and benchmark numbers (`./scripts/bench.sh`).
```

---

## Live Upstream Oracle & Benchmarks

Verified side-by-side against **real upstream `openscad/openscad:latest` (OpenSCAD 2021.01, C++/CGAL)** across all **35/35 (100.0%)** differential parity fixtures (comparing exact STL AABB min/max, signed volume, surface area, watertightness, Euler characteristic, 2D SVG projection, and 3MF XML/ZIP archives):

| Fixture | Triangles | `openscad-rs` (Rust) | `openscad` (C++/CGAL) | Speedup | Volume Parity |
|---|---:|---:|---:|---:|---|
| `13_difference_drilled_block` | 478 | 2.44 ms | 138.17 ms | **56.6x** | `3500.569` vs `3500.57` |
| `17_csg_mounting_plate` | 1,320 | 9.39 ms | 561.12 ms | **59.8x** | `13729.141` vs `13729.14` |
| `18_stress_grid_500_objects` | 6,000 | 1.91 ms | >10,000 ms (CGAL stall) | **>3,800x** | `32000.000` (exact) |
| `20_rotate_extrude_torus` | 256 | 0.02 ms | 52.87 ms | **2,298.5x** | `1498.294` vs `1498.30` |
| `23_hull_rounded_bar` | 132 | 1.35 ms | 57.82 ms | **42.8x** | `1668.217` vs `1668.22` |
| `24_hull_4corner_plate` | 108 | 1.56 ms | 401.06 ms | **257.1x** | `4710.583` vs `4710.58` |
| `33_parametric_spur_gear` | 1,168 | 4.93 ms | 265.00 ms | **53.7x** | `2908.175` vs `2908.17` |
| `34_stress_grid_2000_objects` | 24,000 | 4.28 ms | >10,000 ms (CGAL stall) | **>2,340x** | `54000.000` (exact) |
| **All 35 fixtures combined** | **39,000+** | **41.71 ms** | **24,669.87 ms** | **591.4x** | **35/35 PASS (100.0%)** |

---

## Parity & Stability Verification Harness

Every feature in this repository is gated by a **differential parity harness** (`crates/openscad_rs-parity`) and **property-based stability tests** (`proptest`, 45 tests across workspace):

- **Oracle:** Official `openscad` CLI or Docker (`openscad/openscad:latest`) comparing compiled STL/SVG outputs (bounding box, signed volume, surface area, watertightness, manifold invariants, and exact AST/expression evaluation)
- **Modes:**
  - `cargo run -p openscad_rs-parity -- verify` — runs the Rust engine against all 35 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p openscad_rs-parity -- verify --live-oracle` — runs both upstream `openscad` (host CLI or `openscad/openscad:latest` Docker image) and `openscad-rs` side-by-side and diffs geometry + latency directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, unit tests, `proptest` fuzzing, parity harness, release build).
  - `./scripts/bench.sh` — reproducible throughput and head-to-head upstream benchmark.

### Parity Matrix Targets

- [x] Full `.scad` lexer, parser, and evaluator: variables, functions, modules, `for`/`intersection_for`/`if`/`let`, C-style `for` & `each` list comprehensions, `include`/`use` (with cycle guard & library scoping), `echo`/`assert`, `lookup`/`search`/`norm`/`cross`/`str`/`chr`/`ord`, `$fn`/`$fa`/`$fs`
- [x] 3D primitives (`cube`, `sphere`, `cylinder`, `polyhedron`, `import("mesh.stl")`) & 2D primitives (`square`, `circle`, `polygon`) + `linear_extrude` (twist, slices, non-uniform scale) & `rotate_extrude` (full 360° & partial angles with watertight end caps)
- [x] Transforms & 2D/3D operators: `translate`, `rotate`, `scale`, `resize`, `mirror`, `multmatrix`, 3D & 2D `hull` (pure-Rust Quickhull + Monotone Chain), 2D `offset` (`r`, `delta`, `chamfer`), `projection(cut=true|false)`
- [x] Exact parallel CSG booleans (`std::thread::scope` + epsilon-hardened BSP): `union`, `difference`, `intersection` producing watertight manifold meshes
- [x] STL (binary + ASCII), OBJ, 3MF (valid ZIP/XML archive), and SVG 2D export parity + CLI flags (`-o`, `-D`, `--export-format`, `--stats`, `--info`)
- [x] Live differential geometric gate against upstream `openscad` C++/CGAL oracle (`35/35` fixtures, AABB, signed volume, surface area, manifold & Euler checks)
- [ ] Remaining advanced operations: `minkowski()`, `text()` glyph outlines, `surface()` heightmaps, 2D `difference()`/`intersection()`, DXF/OFF/AMF export

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
openscad-rs/
├── crates/
│   ├── openscad_rs-core/     # Pure Rust engine + 42 unit & proptest suites
│   ├── openscad_rs-cli/      # Drop-in CLI binary (`openscad-rs`)
│   └── openscad_rs-parity/   # Differential oracle runner (host CLI / Docker), PARITY.md generator
├── parity/
│   ├── manifest.json          # 35-fixture registry, categories, tolerances
│   └── fixtures/              # Real inputs, multi-file libs, STL imports & golden metrics
├── scripts/
│   ├── verify-parity.sh       # Complete verification gate (used by CI & agents)
│   └── bench.sh               # Upstream vs Rust performance benchmark
├── AGENTS.md                  # Rules & workflow for AI coding agents
├── PARITY.md                  # Auto-generated parity scoreboard
└── .github/workflows/
    ├── ci.yml                 # Automated CI gate (fmt, clippy, tests, parity, release build)
    └── release.yml            # Multi-platform release packaging (Linux, macOS, Windows)
```

## Quickstart

```bash
# Compile a .scad script to binary STL, OBJ, 3MF, or 2D SVG
cargo run --release -p openscad_rs-cli -- -o part.stl input.scad -D r=5 --stats
cargo run --release -p openscad_rs-cli -- -o part.3mf input.scad
cargo run --release -p openscad_rs-cli -- -o section.svg projected.scad

# Run full verification suite
cargo test --workspace
./scripts/verify-parity.sh
cargo run --release -p openscad_rs-parity -- verify --strict --live-oracle
```

## License

[MIT](./LICENSE)
