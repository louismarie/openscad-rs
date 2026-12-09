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

Verified side-by-side against **real upstream `openscad/openscad:latest` (OpenSCAD 2021.01, C++/CGAL)** across all **62/62 (100.0%)** differential parity fixtures (comparing exact STL AABB min/max, signed volume, surface area, watertightness, Euler characteristic, 2D DXF/SVG imports, SVG projection & TrueType text outlines, 3MF color/material ZIP archives, and adversarial security/DoS rejections):

| Fixture | Triangles | `openscad-rs` (Rust) | `openscad` (C++/CGAL) | Speedup | Volume Parity |
|---|---:|---:|---:|---:|---|
| `13_difference_drilled_block` | 478 | 1.64 ms | 98.50 ms | **60.2x** | `3500.569` vs `3500.57` |
| `17_csg_mounting_plate` | 1,320 | 7.09 ms | 390.00 ms | **55.0x** | `13729.141` vs `13729.14` |
| `18_stress_grid_500_objects` | 6,000 | 2.00 ms | >10,000 ms (CGAL stall) | **>4,992x** | `32000.000` (exact) |
| `20_rotate_extrude_torus` | 256 | 0.03 ms | 34.10 ms | **1,065.1x** | `1498.294` vs `1498.30` |
| `36_minkowski_rounded_box` | 108 | 1.46 ms | 62.90 ms | **43.0x** | `1662.117` vs `1662.12` |
| `43_complex_electronics_enclosure_with_standoffs` | 4,838 | 33.26 ms | 1,601.50 ms | **48.2x** | `10653.957` vs `10653.95` |
| `44_planetary_gear_assembly` | 6,886 | 84.32 ms | 974.70 ms | **11.6x** | `5460.187` vs `5460.18` |
| `51_concave_star_polyhedron_with_csg` | 508 | 1.72 ms | 107.90 ms | **62.6x** | `1328.133` vs `1328.13` |
| `52_import_dxf_lwpolyline_and_circle_holes` | 512 | 0.71 ms | 45.70 ms | **64.4x** | `4995.966` vs `4995.96` |
| `53_import_dxf_lines_arcs_chained_extrude` | 292 | 0.22 ms | 188.20 ms | **871.4x** | `1882.331` vs `1882.30` |
| `55_import_svg_bezier_path_extrude` | 224 | 0.43 ms | 35.30 ms | **81.9x** | `1746.516` vs `1746.45` |
| `56_mech_involute_spur_gear_keyway` | 3,154 | 16.94 ms | 607.50 ms | **35.9x** | `4821.933` vs `4821.93` |
| `58_mech_vented_enclosure_bosses` | 4,096 | 23.65 ms | 873.40 ms | **36.9x** | `10225.583` vs `10225.59` |
| `45_stress_2000_objects_parallel_grid` | 24,000 | 9.03 ms | >10,000 ms (CGAL stall) | **>1,108x** | `63000.000` (exact) |
| **All 62 fixtures combined** | **89,000+** | **230.62 ms** | **39,527.22 ms** | **171.4x** | **62/62 PASS (100.0%)** |

---

## Parity & Stability Verification Harness

Every feature in this repository is gated by a **differential parity harness** (`crates/openscad_rs-parity`) and **property-based stability tests** (`proptest`, 65 tests across workspace covering `.scad`, `.stl`, `.dxf`, and `.svg` fuzzing, concave polyhedra, and path-confinement invariants):

- **Oracle:** Official `openscad` CLI or Docker (`openscad/openscad:latest`) comparing compiled STL/SVG outputs (bounding box, signed volume, surface area, watertightness, manifold invariants, and exact AST/expression evaluation)
- **Modes:**
  - `cargo run -p openscad_rs-parity -- verify` — runs the Rust engine against all 62 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p openscad_rs-parity -- verify --live-oracle` — runs both upstream `openscad` (host CLI or `openscad/openscad:latest` Docker image) and `openscad-rs` side-by-side and diffs geometry + latency directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, unit tests, `proptest` fuzzing, parity harness, release build).
  - `./scripts/bench.sh` — reproducible throughput and head-to-head upstream benchmark.

### Parity Matrix Targets

- [x] Full `.scad` lexer, parser, and evaluator: variables, functions, function literals (`function(x) ...`), modules, `$children` & `children(index / [start:end])`, `for`/`intersection_for`/`if`/`let`, full list comprehensions (`let`, `each`, nested `for`, C-style `for`, `if`/`else`), `include`/`use` (with strict path confinement, depth cap & cycle guard), `echo`/`assert`, `rands()` (exact MT19937 parity), `is_undef`/`is_bool`/`is_num`/`is_string`/`is_list`/`is_function`, `version()`/`version_num()`, `lookup`/`search`/`norm`/`cross`/`str`/`chr`/`ord`/`min`/`max`, `$fn`/`$fa`/`$fs` (with DoS safety cap)
- [x] 3D primitives (`cube`, `sphere`, `cylinder`, concave N-gon `polyhedron` with ear-clipping & per-component outward winding repair, `surface(file="heightmap.dat")`, `import("mesh.stl")`) & 2D primitives (`square`, `circle`, `polygon`, TrueType `text()` via `ttf-parser`, ASCII DXF `import("*.dxf")` with `LINE`/`LWPOLYLINE`/`POLYLINE`/`CIRCLE`/`ARC`/`RECT` contour chaining, SVG `import("*.svg")` with `<rect>`/`<circle>`/`<ellipse>`/`<polygon>`/`<polyline>`/`<path d="M L H V C S Q T A Z">`) + `linear_extrude` (twist, slices, non-uniform scale) & `rotate_extrude` (full 360° & partial angles with watertight end caps)
- [x] Transforms & 2D/3D operators: `translate`, `rotate`, `scale`, `resize` (`auto=true`/`[...]` exact min-scale parity), `mirror` (exact triangle winding flip), `multmatrix`, `color`, `render`, 3D & 2D `hull` (pure-Rust Quickhull + Monotone Chain), 3D & 2D `minkowski()` (convex sum + union distribution), 2D `offset` (`r`, `delta`, `chamfer`), `projection(cut=true|false)`
- [x] Exact parallel CSG booleans (`std::thread::scope` + epsilon-hardened BSP): `union`, `difference`, `intersection` producing watertight manifold meshes
- [x] Security & DoS hardening: strict project-root path confinement on `include`/`use`/`import`/`surface` (blocks `/etc/passwd`, `../` traversal & symlink escapes), cycle/recursion/step limits, `$fn`/`$fa`/`$fs` upper-bound safety caps, `#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in library crates
- [x] STL (binary + ASCII), OBJ, 3MF (valid ZIP/XML archive with `<basematerials>` RGBA color preservation), and SVG 2D export parity + CLI flags (`-o`, `-D`, `--export-format`, `--stats`, `--info`)
- [x] Live differential geometric gate against upstream `openscad` C++/CGAL oracle (`62/62` fixtures, AABB, signed volume, surface area, manifold & Euler checks)
- [ ] Remaining advanced operations: 2D `difference()`/`intersection()`, PNG `surface()` heightmaps, DXF/OFF/AMF export

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
openscad-rs/
├── crates/
│   ├── openscad_rs-core/     # Pure Rust engine + 62 unit & proptest suites
│   ├── openscad_rs-cli/      # Drop-in CLI binary (`openscad-rs`)
│   └── openscad_rs-parity/   # Differential oracle runner (host CLI / Docker), PARITY.md generator
├── parity/
│   ├── manifest.json          # 62-fixture registry, categories, tolerances
│   └── fixtures/              # Real inputs, multi-file libs, DXF/SVG/STL imports, mechanical parts & security tests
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
