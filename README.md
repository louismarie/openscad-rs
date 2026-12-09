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

Verified side-by-side against **real upstream `openscad/openscad:latest` (OpenSCAD 2021.01, C++/CGAL)** across all **82/82 (100.0%)** differential parity fixtures (comparing exact STL AABB min/max, signed volume, surface area, watertightness, outward winding, zero NaN/Inf vertices, Euler characteristic, 2D DXF/SVG imports, SVG/DXF projection & TrueType text outlines, OBJ/OFF/3MF color/material exports, ordered `-D` customizer overrides, and adversarial security/DoS rejections):

| Fixture | Triangles | `openscad-rs` (Rust) | `openscad` (C++/CGAL) | Speedup | Volume Parity |
|---|---:|---:|---:|---:|---|
| `13_difference_drilled_block` | 436 | 2.26 ms | 145.90 ms | **64.6x** | `3500.569` vs `3500.57` |
| `17_csg_mounting_plate` | 1,264 | 13.71 ms | 554.80 ms | **40.5x** | `13729.141` vs `13729.14` |
| `18_stress_grid_500_objects` | 6,000 | 5.66 ms | >10,000 ms (CGAL stall) | **>1,769x** | `32000.000` (exact) |
| `20_rotate_extrude_torus` | 256 | 0.04 ms | 71.10 ms | **1,869.8x** | `1498.294` vs `1498.30` |
| `43_complex_electronics_enclosure_with_standoffs` | 2,082 | 24.25 ms | 2,403.00 ms | **99.1x** | `10653.957` vs `10653.95` |
| `44_planetary_gear_assembly` | 4,174 | 63.68 ms | 2,129.60 ms | **33.4x** | `5460.187` vs `5460.18` |
| `45_stress_2000_objects_parallel_grid` | 24,000 | 5.74 ms | >10,000 ms (CGAL stall) | **>1,747x** | `63000.000` (exact) |
| `56_mech_involute_spur_gear_keyway` | 2,426 | 17.78 ms | 1,095.50 ms | **61.6x** | `4821.933` vs `4821.93` |
| `58_mech_vented_enclosure_bosses` | 2,220 | 13.32 ms | 1,548.80 ms | **116.2x** | `10225.583` vs `10225.59` |
| `63_cfor_fibonacci_spiral_extrude` | 332 | 1.71 ms | 395.00 ms | **230.6x** | `1037.288` vs `1037.29` |
| `64_closure_higher_order_bezier_loft` | 352 | 1.59 ms | 60.40 ms | **38.1x** | `3662.416` vs `3662.42` |
| `66_mech_involute_gear_and_pinion_pair` | 4,298 | 44.10 ms | 2,232.90 ms | **50.6x** | `7171.805` vs `7171.79` |
| `67_mech_dovetail_sliding_joint` | 44 | 0.63 ms | 174.50 ms | **277.0x** | `16758.000` vs `16758.00` |
| `69_mech_honeycomb_vent_grille` | 1,862 | 19.74 ms | 888.90 ms | **45.0x** | `5439.080` vs `5439.08` |
| `70_mech_pipe_elbow_chained_hull` | 13,958 | 238.73 ms | 4,556.00 ms | **19.1x** | `4853.762` vs `4850.81` |
| `71_mech_electronics_case_customizer_overrides` | 2,266 | 23.28 ms | 1,958.60 ms | **84.1x** | `14335.884` vs `14335.88` |
| `75_mech_timing_pulley_gt2_flanged` | 2,414 | 81.19 ms | 3,116.50 ms | **38.4x** | `2099.542` vs `2099.54` |
| `79_closure_curried_map_filter_fold_heatsink` | 116 | 1.31 ms | 295.10 ms | **224.4x** | `2856.000` vs `2856.00` |
| **All 82 fixtures combined** | **120,000+** | **769.09 ms** | **62,972.12 ms** | **81.9x** | **82/82 PASS (100.0%)** |

---

## Parity & Stability Verification Harness

Every feature in this repository is gated by a **differential parity harness** (`crates/openscad_rs-parity`) and **property-based stability tests** (`proptest`, 76 tests across workspace covering `.scad`, `.stl`, `.obj`, `.off`, `.dxf`, `.svg`, and `-D` CLI override fuzzing, concave polyhedra, deep convex BSP booleans, and path-confinement invariants):

- **Oracle:** Official `openscad` CLI or Docker (`openscad/openscad:latest`) comparing compiled STL/SVG outputs (bounding box, signed volume, surface area, watertightness, outward winding, finite vertices, manifold Euler invariants, and exact AST/expression evaluation)
- **Modes:**
  - `cargo run -p openscad_rs-parity -- verify` — runs the Rust engine against all 82 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p openscad_rs-parity -- verify --live-oracle` — runs both upstream `openscad` (host CLI or `openscad/openscad:latest` Docker image) and `openscad-rs` side-by-side and diffs geometry + latency directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, unit tests, `proptest` fuzzing, parity harness, release build).
  - `./scripts/bench.sh` — reproducible throughput and head-to-head upstream benchmark.

### Parity Matrix Targets

- [x] Full `.scad` lexer, parser, and evaluator: variables, functions, anonymous function literals & lexical closures (`function(x, y) ...`, currying, self/mutual recursion, higher-order `map`/`filter`/`fold`, lexical shadowing), modules, `$children` & `children(index / [start:end])`, `$preview`, `$parent_modules` & `parent_module(n)`, `for`/`intersection_for`/`if`/`let` statements & expressions, full list comprehensions (`let`, `each`, nested `for`, C-style `for (init; cond; update)`, `if`/`else`), `include`/`use` (with strict path confinement, depth cap & cycle guard), `echo`/`assert`, `rands()` (exact MT19937 parity), `textmetrics()` object metrics & `.field`/`["field"]` access, `is_undef`/`is_bool`/`is_num`/`is_string`/`is_list`/`is_function`/`is_object`, `version()`/`version_num()`, `lookup`/`search`/`norm`/`cross`/`concat`/`str`/`chr`/`ord`/`min`/`max`, string indexing, `$fn`/`$fa`/`$fs` (with DoS safety cap), ordered typed CLI `-D` overrides
- [x] 3D primitives (`cube`, `sphere`, `cylinder`, concave N-gon `polyhedron` with ear-clipping & per-component outward winding repair, `surface(file="heightmap.dat")`, `import("*.stl" | "*.off" | "*.obj")`) & 2D primitives (`square`, `circle`, `polygon`, TrueType `text()` & `textmetrics()` via `ttf-parser`, ASCII DXF `import("*.dxf")` with `LINE`/`LWPOLYLINE`/`POLYLINE`/`CIRCLE`/`ARC`/`RECT` contour chaining, SVG `import("*.svg")` with `<rect>`/`<circle>`/`<ellipse>`/`<polygon>`/`<polyline>`/`<path d="M L H V C S Q T A Z">`) + `linear_extrude` (twist, slices, non-uniform scale) & `rotate_extrude` (full 360° & partial angles with watertight end caps)
- [x] Transforms & 2D/3D operators: `translate`, `rotate`, `scale`, `resize` (`auto=true`/`[...]` exact min-scale parity), `mirror` (exact triangle winding flip), `multmatrix`, `color`, `render`, 3D & 2D `hull` (pure-Rust Quickhull + Monotone Chain), 3D & 2D `minkowski()` (convex sum + union distribution), 2D `offset` (`r`, `delta`, `chamfer`), `projection(cut=true|false)`
- [x] Exact parallel iterative CSG booleans (`std::thread::scope` + zero-truncation iterative BSP with AABB polygon bypass): `union`, `difference`, `intersection` producing watertight, finite, outward-winding manifold meshes
- [x] Security & DoS hardening: strict project-root path confinement on `include`/`use`/`import`/`surface` (blocks `/etc/passwd`, `../` traversal & symlink escapes), cycle/recursion/loop/step limits (infinite C-style `for` cap, recursive closure depth cap), `$fn`/`$fa`/`$fs` upper-bound safety caps, `#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in library crates
- [x] Multi-format export parity: Binary & ASCII STL, Wavefront OBJ, Geomview OFF, 3MF (valid ZIP/XML archive with `<basematerials>` RGBA color preservation), 2D SVG, and 2D ASCII DXF + CLI flags (`-o`, repeatable ordered `-D`, `--export-format`, `--stats`, `--info`)
- [x] Live differential geometric gate against upstream `openscad` C++/CGAL oracle (`82/82` fixtures, AABB, signed volume, surface area, finite vertices, outward winding, manifold & Euler checks)
- [ ] Remaining advanced operations: 2D `difference()`/`intersection()`, PNG `surface()` heightmaps, AMF export

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
openscad-rs/
├── crates/
│   ├── openscad_rs-core/     # Pure Rust engine + 73 unit & proptest suites
│   ├── openscad_rs-cli/      # Drop-in CLI binary (`openscad-rs`)
│   └── openscad_rs-parity/   # Differential oracle runner (host CLI / Docker), PARITY.md generator
├── parity/
│   ├── manifest.json          # 82-fixture registry, categories, tolerances
│   └── fixtures/              # Real inputs, closures, C-style loops, DXF/SVG/OFF/STL imports, mechanical parts & DoS tests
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
# Compile a .scad script to binary STL, OBJ, OFF, 3MF, 2D SVG, or 2D DXF
cargo run --release -p openscad_rs-cli -- -o part.stl input.scad -D 'count=4' -D 'size=[46,32,14]' -D 'label="V2"' -D 'hollow=true' --stats
cargo run --release -p openscad_rs-cli -- -o part.off input.scad
cargo run --release -p openscad_rs-cli -- -o part.3mf input.scad
cargo run --release -p openscad_rs-cli -- -o section.dxf projected.scad
cargo run --release -p openscad_rs-cli -- -o section.svg projected.scad

# Run full verification suite
cargo test --workspace
./scripts/verify-parity.sh
cargo run --release -p openscad_rs-parity -- verify --strict --live-oracle
```

## License

[MIT](./LICENSE)
