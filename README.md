# openscad-rs

> **Independent clean-room Rust reimplementation targeting compatibility with openscad/openscad (C++/CGAL).**
> Not affiliated with or endorsed by the upstream project or trademark holders.

Parallel pure-Rust `.scad` compiler, CSG mesh engine, and Customizer metadata extractor compatible with OpenSCAD scripts (`#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in library code, 100% deterministic outputs).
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

Verified side-by-side against **real upstream `openscad/openscad:latest` (OpenSCAD 2021.01, C++/CGAL)** across all **102/102 (100.0%)** differential parity fixtures (comparing exact STL AABB min/max, signed volume, surface area, watertightness, outward winding, zero NaN/Inf vertices, Euler characteristic, 2D booleans `union`/`difference`/`intersection`, positive & negative `offset()` with round/chamfer joins, twisted/non-uniformly scaled `linear_extrude` with holes, partial-angle & negative-X `rotate_extrude`, coplanar-merged 3D & 2D `hull()`, 2D DXF/SVG imports, SVG/DXF projection & TrueType text outlines, OBJ/OFF/3MF color/material exports, Customizer parameter metadata extraction, ordered `-D` overrides, and adversarial security/DoS rejections):

| Fixture | Triangles | `openscad-rs` (Rust) | `openscad` (C++/CGAL) | Speedup | Volume Parity |
|---|---:|---:|---:|---:|---|
| `13_difference_drilled_block` | 436 | 2.30 ms | 246.45 ms | **107.0x** | `3500.569` vs `3500.57` |
| `17_csg_mounting_plate` | 1,264 | 10.34 ms | 936.90 ms | **90.6x** | `13729.141` vs `13729.14` |
| `18_stress_grid_500_objects` | 6,000 | 5.61 ms | >10,000 ms (CGAL stall) | **>1,785x** | `32000.000` (exact) |
| `20_rotate_extrude_torus` | 256 | 0.03 ms | 144.31 ms | **4,373.1x** | `1498.294` vs `1498.30` |
| `43_complex_electronics_enclosure_with_standoffs` | 1,778 | 52.20 ms | 1,853.30 ms | **35.5x** | `10653.957` vs `10653.95` |
| `44_planetary_gear_assembly` | 2,938 | 90.94 ms | 1,633.10 ms | **18.0x** | `5460.187` vs `5460.18` |
| `45_stress_2000_objects_parallel_grid` | 24,000 | 10.17 ms | >10,000 ms (CGAL stall) | **>985x** | `63000.000` (exact) |
| `66_mech_involute_gear_and_pinion_pair` | 3,418 | 64.58 ms | 2,481.30 ms | **38.4x** | `7171.805` vs `7171.79` |
| `71_mech_electronics_case_customizer_overrides` | 1,458 | 40.03 ms | 2,568.20 ms | **64.2x** | `14335.884` vs `14335.88` |
| `75_mech_timing_pulley_gt2_flanged` | 2,354 | 57.97 ms | 3,079.20 ms | **53.1x** | `2099.542` vs `2099.54` |
| `83_extrude_twisted_hollow_helical_gear` | 2,490 | 1.73 ms | 228.20 ms | **132.0x** | `5825.089` vs `5825.09` |
| `84_extrude_nonuniform_tapered_duct` | 144 | 0.10 ms | 129.40 ms | **1,347.8x** | `3816.960` vs `3816.96` |
| `85_extrude_twisted_star_column` | 1,300 | 0.23 ms | 150.90 ms | **656.1x** | `4638.604` vs `4638.60` |
| `87_rotate_extrude_90_hollow_pipe_bend` | 720 | 0.35 ms | 99.30 ms | **283.6x** | `1388.995` vs `1388.99` |
| `88_rotate_extrude_270_c_clamp` | 444 | 0.09 ms | 65.90 ms | **749.1x** | `3415.573` vs `3415.57` |
| `90_offset_pos_neg_rounded_frame` | 96 | 0.19 ms | 95.40 ms | **491.9x** | `2477.766` vs `2477.76` |
| `91_offset_chamfer_pos_neg_u_frame` | 96 | 0.35 ms | 62.10 ms | **176.5x** | `1738.039` vs `1738.04` |
| `93_hull_2d_belt_tensioner_slot` | 260 | 0.73 ms | 102.65 ms | **141.2x** | `2704.415` vs `2704.42` |
| `95_hull_3d_coplanar_stepped_wedge` | 56 | 0.59 ms | 60.67 ms | **102.5x** | `3743.842` vs `3743.84` |
| `96_mech_planetary_carrier_plate` | 4,532 | 47.90 ms | 2,033.80 ms | **42.5x** | `3635.373` vs `3635.38` |
| `99_mech_cable_chain_link` | 664 | 7.23 ms | 941.00 ms | **130.1x** | `3072.266` vs `3072.27` |
| `100_mech_sbc_board_tray_standoffs_vents` | 5,314 | 90.17 ms | 3,328.90 ms | **36.9x** | `11406.047` vs `11406.06` |
| `101_mech_vase_mode_ribbed_cup` | 7,056 | 138.48 ms | 3,973.10 ms | **28.7x** | `4938.246` vs `4938.25` |
| `102_customizer_annotated_enclosure_plate` | 400 | 1.69 ms | 63.10 ms | **37.4x** | `4574.256` vs `4574.25` |
| **All 102 fixtures (`bench` head-to-head)** | **145,000+** | **1,057.23 ms** | **81,151.07 ms** | **76.8x** | **102/102 PASS (100.0%)** |

---

## Parity & Stability Verification Harness

Every feature in this repository is gated by a **differential parity harness** (`crates/openscad_rs-parity`) and **property-based stability tests** (`proptest`, 86 tests across workspace — verified at `PROPTEST_CASES=1000` — covering `.scad`, `.stl`, `.obj`, `.off`, `.dxf`, `.svg`, Customizer metadata, `-D` CLI override fuzzing, twisted hollow extrusions, partial/negative-X revolutions, positive/negative `offset()`, concave polyhedra, deep convex BSP booleans, and path-confinement invariants):

- **Oracle:** Official `openscad` CLI or Docker (`openscad/openscad:latest`) comparing compiled STL/SVG outputs (bounding box, signed volume, surface area, watertightness, outward winding, finite vertices, manifold Euler invariants, and exact AST/expression evaluation)
- **Modes:**
  - `cargo run -p openscad_rs-parity -- verify` — runs the Rust engine against all 102 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p openscad_rs-parity -- verify --live-oracle` — runs both upstream `openscad` (host CLI or `openscad/openscad:latest` Docker image) and `openscad-rs` side-by-side and diffs geometry + latency directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, unit tests, `proptest` fuzzing, parity harness, release build).
  - `./scripts/bench.sh` — reproducible throughput and head-to-head upstream benchmark.

### Parity Matrix Targets

- [x] Full `.scad` lexer, parser, and evaluator: variables, functions, anonymous function literals & lexical closures (`function(x, y) ...`, currying, self/mutual recursion, higher-order `map`/`filter`/`fold`, lexical shadowing), modules, `$children` & `children(index / [start:end])`, `$preview`, `$parent_modules` & `parent_module(n)`, `for`/`intersection_for`/`if`/`let` statements & expressions, full list comprehensions (`let`, `each`, nested `for`, C-style `for (init; cond; update)`, `if`/`else`), `include`/`use` (with strict path confinement, depth cap & cycle guard), `echo`/`assert`, `rands()` (exact MT19937 parity), `textmetrics()` object metrics & `.field`/`["field"]` access, `is_undef`/`is_bool`/`is_num`/`is_string`/`is_list`/`is_function`/`is_object`, `version()`/`version_num()`, `lookup`/`search`/`norm`/`cross`/`concat`/`str`/`chr`/`ord`/`min`/`max`, string indexing, `$fn`/`$fa`/`$fs` (with DoS safety cap), ordered typed CLI `-D` overrides
- [x] OpenSCAD / Thingiverse Customizer metadata extractor (`openscad-rs params <file.scad> --json`): tabs (`/* [Dimensions] */`, `/* [Hidden] */`, `/* [Global] */`), slider ranges (`// [10:5:100]`, `// [0:100]`), spinbox steps (`// [0.5]`), unlabeled & labeled dropdowns (`// [round, hex, square]`, `// [0:Small, 1:Medium, 2:Large]`), max string lengths (`// 16`), vector ranges, and multi-line tooltips
- [x] 3D primitives (`cube`, `sphere`, `cylinder`, concave N-gon `polyhedron` with ear-clipping & per-component outward winding repair, `surface(file="heightmap.dat")`, `import("*.stl" | "*.off" | "*.obj")`) & 2D primitives (`square`, `circle`, `polygon`, TrueType `text()` & `textmetrics()` via `ttf-parser`, ASCII DXF `import("*.dxf")` with `LINE`/`LWPOLYLINE`/`POLYLINE`/`CIRCLE`/`ARC`/`RECT` contour chaining, SVG `import("*.svg")` with `<rect>`/`<circle>`/`<ellipse>`/`<polygon>`/`<polyline>`/`<path d="M L H V C S Q T A Z">`) + exact `linear_extrude` (multi-slice twist, non-uniform `scale=[sx, sy]`, inner polygon holes, exact CGAL helical diagonal ruling) & `rotate_extrude` (full 360° & partial angles `90°`/`180°`/`270°` with watertight caps, hollow annular profiles, axis-touching & negative-X profiles)
- [x] Transforms & 2D/3D operators: `translate`, `rotate`, `scale`, `resize` (`auto=true`/`[...]` exact min-scale parity), `mirror` (exact triangle winding flip), `multmatrix`, `color`, `render`, 3D `hull` (pure-Rust Quickhull with coplanar face merging & manifold `chi == 2` check) & 2D `hull` (Andrew's Monotone Chain on multi-polygon/circle/square clusters), 3D & 2D `minkowski()` (convex sum + union distribution), exact self-intersection-free positive & negative 2D `offset()` (`r`, `delta`, `chamfer=true|false` via Minkowski sum/erosion duality), exact 2D booleans (`union`, `difference`, `intersection`), `projection(cut=true|false)`
- [x] Exact parallel iterative CSG booleans (`std::thread::scope` + zero-truncation iterative BSP with unshattered-polygon preservation & AABB polygon bypass): `union`, `difference`, `intersection` producing watertight, finite, outward-winding manifold meshes
- [x] Security & DoS hardening: strict project-root path confinement on `include`/`use`/`import`/`surface` (blocks `/etc/passwd`, `../` traversal & symlink escapes), cycle/recursion/loop/step limits (infinite C-style `for` cap, recursive closure depth cap), `$fn`/`$fa`/`$fs` upper-bound safety caps, `#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in library crates
- [x] Multi-format export parity: Binary & ASCII STL, Wavefront OBJ, Geomview OFF, 3MF (valid ZIP/XML archive with `<basematerials>` RGBA color preservation), 2D SVG, and 2D ASCII DXF + CLI flags (`-o`, repeatable ordered `-D`, `--export-format`, `--stats`, `--info`, `params --json`)
- [x] Live differential geometric gate against upstream `openscad` C++/CGAL oracle (`102/102` fixtures, AABB, signed volume, surface area, finite vertices, outward winding, manifold & Euler checks)
- [ ] Remaining advanced operations: PNG `surface()` heightmaps, AMF export

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
openscad-rs/
├── crates/
│   ├── openscad_rs-core/     # Pure Rust engine + Customizer parser + 82 unit & proptest suites
│   ├── openscad_rs-cli/      # Drop-in CLI binary (`openscad-rs`) + `params --json` subcommand
│   └── openscad_rs-parity/   # Differential oracle runner (host CLI / Docker), PARITY.md generator
├── parity/
│   ├── manifest.json          # 102-fixture registry, categories, tolerances
│   └── fixtures/              # Real inputs, twisted/scaled extrusions, offsets, hulls, Customizer, DXF/SVG/OFF/STL & DoS tests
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

# Extract OpenSCAD/Thingiverse Customizer parameters as structured JSON
cargo run --release -p openscad_rs-cli -- params input.scad --json

# Run full verification suite
cargo test --workspace
./scripts/verify-parity.sh
cargo run --release -p openscad_rs-parity -- verify --strict --live-oracle
```

## License

[MIT](./LICENSE)
