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

Verified side-by-side against **real upstream `openscad/openscad:latest` (OpenSCAD 2021.01, C++/CGAL)** across all **128/128 (100.0%)** differential parity fixtures (**120 individually verified LIVE against Docker C++/CGAL**, plus OBJ concave N-gon & adversarial security/DoS checks — comparing exact STL AABB min/max, signed volume, surface area, watertightness, outward winding, zero NaN/Inf vertices, Euler characteristic, 3D & 2D `minkowski()` with convex/non-convex decomposition, exact `projection(cut=true|false)` SVG/DXF cross-sections & silhouettes, full TrueType `text()` alignment/spacing/`ltr`/`rtl`/`ttb`/`btt` & `textmetrics()`, 2D booleans, positive & negative `offset()` with round/chamfer joins, twisted/non-uniformly scaled `linear_extrude` with holes, partial-angle & negative-X `rotate_extrude`, coplanar-merged 3D & 2D `hull()`, 3D STL/OFF/OBJ/3MF (STORE+DEFLATE+ZIP64) & 2D DXF/SVG imports, OBJ/OFF/3MF color/material exports, Customizer parameter metadata extraction, ordered `-D` overrides, and zip-bomb/path-confinement security rejections):

| Fixture | Triangles | `openscad-rs` (Rust) | `openscad` (C++/CGAL) | Speedup | Volume Parity |
|---|---:|---:|---:|---:|---|
| `13_difference_drilled_block` | 436 | 1.33 ms | 86.56 ms | **65.0x** | `3500.569` vs `3500.57` |
| `17_csg_mounting_plate` | 1,264 | 6.36 ms | 472.46 ms | **74.3x** | `13729.141` vs `13729.14` |
| `18_stress_grid_500_objects` | 6,000 | 1.15 ms | >10,000 ms (CGAL stall) | **>8,691x** | `32000.000` (exact) |
| `20_rotate_extrude_torus` | 256 | 0.02 ms | 41.45 ms | **1,884.1x** | `1498.294` vs `1498.30` |
| `45_stress_2000_objects_parallel_grid` | 24,000 | 3.15 ms | >10,000 ms (CGAL stall) | **>3,174x** | `63000.000` (exact) |
| `70_mech_pipe_elbow_chained_hull` | 3,924 | 104.79 ms | 3,263.70 ms | **31.1x** | `3692.138` vs `3692.14` |
| `83_extrude_twisted_hollow_helical_gear` | 2,490 | 1.73 ms | 228.20 ms | **132.0x** | `5825.089` vs `5825.09` |
| `100_mech_sbc_board_tray_standoffs_vents` | 5,314 | 63.28 ms | 1,814.40 ms | **28.7x** | `11406.047` vs `11406.06` |
| `101_mech_vase_mode_ribbed_cup` | 7,056 | 101.17 ms | 2,818.20 ms | **27.9x** | `4938.246` vs `4938.25` |
| `104_minkowski_rounded_pcb_enclosure_lip` | 2,238 | 30.29 ms | 832.70 ms | **27.5x** | `10675.422` vs `10675.42` |
| `105_minkowski_bevelled_mounting_plate` | 1,504 | 13.09 ms | 447.60 ms | **34.2x** | `5110.480` vs `5110.48` |
| `106_minkowski_nonconvex_l_bracket_fillet` | 336 | 4.25 ms | 339.80 ms | **79.9x** | `2677.844` vs `2677.84` |
| `108_projection_cut_stepped_z0_extruded` | 268 | 6.95 ms | 538.30 ms | **77.4x** | `516.304` vs `516.30` |
| `110_projection_shadow_rotated_bracket_3d` | 100 | 3.14 ms | 174.40 ms | **55.5x** | `417.041` vs `417.04` |
| `111_text_alignment_matrix_nameplate` | 302 | 2.06 ms | 124.00 ms | **60.2x** | `2961.656` vs `2961.64` |
| `112_text_directions_rtl_ttb_btt_tag` | 468 | 2.78 ms | 166.60 ms | **59.9x** | `3578.441` vs `3578.42` |
| `114_import_3mf_deflate_csg_drilled` | 476 | 2.75 ms | 128.70 ms | **46.8x** | `3658.254` vs `3658.25` |
| `115_import_3mf_multi_object_color_csg` | 664 | 4.89 ms | 279.60 ms | **57.2x** | `1444.558` vs `1444.56` |
| `119_mech_flanged_pillow_block_bearing` | 3,184 | 32.26 ms | 634.80 ms | **19.7x** | `15404.995` vs `15405.01` |
| `120_mech_parametric_heatsink_fin_array` | 2,286 | 19.21 ms | 851.80 ms | **44.3x** | `15965.460` vs `15965.46` |
| `121_mech_stepped_shaft_coupler_keyway` | 4,794 | 52.48 ms | 1,066.90 ms | **20.3x** | `10752.919` vs `10752.94` |
| `123_mech_ergonomic_knurled_knob` | 3,342 | 35.70 ms | 1,223.60 ms | **34.3x** | `8229.183` vs `8229.18` |
| `124_minkowski_rounded_bezel_aperture` | 252 | 2.10 ms | 128.40 ms | **61.2x** | `4750.231` vs `4750.23` |
| `126_text_vertical_gauge_scale_ttb` | 510 | 3.42 ms | 272.40 ms | **79.8x** | `2392.532` vs `2392.53` |
| `127_import_3mf_flanged_collar_csg` | 2,332 | 18.23 ms | 693.90 ms | **38.1x** | `2341.003` vs `2341.00` |
| `128_mech_dovetail_slide_rail_carriage` | 1,988 | 17.39 ms | 692.80 ms | **39.8x** | `7562.370` vs `7562.37` |
| **All 128 fixtures (`bench` head-to-head)** | **163,122** | **835.53 ms** | **69,331.45 ms** | **83.0x** | **128/128 PASS (100.0%)** |

---

## Parity & Stability Verification Harness

Every feature in this repository is gated by a **differential parity harness** (`crates/openscad_rs-parity`) and **property-based stability tests** (`proptest`, 95 tests across workspace — verified at `PROPTEST_CASES=1000` — covering `.scad`, `.stl`, `.obj`, `.off`, `.3mf` STORE/DEFLATE/ZIP64, `.dxf`, `.svg`, Customizer metadata, `-D` CLI override fuzzing, 3D `minkowski()` cube+sphere & non-convex fillets, `projection(cut=true|false)` slices & silhouettes, full `text()` alignments/spacing/directions, twisted hollow extrusions, partial/negative-X revolutions, positive/negative `offset()`, concave polyhedra, deep convex BSP booleans, zip-bomb guards, and path-confinement invariants):

- **Oracle:** Official `openscad` CLI or Docker (`openscad/openscad:latest`) comparing compiled STL/SVG outputs (bounding box, signed volume, surface area, watertightness, outward winding, finite vertices, manifold Euler invariants, and exact AST/expression evaluation)
- **Modes:**
  - `cargo run -p openscad_rs-parity -- verify` — runs the Rust engine against all 128 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p openscad_rs-parity -- verify --live-oracle` — runs both upstream `openscad` (host CLI or `openscad/openscad:latest` Docker image) and `openscad-rs` side-by-side and diffs geometry + latency directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, unit tests, `proptest` fuzzing, parity harness, release build).
  - `./scripts/bench.sh` — reproducible throughput and head-to-head upstream benchmark.

### Parity Matrix Targets

- [x] Full `.scad` lexer, parser, and evaluator: variables, functions, anonymous function literals & lexical closures (`function(x, y) ...`, currying, self/mutual recursion, higher-order `map`/`filter`/`fold`, lexical shadowing), modules, `$children` & `children(index / [start:end])`, `$preview`, `$parent_modules` & `parent_module(n)`, `for`/`intersection_for`/`if`/`let` statements & expressions, full list comprehensions (`let`, `each`, nested `for`, C-style `for (init; cond; update)`, `if`/`else`), `include`/`use` (with strict path confinement, depth cap & cycle guard), `echo`/`assert`, `rands()` (exact MT19937 parity), `textmetrics()` object metrics & `.field`/`["field"]` access, `is_undef`/`is_bool`/`is_num`/`is_string`/`is_list`/`is_function`/`is_object`, `version()`/`version_num()`, `lookup`/`search`/`norm`/`cross`/`concat`/`str`/`chr`/`ord`/`min`/`max`, string indexing, `$fn`/`$fa`/`$fs` (with DoS safety cap), ordered typed CLI `-D` overrides
- [x] OpenSCAD / Thingiverse Customizer metadata extractor (`openscad-rs params <file.scad> --json`): tabs (`/* [Dimensions] */`, `/* [Hidden] */`, `/* [Global] */`), slider ranges (`// [10:5:100]`, `// [0:100]`), spinbox steps (`// [0.5]`), unlabeled & labeled dropdowns (`// [round, hex, square]`, `// [0:Small, 1:Medium, 2:Large]`), max string lengths (`// 16`), vector ranges, and multi-line tooltips
- [x] 3D primitives (`cube`, `sphere`, `cylinder`, concave N-gon `polyhedron` with ear-clipping & per-component outward winding repair, `surface(file="heightmap.dat")`, `import("*.stl" | "*.off" | "*.obj" | "*.3mf")` with concave N-gon OBJ ear-clipping and pure-Rust OPC ZIP/DEFLATE/ZIP64 3MF parser with `<components>`/`transform`/`<basematerials>`) & 2D primitives (`square`, `circle`, `polygon`, TrueType `text()` & `textmetrics()` via `ttf-parser` with full `halign`/`valign`/`spacing`/`direction`=`ltr`/`rtl`/`ttb`/`btt` FreeType/HarfBuzz parity, ASCII DXF `import("*.dxf")` with `LINE`/`LWPOLYLINE`/`POLYLINE`/`CIRCLE`/`ARC`/`RECT` contour chaining, SVG `import("*.svg")` with `<rect>`/`<circle>`/`<ellipse>`/`<polygon>`/`<polyline>`/`<path d="M L H V C S Q T A Z">`) + exact `linear_extrude` (multi-slice twist, non-uniform `scale=[sx, sy]`, inner polygon holes, exact CGAL helical diagonal ruling) & `rotate_extrude` (full 360° & partial angles `90°`/`180°`/`270°` with watertight caps, hollow annular profiles, axis-touching & negative-X profiles)
- [x] Transforms & 2D/3D operators: `translate`, `rotate`, `scale`, `resize` (`auto=true`/`[...]` exact min-scale parity), `mirror` (exact triangle winding flip), `multmatrix`, `color`, `render`, 3D `hull` (pure-Rust Quickhull with conflict-list acceleration, coplanar face merging & manifold `chi == 2` check) & 2D `hull` (Andrew's Monotone Chain on multi-polygon/circle/square clusters), 3D & 2D `minkowski()` (convex sum + 3D reflex-plane BSP & 2D Hertel-Mehlhorn non-convex decomposition + union distribution), exact self-intersection-free positive & negative 2D `offset()` (`r`, `delta`, `chamfer=true|false` via Minkowski sum/erosion duality), exact 2D booleans (`union`, `difference`, `intersection`), `projection(cut=true|false)` (exact `z=0` coplanar/stepped cross-sections & edge-normalized XY orthographic silhouettes exported to SVG & DXF)
- [x] Exact parallel iterative CSG booleans (`std::thread::scope` + zero-truncation iterative BSP with unshattered-polygon preservation & AABB polygon bypass): `union`, `difference`, `intersection` producing watertight, finite, outward-winding manifold meshes
- [x] Security & DoS hardening: strict project-root path confinement on `include`/`use`/`import`/`surface` (blocks `/etc/passwd`, `../` traversal & symlink escapes), 3MF ZIP/OPC zip-bomb guards (streaming DEFLATE cap, compression-ratio cap, CRC32 verification & internal ZIP `../` traversal rejection), cycle/recursion/loop/step limits (infinite C-style `for` cap, recursive closure depth cap), `$fn`/`$fa`/`$fs` upper-bound safety caps, `#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in library crates
- [x] Multi-format export parity: Binary & ASCII STL, Wavefront OBJ, Geomview OFF, 3MF (valid ZIP/XML archive with `<basematerials>` RGBA color preservation & `import_3mf()` round-trip verification), 2D SVG, and 2D ASCII DXF + CLI flags (`-o`, repeatable ordered `-D`, `--export-format`, `--stats`, `--info`, `params --json`)
- [x] Live differential geometric gate against upstream `openscad` C++/CGAL oracle (`128/128` fixtures, `120` individually verified LIVE against Docker C++/CGAL, AABB, signed volume, surface area, finite vertices, outward winding, manifold & Euler checks)
- [ ] Remaining advanced operations: PNG `surface()` heightmaps, AMF export

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
openscad-rs/
├── crates/
│   ├── openscad_rs-core/     # Pure Rust engine + Customizer parser + 91 unit & proptest suites
│   ├── openscad_rs-cli/      # Drop-in CLI binary (`openscad-rs`) + `params --json` subcommand
│   └── openscad_rs-parity/   # Differential oracle runner (host CLI / Docker), PARITY.md generator
├── parity/
│   ├── manifest.json          # 128-fixture registry, categories, tolerances
│   └── fixtures/              # Real inputs, minkowski fillets, projections, text layouts, 3MF/OBJ/DXF/SVG/OFF/STL, mechanical & DoS tests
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
