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

Verified side-by-side against **real upstream `openscad/openscad:latest` (OpenSCAD 2021.01, C++/CGAL)** across all **161/161 (100.0%)** differential parity fixtures (**151 individually verified LIVE against Docker C++/CGAL**, plus `roof()` straight-skeleton extrusion, OBJ concave N-gon & adversarial security/DoS checks — comparing exact STL AABB min/max, signed volume, surface area, watertightness, 2-manifoldness & Euler-Poincaré genus `V - E + F = 2(1 - g)`, outward winding, zero NaN/Inf vertices, deterministic `rayon` parallel multi-body/lattice evaluation, `roof()` 45° pitched skeleton extrusion, 3D & 2D `minkowski()` with convex/non-convex decomposition, exact `projection(cut=true|false)` SVG/DXF cross-sections & silhouettes, full TrueType `text()` alignment/spacing/`ltr`/`rtl`/`ttb`/`btt` & `textmetrics()`, 2D booleans, positive & negative `offset()` with round/chamfer joins, twisted/non-uniformly scaled `linear_extrude` with holes, partial-angle & negative-X `rotate_extrude`, coplanar-merged 3D & 2D `hull()`, complete 4-format STL/OBJ/OFF/3MF (STORE+DEFLATE+ZIP64+COFF N-gon) round-trip & 2D DXF/SVG imports, Customizer parameter metadata extraction, ordered `-D` overrides, and zip-bomb/path-confinement security rejections):

| Fixture | Triangles | `openscad-rs` (Rust) | `openscad` (C++/CGAL) | Speedup | Volume Parity |
|---|---:|---:|---:|---:|---|
| `13_difference_drilled_block` | 436 | 2.75 ms | 167.30 ms | **60.9x** | `3500.569` vs `3500.57` |
| `17_csg_mounting_plate` | 1,264 | 10.77 ms | 527.40 ms | **49.0x** | `13729.141` vs `13729.14` |
| `18_stress_grid_500_objects` | 6,000 | 1.88 ms | >10,000 ms (CGAL stall) | **>5,318x** | `32000.000` (exact) |
| `20_rotate_extrude_torus` | 256 | 0.20 ms | 69.12 ms | **350.8x** | `1498.294` vs `1498.30` |
| `34_stress_grid_2000_objects` | 24,000 | 3.86 ms | >10,000 ms (CGAL stall) | **>2,598x** | `54000.000` (exact) |
| `45_stress_2000_objects_parallel_grid` | 24,000 | 8.77 ms | >10,000 ms (CGAL stall) | **>1,140x** | `63000.000` (exact) |
| `104_minkowski_rounded_pcb_enclosure_lip` | 2,238 | 55.64 ms | 836.16 ms | **15.0x** | `10675.422` vs `10675.42` |
| `106_minkowski_nonconvex_l_bracket_fillet` | 336 | 6.11 ms | 350.74 ms | **57.4x** | `2677.844` vs `2677.84` |
| `128_mech_dovetail_slide_rail_carriage` | 1,988 | 32.16 ms | 646.77 ms | **20.1x** | `7562.370` vs `7562.37` |
| `129_mech_planetary_gearset` | 7,974 | 117.28 ms | 1,334.20 ms | **11.4x** | `4047.921` vs `4047.92` |
| `130_mech_bevelled_electronics_housing` | 1,818 | 34.21 ms | 868.22 ms | **25.4x** | `17241.489` vs `17241.49` |
| `131_mech_tslot_2020_extrusion_profile` | 240 | 0.49 ms | 30.99 ms | **63.0x** | `13333.761` vs `13333.77` |
| `132_mech_2020_corner_gusset_bracket` | 810 | 7.65 ms | 228.24 ms | **29.8x** | `4839.943` vs `4839.94` |
| `133_mech_articulated_ball_socket_link` | 7,704 | 316.40 ms | 2,762.43 ms | **8.7x** | `2361.327` vs `2361.37` |
| `134_mech_parametric_funnel_with_handle` | 1,540 | 13.37 ms | 581.03 ms | **43.5x** | `5479.743` vs `5479.74` |
| `135_mech_ribbed_cooling_fan_shroud` | 5,174 | 72.81 ms | 1,130.05 ms | **15.5x** | `7977.527` vs `7977.50` |
| `136_mech_multi_bay_battery_holder` | 3,710 | 57.90 ms | 925.53 ms | **16.0x** | `17291.732` vs `17291.72` |
| `137_mech_slotted_optical_encoder_wheel` | 3,648 | 47.11 ms | 1,024.44 ms | **21.7x** | `4035.668` vs `4035.67` |
| `138_mech_spiral_torsion_spring` | 5,422 | 146.72 ms | 8,409.34 ms | **57.3x** | `1219.698` vs `1219.70` |
| `139_mech_bookshelf_l_bracket_gussets` | 2,200 | 27.71 ms | 1,480.63 ms | **53.4x** | `22353.175` vs `22353.18` |
| `140_mech_multi_tier_stepped_pulley` | 1,480 | 22.68 ms | 540.17 ms | **23.8x** | `21123.961` vs `21123.97` |
| `141_mech_cable_gland_nut` | 1,704 | 17.94 ms | 642.53 ms | **35.8x** | `3983.124` vs `3983.11` |
| `142_mech_flanged_pipe_tee_joint` | 13,726 | 211.96 ms | 3,459.70 ms | **16.3x** | `13049.844` vs `13049.86` |
| `143_arch_hex_grid_acoustic_diffuser` | 4,892 | 90.44 ms | 1,812.10 ms | **20.0x** | `24523.804` vs `24523.73` |
| `144_stress_1000_cell_parallel_lattice` | 12,000 | 5.71 ms | >10,000 ms (CGAL stall) | **>1,752x** | `8000.000` (exact) |
| `146_import_off_coff_ngon_4format_csg` | 1,492 | 18.02 ms | 383.23 ms | **21.3x** | `2236.322` vs `2236.32` |
| `147_import_3mf_gear_hub_4format_csg` | 2,518 | 29.41 ms | 832.30 ms | **28.3x** | `3413.303` vs `3413.32` |
| `150_mech_nema17_stepper_mount_plate` | 2,398 | 30.80 ms | 982.41 ms | **31.9x** | `16230.732` vs `16230.73` |
| `152_mech_din_rail_mounting_clip` | 478 | 3.55 ms | 246.62 ms | **69.4x** | `3661.379` vs `3661.38` |
| `159_mech_pcb_edge_card_guide_rail` | 330 | 1.85 ms | 168.06 ms | **90.7x** | `4153.295` vs `4153.30` |
| `161_mech_hex_socket_flange_coupling` | 8,404 | 138.12 ms | 2,220.53 ms | **16.1x** | `13116.047` vs `13116.06` |
| **All 161 fixtures (`verify --live-oracle`)** | **281,332** | **3,811.73 ms** | **141,075.75 ms** | **37.0x** | **161/161 PASS (100.0%)** |
| **All 161 fixtures (`bench` head-to-head)** | **281,332** | **4,354.33 ms** | **173,681.23 ms** | **39.9x** | **161/161 PASS (100.0%)** |

---

## Parity & Stability Verification Harness

Every feature in this repository is gated by a **differential parity harness** (`crates/openscad_rs-parity`) and **property-based stability tests** (`proptest`, 102 tests across workspace — verified at `PROPTEST_CASES=1000` — covering `.scad`, `.stl`, `.obj`, `.off`/`COFF`, `.3mf` STORE/DEFLATE/ZIP64, `.dxf`, `.svg`, Customizer metadata, `-D` CLI override fuzzing, deterministic `rayon` parallel grids, `roof()` straight-skeleton extrusion, strict `heal_mesh()` self-healing & Euler-Poincaré genus invariants, 3D `minkowski()` cube+sphere & non-convex fillets, `projection(cut=true|false)` slices & silhouettes, full `text()` alignments/spacing/directions, twisted hollow extrusions, partial/negative-X revolutions, positive/negative `offset()`, concave polyhedra, deep convex BSP booleans, zip-bomb guards, and path-confinement invariants):

- **Oracle:** Official `openscad` CLI or Docker (`openscad/openscad:latest`) comparing compiled STL/SVG outputs (bounding box, signed volume, surface area, watertightness, 2-manifoldness, outward winding, finite vertices, Euler-Poincaré genus invariants `V - E + F = 2(1 - g)`, and exact AST/expression evaluation)
- **Modes:**
  - `cargo run -p openscad_rs-parity -- verify` — runs the Rust engine against all 161 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p openscad_rs-parity -- verify --live-oracle` — runs both upstream `openscad` (host CLI or `openscad/openscad:latest` Docker image) and `openscad-rs` side-by-side and diffs geometry + latency directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, unit tests, `proptest` fuzzing, parity harness, release build).
  - `./scripts/bench.sh` — reproducible throughput and head-to-head upstream benchmark.

### Parity Matrix Targets

- [x] Full `.scad` lexer, parser, and evaluator: variables, functions, anonymous function literals & lexical closures (`function(x, y) ...`, currying, self/mutual recursion, higher-order `map`/`filter`/`fold`, lexical shadowing), modules, `$children` & `children(index / [start:end])`, `$preview`, `$parent_modules` & `parent_module(n)`, `for`/`intersection_for`/`if`/`let` statements & expressions, full list comprehensions (`let`, `each`, nested `for`, C-style `for (init; cond; update)`, `if`/`else`), `include`/`use` (with strict path confinement, depth cap & cycle guard), `echo`/`assert`, `rands()` (exact MT19937 parity), `textmetrics()` object metrics & `.field`/`["field"]` access, `is_undef`/`is_bool`/`is_num`/`is_string`/`is_list`/`is_function`/`is_object`, `version()`/`version_num()`, `lookup`/`search`/`norm`/`cross`/`concat`/`str`/`chr`/`ord`/`min`/`max`, string indexing, `$fn`/`$fa`/`$fs` (with DoS safety cap), ordered typed CLI `-D` overrides
- [x] OpenSCAD / Thingiverse Customizer metadata extractor (`openscad-rs params <file.scad> --json`): tabs (`/* [Dimensions] */`, `/* [Hidden] */`, `/* [Global] */`), slider ranges (`// [10:5:100]`, `// [0:100]`), spinbox steps (`// [0.5]`), unlabeled & labeled dropdowns (`// [round, hex, square]`, `// [0:Small, 1:Medium, 2:Large]`), max string lengths (`// 16`), vector ranges, and multi-line tooltips
- [x] 3D primitives (`cube`, `sphere`, `cylinder`, concave N-gon `polyhedron` with ear-clipping & per-component outward winding repair, `surface(file="heightmap.dat")`, `import("*.stl" | "*.off" | "*.obj" | "*.3mf")` with concave N-gon OBJ/OFF/COFF ear-clipping, OFF per-face RGBA colors, and pure-Rust OPC ZIP/DEFLATE/ZIP64 3MF parser with `<components>`/`transform`/`<basematerials>`) & 2D primitives (`square`, `circle`, `polygon`, TrueType `text()` & `textmetrics()` via `ttf-parser` with full `halign`/`valign`/`spacing`/`direction`=`ltr`/`rtl`/`ttb`/`btt` FreeType/HarfBuzz parity, ASCII DXF `import("*.dxf")` with `LINE`/`LWPOLYLINE`/`POLYLINE`/`CIRCLE`/`ARC`/`RECT` contour chaining, SVG `import("*.svg")` with `<rect>`/`<circle>`/`<ellipse>`/`<polygon>`/`<polyline>`/`<path d="M L H V C S Q T A Z">`) + exact `linear_extrude` (multi-slice twist, non-uniform `scale=[sx, sy]`, inner polygon holes, exact CGAL helical diagonal ruling), `rotate_extrude` (full 360° & partial angles `90°`/`180°`/`270°` with watertight caps, hollow annular profiles, axis-touching & negative-X profiles), and `roof(method="voronoi"|"straight")` (45° constant-slope straight-skeleton pitched extrusion for convex, concave L/T, and hollow genus-1 2D polygons)
- [x] Transforms & 2D/3D operators: `translate`, `rotate`, `scale`, `resize` (`auto=true`/`[...]` exact min-scale parity), `mirror` (exact triangle winding flip), `multmatrix`, `color`, `render`, 3D `hull` (pure-Rust Quickhull with conflict-list acceleration, coplanar face merging & manifold `chi == 2` check) & 2D `hull` (Andrew's Monotone Chain on multi-polygon/circle/square clusters), 3D & 2D `minkowski()` (convex sum + 3D reflex-plane BSP & 2D Hertel-Mehlhorn non-convex decomposition + union distribution), exact self-intersection-free positive & negative 2D `offset()` (`r`, `delta`, `chamfer=true|false` via Minkowski sum/erosion duality), exact 2D booleans (`union`, `difference`, `intersection`), `projection(cut=true|false)` (exact `z=0` coplanar/stepped cross-sections & edge-normalized XY orthographic silhouettes exported to SVG & DXF)
- [x] Deterministic `rayon` parallel multi-body evaluation & iterative CSG booleans (work-stealing parallel `for`/grid loops, parallel independent union/group children, parallel BSP construction/clipping & balanced binary-tree cluster reduction, strict `heal_mesh()` self-healing & 2-manifold/Euler-Poincaré genus verification `V - E + F = 2(1 - g)`): `union`, `difference`, `intersection` producing byte-deterministic, watertight, finite, outward-winding 2-manifold meshes
- [x] Security & DoS hardening: strict project-root path confinement on `include`/`use`/`import`/`surface` (blocks `/etc/passwd`, `../` traversal & symlink escapes), 3MF ZIP/OPC zip-bomb guards (streaming DEFLATE cap, compression-ratio cap, CRC32 verification & internal ZIP `../` traversal rejection), OFF/OBJ vertex/face/file-size caps, cycle/recursion/loop/step limits (infinite C-style `for` cap, recursive closure depth cap), `$fn`/`$fa`/`$fs` upper-bound safety caps, `#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in library crates
- [x] Complete 4-format 3D round-trip & 2D export parity: Binary & ASCII STL, Wavefront OBJ, Geomview OFF/COFF, 3MF (valid ZIP/XML archive with `<basematerials>` RGBA color preservation & verified 4-format round-trip volume/watertightness/Euler preservation), 2D SVG, and 2D ASCII DXF + CLI flags (`-o`, repeatable ordered `-D`, `--export-format`, `--stats`, `--info`, `params --json`)
- [x] Live differential geometric gate against upstream `openscad` C++/CGAL oracle (`161/161` fixtures, `151` individually verified LIVE against Docker C++/CGAL, AABB, signed volume, surface area, finite vertices, outward winding, 2-manifold & Euler-Poincaré genus checks)
- [ ] Remaining advanced operations: PNG `surface()` heightmaps, AMF export

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
openscad-rs/
├── crates/
│   ├── openscad_rs-core/     # Pure Rust engine + Customizer parser + 98 unit & proptest suites
│   ├── openscad_rs-cli/      # Drop-in CLI binary (`openscad-rs`) + `params --json` subcommand
│   └── openscad_rs-parity/   # Differential oracle runner (host CLI / Docker), PARITY.md generator
├── parity/
│   ├── manifest.json          # 161-fixture registry, categories, tolerances
│   └── fixtures/              # Real inputs, roof(), minkowski fillets, projections, text layouts, 4-format STL/OBJ/OFF/3MF, DXF/SVG, mechanical & DoS tests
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
