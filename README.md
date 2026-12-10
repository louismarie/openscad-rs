# openscad-rs

> **Independent clean-room Rust reimplementation targeting compatibility with openscad/openscad (C++/CGAL).**
> Not affiliated with or endorsed by the upstream project or trademark holders.

Parallel pure-Rust `.scad` compiler, BVH-accelerated CSG mesh engine, headless 3D PNG preview & 4-view orthographic+isometric contact-sheet renderer (zero GPU / zero X11), 3D-printability preflight analyzer (`check-print`), parametric assembly BOM (`info --json`), live file watcher, and Customizer metadata extractor compatible with OpenSCAD scripts (`#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in library code, 100% deterministic outputs).
**Why:** OpenSCAD CSG rendering stalls on complex parametric models, multi-hole boolean differences, loops, and high-`$fn` meshes — and headless Linux CI/servers require `xvfb-run` + Mesa OpenGL just to render a PNG preview thumbnail.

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

Verified side-by-side against **real upstream `openscad/openscad:latest` (OpenSCAD 2021.01, C++/CGAL)** across all **214/214 (100.0%)** differential parity fixtures (**204 individually verified LIVE against Docker C++/CGAL**, plus `roof()` straight-skeleton extrusion, OBJ concave N-gon & adversarial security/DoS checks — comparing exact STL AABB min/max, signed volume, surface area, watertightness, 2-manifoldness & Euler-Poincaré genus `V - E + F = 2(1 - g)`, outward winding, zero NaN/Inf vertices, **3D-printability preflight (`check-print`)** with BVH raycast wall-thickness checks, overhang angle/area detection, floating island detection, `220×220×250` / `256×256×256` build-plate fit & `PLA`/`PETG`/`ABS`/`TPU` filament mass/cost estimates in **`12.85 ms/check`**, **parametric assembly BOM (`info --json`)**, **pure-Rust headless 800×600 PNG rendering in `10.81 ms/frame`** and **2×2 4-view Front/Top/Right/Iso contact sheets (`preview --sheet`) in `7.44 ms/sheet`** with Phong/Flat/Wireframe shading, `color()` RGBA alpha blending, and OpenSCAD `--camera`/`--imgsize`/`--projection` compatibility, **BVH-accelerated CSG booleans** with gap-plane pre-splitting and spatial T-junction resolution, deterministic `rayon` parallel multi-body/lattice evaluation, `roof()` 45° pitched skeleton extrusion, 3D & 2D `minkowski()` with convex/non-convex decomposition, exact `projection(cut=true|false)` SVG/DXF cross-sections & silhouettes, full TrueType `text()` alignment/spacing/`ltr`/`rtl`/`ttb`/`btt` & `textmetrics()`, 2D booleans, positive & negative `offset()` with round/chamfer joins, twisted/non-uniformly scaled `linear_extrude` with holes, partial-angle & negative-X `rotate_extrude`, coplanar-merged 3D & 2D `hull()`, complete 4-format STL/OBJ/OFF/3MF (STORE+DEFLATE+ZIP64+COFF N-gon) round-trip & 2D DXF/SVG imports, Customizer parameter metadata extraction, live incremental `watch` mode, ordered `-D` overrides, and zip-bomb/path-confinement security rejections):

| Fixture | Triangles | `openscad-rs` (Rust) | `openscad` (C++/CGAL) | Speedup | Volume Parity |
|---|---:|---:|---:|---:|---|
| `13_difference_drilled_block` | 436 | 1.53 ms | 87.80 ms | **57.2x** | `3500.569` vs `3500.57` |
| `17_csg_mounting_plate` | 1,284 | 9.44 ms | 338.51 ms | **35.9x** | `13729.141` vs `13729.14` |
| `18_stress_grid_500_objects` | 6,000 | 4.57 ms | >10,000 ms (CGAL stall) | **>2,191.6x** | `32000.000` (exact) |
| `20_rotate_extrude_torus` | 256 | 0.04 ms | 33.74 ms | **911.8x** | `1498.294` vs `1498.30` |
| `34_stress_grid_2000_objects` | 24,000 | 6.59 ms | >10,000 ms (CGAL stall) | **>1,522.0x** | `54000.000` (exact) |
| `45_stress_2000_objects_parallel_grid` | 24,000 | 3.29 ms | >10,000 ms (CGAL stall) | **>3,042.8x** | `63000.000` (exact) |
| `104_minkowski_rounded_pcb_enclosure_lip` | 1,990 | 28.62 ms | 943.78 ms | **33.0x** | `10675.422` vs `10675.42` |
| `129_mech_planetary_gearset` | 7,974 | 67.18 ms | 2,183.70 ms | **32.5x** | `4047.921` vs `4047.92` |
| `138_mech_spiral_torsion_spring` | 5,422 | 88.66 ms | 8,132.91 ms | **91.7x** | `1219.698` vs `1219.70` |
| `142_mech_flanged_pipe_tee_joint` | 10,000 | 49.51 ms | 2,118.49 ms | **42.8x** | `13049.844` vs `13049.86` |
| `144_stress_1000_cell_parallel_lattice` | 12,000 | 1.92 ms | >10,000 ms (CGAL stall) | **>5,223.9x** | `8000.000` (exact) |
| `162_mech_perforated_100_hole_pcb_plate` | 17,056 | 61.02 ms | 9,771.58 ms | **160.2x** | `43600.000` vs `43600.06` |
| `163_mech_parametric_helical_worm_gear` | 7,430 | 85.42 ms | 2,028.02 ms | **23.7x** | `5714.876` vs `5714.86` |
| `164_mech_gopro_3prong_camera_mount` | 4,178 | 20.16 ms | 1,157.02 ms | **57.4x** | `5290.008` vs `5290.01` |
| `165_mech_v_belt_double_pulley` | 1,636 | 8.51 ms | 519.31 ms | **61.0x** | `24210.066` vs `24210.03` |
| `166_mech_four_bolt_flange_adapter` | 4,300 | 21.79 ms | 1,044.50 ms | **47.9x** | `14954.208` vs `14954.21` |
| `167_mech_dovetail_rail_clamp` | 1,460 | 12.80 ms | 203.89 ms | **15.9x** | `11310.711` vs `11310.72` |
| `168_mech_battery_box_sliding_lid` | 770 | 8.51 ms | 123.91 ms | **14.6x** | `13507.700` vs `13507.70` |
| `169_mech_608_bearing_wheel_hub` | 5,972 | 35.52 ms | 913.86 ms | **25.7x** | `15931.240` vs `15931.24` |
| `170_mech_slotted_screwdriver_handle` | 1,586 | 8.21 ms | 753.94 ms | **91.8x** | `20390.251` vs `20390.24` |
| `171_mech_desk_cable_organizer` | 2,306 | 9.19 ms | 916.89 ms | **99.7x** | `16247.860` vs `16247.84` |
| `172_mech_din_rail_terminal_mount` | 3,100 | 23.52 ms | 695.77 ms | **29.6x** | `19809.868` vs `19809.87` |
| `173_math_twisted_mobius_ribbon_loft` | 7,670 | 34.20 ms | 819.70 ms | **24.0x** | `6107.840` vs `6107.83` |
| `174_arch_hollow_vaulted_archway` | 708 | 4.10 ms | 234.79 ms | **57.3x** | `23770.495` vs `23770.50` |
| `175_mech_parametric_hex_wrench_holder` | 1,388 | 7.80 ms | 387.91 ms | **49.7x** | `24399.515` vs `24399.52` |
| `176_mech_honeycomb_vent_plate_bvh` | 4,076 | 13.39 ms | 1,877.59 ms | **140.2x** | `16319.725` vs `16319.73` |
| `177_mech_nema23_motor_spacer_plate` | 2,904 | 10.05 ms | 732.98 ms | **73.0x** | `15384.805` vs `15384.78` |
| `178_mech_linear_bearing_pillow_block` | 1,916 | 7.44 ms | 478.87 ms | **64.4x** | `15881.104` vs `15881.13` |
| `179_mech_universal_joint_yoke` | 2,194 | 12.54 ms | 453.07 ms | **36.1x** | `6694.231` vs `6694.23` |
| `180_mech_extruder_filament_guide` | 2,440 | 19.46 ms | 819.63 ms | **42.1x** | `9222.342` vs `9222.35` |
| `181_mech_knurled_thumbwheel_knob` | 3,838 | 20.60 ms | 2,124.45 ms | **103.1x** | `8501.762` vs `8501.77` |
| `182_mech_pcb_standoff_enclosure_tray` | 2,042 | 9.58 ms | 977.81 ms | **102.0x** | `18088.717` vs `18088.72` |
| `183_preview_png_default_auto_camera` | 2,358 | 8.42 ms | 630.99 ms | **74.9x** | `10145.632` vs `10145.63` + 800×600 PNG |
| `184_preview_png_custom_camera_ortho` | 2,928 | 10.21 ms | 822.02 ms | **80.5x** | `7305.071` vs `7305.06` + ortho PNG |
| `185_preview_png_colored_assembly` | 760 | 1.08 ms | 424.82 ms | **393.4x** | `6318.928` vs `6318.97` + RGBA PNG |
| `186_preview_png_wireframe_edges` | 806 | 2.90 ms | 274.30 ms | **94.7x** | `5974.347` vs `5974.34` + edges PNG |
| `187_mech_rackmount_ear_bracket` | 2,266 | 13.77 ms | 777.80 ms | **56.5x** | `13841.062` vs `13841.07` |
| `188_mech_sbc_din_enclosure_case` | 2,494 | 24.86 ms | 2,383.60 ms | **95.9x** | `27318.125` vs `27318.12` |
| `189_mech_helical_cooling_fan_impeller` | 6,782 | 59.48 ms | 1,415.70 ms | **23.8x** | `6507.978` vs `6507.98` |
| `190_mech_flexible_helical_shaft_coupling` | 5,206 | 65.20 ms | 669.20 ms | **10.3x** | `12777.884` vs `12777.87` |
| `191_mech_dovetail_camera_rail` | 1,632 | 15.35 ms | 326.40 ms | **21.3x** | `22590.087` vs `22590.09` |
| `192_mech_gridfinity_storage_bin` | 832 | 9.84 ms | 317.30 ms | **32.2x** | `35795.229` vs `35795.23` |
| `193_mech_threadless_leadscrew_nut` | 2,728 | 28.08 ms | 1,035.80 ms | **36.9x** | `12838.229` vs `12838.21` |
| `194_mech_split_shaft_collar` | 2,426 | 22.19 ms | 463.80 ms | **20.9x** | `7463.496` vs `7463.49` |
| `195_mech_cable_drag_chain_segment` | 2,610 | 27.93 ms | 356.60 ms | **12.8x** | `4549.596` vs `4549.59` |
| `196_mech_precision_caliper_holder` | 1,426 | 12.74 ms | 490.20 ms | **38.5x** | `23590.752` vs `23590.76` |
| `197_mech_pcb_vise_jaw` | 1,030 | 6.84 ms | 526.10 ms | **76.9x** | `41778.862` vs `41778.87` |
| `198_mech_tripod_quick_release_plate` | 1,602 | 35.66 ms | 553.00 ms | **15.5x** | `14361.222` vs `14361.22` |
| `199_mech_nema17_right_angle_bracket` | 1,812 | 10.36 ms | 765.10 ms | **73.9x** | `20449.540` vs `20449.55` |
| `200_mech_gt2_idler_pulley_flanged` | 864 | 0.09 ms | 96.30 ms | **1,024.1x** | `2827.687` vs `2827.69` |
| `202_mech_hose_barb_reducer_fitting` | 2,576 | 20.43 ms | 2,364.20 ms | **115.7x** | `3355.210` vs `3355.20` |
| `203_mech_ergonomic_star_knob_m6` | 2,492 | 16.21 ms | 1,444.60 ms | **89.1x** | `16680.196` vs `16680.20` |
| `208_mech_cnc_dust_shoe_collar` | 4,262 | 36.46 ms | 1,041.70 ms | **28.6x** | `35293.379` vs `35293.29` |
| `209_check_print_clean_printable_bracket` | 566 | 2.72 ms | 136.10 ms | **50.1x** | `23726.193` vs `23726.22` + `check-print` PASS |
| `210_check_print_overhang_cantilever` | 288 | 1.28 ms | 109.30 ms | **85.4x** | `13213.754` vs `13213.75` + `14.0%` overhang |
| `211_check_print_floating_island` | 84 | 0.06 ms | 68.50 ms | **1,244.6x** | `5604.309` vs `5604.31` + `1` floating island |
| `212_check_print_thin_wall_shell` | 48 | 0.24 ms | 48.20 ms | **200.9x** | `875.975` vs `875.97` + `0.45 mm` thin wall |
| `213_preview_sheet_4view_engineering_part` | 2,064 | 11.40 ms | 459.10 ms | **40.3x** | `17343.910` vs `17343.91` + 4-view sheet PNG |
| `214_preview_sheet_4view_colored_assembly` | 1,568 | 7.37 ms | 697.10 ms | **94.5x** | `16260.051` vs `16260.05` + 4-view + 3-part BOM |
| **Headless 800×600 PNG Preview (`bench`)** | **2,028** | **10.81 ms/frame** | requires `xvfb-run` + Mesa OpenGL | **Zero GPU/X11** | **42.7 KB PNG, 20.6% cov, 94 shaded colors** |
| **Headless 4-View Contact Sheet (`bench`)** | **2,028** | **7.44 ms/sheet** | requires `xvfb-run` + 4 renders | **Zero GPU/X11** | **38.8 KB 2×2 Front/Top/Right/Iso PNG, 89 cols** |
| **3D-Printability `check-print` (`bench`)** | **2,028** | **12.85 ms/check** | N/A (external slicer) | **Built-in** | **Watertight + BVH wall + overhang + filament** |
| **All 214 fixtures (`verify --live-oracle`)** | **406,606** | **2,825.03 ms** | **194,707.61 ms** | **68.9x** | **214/214 PASS (100.0%, 204 live CGAL)** |
| **All 214 fixtures (`bench` head-to-head)** | **406,606** | **3,501.12 ms** | **166,132.59 ms** | **47.5x** | **214/214 PASS (100.0%, 204 live CGAL)** |

---

## Parity & Stability Verification Harness

Every feature in this repository is gated by a **differential parity harness** (`crates/openscad_rs-parity`) and **property-based stability tests** (`proptest`, **118 tests** across workspace — verified at `PROPTEST_CASES=1000` — covering `.scad`, `.stl`, `.obj`, `.off`/`COFF`, `.3mf` STORE/DEFLATE/ZIP64, `.dxf`, `.svg`, pure-Rust `.png` single-view & 2×2 4-view contact-sheet encoding/CRC32/Adler-32/pixel-coverage & camera/imgsize fuzzing, 3D-printability `check-print` overhangs/islands/BVH raycast wall-thickness/build-plates/filament estimates & parametric assembly BOM conservation, BVH multi-hole CSG volume/genus invariants, live `watch` dependency tracking, Customizer metadata, `-D` CLI override fuzzing, deterministic `rayon` parallel grids, `roof()` straight-skeleton extrusion, strict `heal_mesh()` self-healing & Euler-Poincaré genus invariants, 3D `minkowski()` cube+sphere & non-convex fillets, `projection(cut=true|false)` slices & silhouettes, full `text()` alignments/spacing/directions, twisted hollow extrusions, partial/negative-X revolutions, positive/negative `offset()`, concave polyhedra, deep convex BSP booleans, zip-bomb guards, and path-confinement invariants):

- **Oracle:** Official `openscad` CLI or Docker (`openscad/openscad:latest`) comparing compiled STL/SVG outputs (bounding box, signed volume, surface area, watertightness, 2-manifoldness, outward winding, finite vertices, Euler-Poincaré genus invariants `V - E + F = 2(1 - g)`, and exact AST/expression evaluation)
- **Modes:**
  - `cargo run -p openscad_rs-parity -- verify` — runs the Rust engine against all 214 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p openscad_rs-parity -- verify --live-oracle` — runs both upstream `openscad` (host CLI or `openscad/openscad:latest` Docker image) and `openscad-rs` side-by-side and diffs geometry + latency directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, unit tests, `proptest` fuzzing, parity harness, release build).
  - `./scripts/bench.sh` — reproducible throughput, headless PNG preview latency, and head-to-head upstream benchmark.

### Parity Matrix Targets

- [x] Full `.scad` lexer, parser, and evaluator: variables, functions, anonymous function literals & lexical closures (`function(x, y) ...`, currying, self/mutual recursion, higher-order `map`/`filter`/`fold`, lexical shadowing), modules, `$children` & `children(index / [start:end])`, `$preview`, `$parent_modules` & `parent_module(n)`, `for`/`intersection_for`/`if`/`let` statements & expressions, full list comprehensions (`let`, `each`, nested `for`, C-style `for (init; cond; update)`, `if`/`else`), `include`/`use` (with strict path confinement, depth cap, dependency tracking & cycle guard), `echo`/`assert`, `rands()` (exact MT19937 parity), `textmetrics()` object metrics & `.field`/`["field"]` access, `is_undef`/`is_bool`/`is_num`/`is_string`/`is_list`/`is_function`/`is_object`, `version()`/`version_num()`, `lookup`/`search`/`norm`/`cross`/`concat`/`str`/`chr`/`ord`/`min`/`max`, string indexing, `$fn`/`$fa`/`$fs` (with DoS safety cap), ordered typed CLI `-D` overrides
- [x] Pure-Rust headless 3D software PNG preview & 4-view contact-sheet renderer (`openscad-rs preview <in.scad> -o <out.png> [--sheet]` & `-o <out.png>`): zero GPU, zero X11, `#![forbid(unsafe_code)]`, perspective & orthographic projection, auto-framing bounding-sphere isometric camera, OpenSCAD 6-value look-at & 7-value gimbal `--camera`, `--imgsize W,H`, z-buffer depth testing, crease-angle Blinn-Phong / Flat / Wireframe shading, `--edges` wireframe overlay, OpenSCAD-classic `#f9d72c` yellow/gold default material + per-triangle `color()` RGBA alpha blending, parallel 2×2 orthographic+isometric 4-view contact sheets (**Front / Top / Right / Isometric** with pixel labels & crosshairs in **`7.44 ms/sheet`** at 800×600), and RFC 1950/1951 Sub-filtered Fixed-Huffman RLE PNG encoding (`10.81 ms/frame` at 800×600)
- [x] 3D-Printability preflight analyzer (`openscad-rs check-print <in.scad> [--max-overhang-deg 45] [--min-wall-mm 0.8] [--infill-pct 100] [--json]`) & Parametric Assembly BOM (`openscad-rs info <in.scad> --json`): watertightness & 2-manifold Euler-Poincaré verification, BVH-accelerated opposing-wall raycast thickness analysis, overhang angle/area/percentage & bed-contact detection, floating disconnected island detection, standard build-plate fit (`220×220×250`, `256×256×256` with XY rotation check), `PLA`/`PETG`/`ABS`/`TPU` filament volume/mass/length/cost estimates, and deterministic multi-part color-grouped assembly BOM (`12.85 ms/check`)
- [x] BVH / AABB spatial acceleration for CSG booleans (`csg.rs`) & spatial `fix_t_junctions`: deterministic `SolidBvh` over pairwise AABB-disjoint cutter clusters with gap-centered pre-splitting, parallel per-cutter BSP builds & polygon clipping (100-hole PCB mounting plate genus-100 manifold in `61.02 ms` vs `9,771.58 ms` in OpenSCAD C++/CGAL = **160.2x speedup**)
- [x] Live incremental file watcher (`openscad-rs watch <in.scad> -o <out.stl|obj|off|3mf|svg|dxf|png>`): tracks `<in.scad>` plus every transitive `include`/`use`/`import`/`surface` dependency with atomic output writes and automatic recovery on syntax edits
- [x] OpenSCAD / Thingiverse Customizer metadata extractor (`openscad-rs params <file.scad> --json`): tabs (`/* [Dimensions] */`, `/* [Hidden] */`, `/* [Global] */`), slider ranges (`// [10:5:100]`, `// [0:100]`), spinbox steps (`// [0.5]`), unlabeled & labeled dropdowns (`// [round, hex, square]`, `// [0:Small, 1:Medium, 2:Large]`), max string lengths (`// 16`), vector ranges, and multi-line tooltips
- [x] 3D primitives (`cube`, `sphere`, `cylinder`, concave N-gon `polyhedron` with ear-clipping & per-component outward winding repair, `surface(file="heightmap.dat")`, `import("*.stl" | "*.off" | "*.obj" | "*.3mf")` with concave N-gon OBJ/OFF/COFF ear-clipping, OFF per-face RGBA colors, and pure-Rust OPC ZIP/DEFLATE/ZIP64 3MF parser with `<components>`/`transform`/`<basematerials>`) & 2D primitives (`square`, `circle`, `polygon`, TrueType `text()` & `textmetrics()` via `ttf-parser` with full `halign`/`valign`/`spacing`/`direction`=`ltr`/`rtl`/`ttb`/`btt` FreeType/HarfBuzz parity, ASCII DXF `import("*.dxf")` with `LINE`/`LWPOLYLINE`/`POLYLINE`/`CIRCLE`/`ARC`/`RECT` contour chaining, SVG `import("*.svg")` with `<rect>`/`<circle>`/`<ellipse>`/`<polygon>`/`<polyline>`/`<path d="M L H V C S Q T A Z">`) + exact `linear_extrude` (multi-slice twist, non-uniform `scale=[sx, sy]`, inner polygon holes, exact CGAL helical diagonal ruling), `rotate_extrude` (full 360° & partial angles `90°`/`180°`/`270°` with watertight caps, hollow annular profiles, axis-touching & negative-X profiles), and `roof(method="voronoi"|"straight")` (45° constant-slope straight-skeleton pitched extrusion for convex, concave L/T, and hollow genus-1 2D polygons)
- [x] Transforms & 2D/3D operators: `translate`, `rotate`, `scale`, `resize` (`auto=true`/`[...]` exact min-scale parity), `mirror` (exact triangle winding flip), `multmatrix`, `color`, `render`, 3D `hull` (pure-Rust Quickhull with conflict-list acceleration, coplanar face merging & manifold `chi == 2` check) & 2D `hull` (Andrew's Monotone Chain on multi-polygon/circle/square clusters), 3D & 2D `minkowski()` (convex sum + 3D reflex-plane BSP & 2D Hertel-Mehlhorn non-convex decomposition + union distribution), exact self-intersection-free positive & negative 2D `offset()` (`r`, `delta`, `chamfer=true|false` via Minkowski sum/erosion duality), exact 2D booleans (`union`, `difference`, `intersection`), `projection(cut=true|false)` (exact `z=0` coplanar/stepped cross-sections & edge-normalized XY orthographic silhouettes exported to SVG & DXF)
- [x] Deterministic `rayon` parallel multi-body evaluation & iterative BVH/BSP CSG booleans (work-stealing parallel `for`/grid loops, parallel independent union/group children, parallel BSP construction/clipping & balanced binary-tree cluster reduction, strict `heal_mesh()` self-healing & 2-manifold/Euler-Poincaré genus verification `V - E + F = 2(1 - g)`): `union`, `difference`, `intersection` producing byte-deterministic, watertight, finite, outward-winding 2-manifold meshes
- [x] Security & DoS hardening: strict project-root path confinement on `include`/`use`/`import`/`surface` (blocks `/etc/passwd`, `../` traversal & symlink escapes), 3MF ZIP/OPC zip-bomb guards (streaming DEFLATE cap, compression-ratio cap, CRC32 verification & internal ZIP `../` traversal rejection), OFF/OBJ vertex/face/file-size caps, PNG dimension/pixel DoS caps, cycle/recursion/loop/step limits (infinite C-style `for` cap, recursive closure depth cap), `$fn`/`$fa`/`$fs` upper-bound safety caps, `#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in library crates
- [x] Complete 4-format 3D round-trip, headless PNG preview/4-view contact sheet, 3D-printability preflight, parametric BOM & 2D export parity: Binary & ASCII STL, Wavefront OBJ, Geomview OFF/COFF, 3MF (valid ZIP/XML archive with `<basematerials>` RGBA color preservation & verified 4-format round-trip volume/watertightness/Euler preservation), headless PNG preview & 2×2 `--sheet`, 2D SVG, and 2D ASCII DXF + CLI flags (`-o`, repeatable ordered `-D`, `--export-format`, `--imgsize`, `--camera`, `--projection`, `--shading`, `--edges`, `--sheet`, `--stats`, `--info`, `preview`, `check-print`, `info`, `watch`, `params --json`)
- [x] Live differential geometric gate against upstream `openscad` C++/CGAL oracle (`214/214` fixtures, `204` individually verified LIVE against Docker C++/CGAL, AABB, signed volume, surface area, finite vertices, outward winding, 2-manifold, Euler-Poincaré genus, `check-print`, BOM & headless 4-view PNG verification checks)
- [ ] Remaining advanced operations: PNG `surface()` heightmaps, AMF export

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
openscad-rs/
├── crates/
│   ├── openscad_rs-core/     # Pure Rust engine + BVH CSG + headless PNG & 4-view sheet renderer + 3D-printability/BOM + Customizer parser + 110 unit & proptest suites
│   ├── openscad_rs-cli/      # Drop-in CLI binary (`openscad-rs`) + `preview [--sheet]`, `check-print`, `info`, `watch`, and `params --json` subcommands
│   └── openscad_rs-parity/   # Differential oracle runner (host CLI / Docker), PNG/sheet & printability verifier, PARITY.md generator
├── parity/
│   ├── manifest.json          # 214-fixture registry (204 live Docker CGAL verified), categories, tolerances
│   └── fixtures/              # Real mechanical parts, 100-hole BVH plates, 3D-printability checks, headless 4-view PNG sheets, roof(), minkowski fillets, projections, text layouts, 4-format STL/OBJ/OFF/3MF, DXF/SVG & DoS tests
├── scripts/
│   ├── verify-parity.sh       # Complete verification gate (used by CI & agents)
│   └── bench.sh               # Upstream vs Rust performance & headless PNG benchmark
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

# Render a pure-Rust headless 3D PNG preview or 2x2 4-view orthographic+isometric contact sheet (zero GPU/X11)
cargo run --release -p openscad_rs-cli -- preview input.scad -o preview.png --imgsize 800,600 --stats
cargo run --release -p openscad_rs-cli -- preview input.scad -o sheet.png --sheet --imgsize 800,600 --stats
cargo run --release -p openscad_rs-cli -- preview input.scad -o ortho.png --imgsize 800,600 --camera 0,0,0,55,0,25,120 --projection ortho --edges

# Run 3D-printability preflight check (watertightness, overhangs, BVH wall thickness, islands, plates, PLA/PETG/ABS/TPU mass/cost)
cargo run --release -p openscad_rs-cli -- check-print input.scad --max-overhang-deg 45 --min-wall-mm 0.8 --json

# Inspect engine capabilities or extract parametric assembly BOM + metrics as JSON
cargo run --release -p openscad_rs-cli -- info input.scad --json

# Live incremental watch mode (auto-rerenders when input.scad or any include/use dependency changes)
cargo run --release -p openscad_rs-cli -- watch input.scad -o part.stl

# Extract OpenSCAD/Thingiverse Customizer parameters as structured JSON
cargo run --release -p openscad_rs-cli -- params input.scad --json

# Run full verification suite
cargo test --workspace
./scripts/verify-parity.sh
cargo run --release -p openscad_rs-parity -- verify --strict --live-oracle
```

## License

[MIT](./LICENSE)
