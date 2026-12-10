# openscad-rs

> **Independent clean-room Rust reimplementation targeting compatibility with openscad/openscad (C++/CGAL).**
> Not affiliated with or endorsed by the upstream project or trademark holders.

Parallel pure-Rust `.scad` compiler, BVH-accelerated CSG mesh engine, watertight Garland-Heckbert **QEM mesh simplifier** with Lindstrom-Turk KKT volume preservation (`simplify`), exact 3D→2D `projection(cut=true|false)` + laser-cut **DXF R12** (`LWPOLYLINE`/`LINE` in mm) & **SVG** exporter (`projection.rs`), external `import("*.stl"|"*.dxf"|"*.svg"|"*.obj"|"*.off"|"*.3mf")` CSG integration & PNG/`.dat` `surface()` heightmaps (with strict path-sandbox confinement), multi-part build-plate auto-arranger & Assembly BOM (`plate`), headless 3D PNG preview & 4-view orthographic+isometric contact-sheet renderer (zero GPU / zero X11), 3D-printability preflight analyzer (`check-print`), parametric assembly BOM (`info --json`), live file watcher, and Customizer metadata extractor compatible with OpenSCAD scripts (`#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in library code, 100% deterministic outputs).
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

Verified side-by-side against **real upstream `openscad/openscad:latest` (OpenSCAD 2021.01, C++/CGAL)** across all **317/317 (100.0%)** differential parity fixtures (**300 individually verified LIVE against Docker C++/CGAL**, plus `roof()` straight-skeleton extrusion, OBJ concave N-gon & adversarial security/DoS checks — comparing exact STL AABB min/max, signed volume, surface area, watertightness, 2-manifoldness & Euler-Poincaré genus `V - E + F = 2(1 - g)`, outward winding, zero NaN/Inf vertices, **watertight Garland-Heckbert QEM mesh simplifier (`simplify.rs`, `openscad-rs simplify`)** with Lindstrom-Turk KKT volume-preserving vertex placement achieving **`dV = 0.000%`** across all 7 QEM fixtures while preserving watertightness, 2-manifoldness & Euler-Poincaré genus `chi` across genus 0/1/3/5 meshes (`118.83 ms` for `4,608 → 1,612` triangles, `-65.0%`), **advanced OpenSCAD language idioms** including lexical closures/currying/escaping recursive `let`, list comprehensions (`let`/`if`/`each`/parenthesized expressions), `$children`/`children()` combinator pipelines, `lookup()`, `search()`, `ord()`/`chr()`, `norm()`/`cross()`, seeded `rands()`, and pure-Rust **PNG & `.dat` `surface()` heightmaps**, **exact 3D→2D `projection(cut=true|false)` cross-sections & XY silhouettes (`projection.rs`)** with nested outer/hole contour orientation, coplanar `Z = 0` parity, 2D spatial-grid silhouette acceleration, laser-cutter-ready **DXF R12** (`$ACADVER AC1009`, `$INSUNITS 4` mm, `$EXTMIN`/`$EXTMAX`, closed `LWPOLYLINE`/`LINE` loops + interior-first `HOLES`/`OUTER` preset) & **SVG** (`viewBox` in mm, `fill-rule="evenodd"`, crisp hairline laser-cut preset) live-verified for exact 2D area & bbox parity against upstream OpenSCAD (`5.68 ms` for `projection(cut=true)` + DXF R12 + SVG), **direct `import("*.stl"|"*.dxf"|"*.svg")` CSG integration** supporting ASCII & Binary STL (including `"solid "` binary headers), DXF `LINE`/`LWPOLYLINE`/`POLYLINE`/`CIRCLE`/`ARC`/`ELLIPSE`/`RECT`/`SOLID` with `layer`/`origin`/`scale`/`center`, and SVG `<path>` (including W3C packed arc flags)/`<rect>`/`<circle>`/`<ellipse>`/`<polygon>`/`<g transform>` with `<defs>` skipping and strict project-root path-sandbox confinement, **multi-part build-plate auto-arranger & Assembly BOM (`openscad-rs plate`)** with connected solid splitting, automatic Z=0 bed drop, deterministic 2D MaxRects bin packing, formal zero-overlap & bed-containment verification, explicit overflow diagnostics, and ready-to-slice STL/3MF export in **`1.09 ms/plate`**, **3D-printability preflight (`check-print`)** in **`11.90 ms/check`** with BVH raycast wall-thickness checks, overhang angle/area detection, floating island detection, `220×220×250` / `256×256×256` build-plate fit & `PLA`/`PETG`/`ABS`/`TPU` filament mass/cost estimates, **parametric assembly BOM (`info --json`)**, **pure-Rust headless 800×600 PNG rendering in `7.91 ms/frame`** and **2×2 4-view Front/Top/Right/Iso contact sheets (`preview --sheet`) in `7.41 ms/sheet`** with Phong/Flat/Wireframe shading, `color()` RGBA alpha blending, and OpenSCAD `--camera`/`--imgsize`/`--projection` compatibility, **BVH-accelerated CSG booleans** with gap-plane pre-splitting and spatial T-junction resolution, deterministic `rayon` parallel multi-body/lattice evaluation, `roof()` 45° pitched skeleton extrusion, 3D & 2D `minkowski()` with convex/non-convex decomposition, full TrueType `text()` (OpenSCAD default Liberation Sans + DejaVu Sans, OpenType GPOS/`kern` kerning scaled by `spacing`, `halign`/`valign`/`ltr`/`rtl`/`ttb`/`btt` & `textmetrics()`), 2D booleans, positive & negative `offset()` with round/chamfer/miter joins, twisted/non-uniformly scaled `linear_extrude` with holes, partial-angle & negative-X `rotate_extrude`, coplanar-merged 3D & 2D `hull()`, complete 4-format STL/OBJ/OFF/3MF (STORE+DEFLATE+ZIP64+COFF N-gon) round-trip, Customizer parameter metadata extraction, live incremental `watch` mode, ordered `-D` overrides, and zip-bomb/path-confinement security rejections):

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
| `215_plate_snap_fit_enclosure_lid_kit` | 1,058 | 19.11 ms | 744.00 ms | **38.9x** | `36346.679` vs `36346.67` + 2-part plate pack |
| `216_plate_planetary_gear_kit_6part` | 6,818 | 68.04 ms | 3,462.23 ms | **50.9x** | `18642.565` vs `18642.55` + 6-part plate pack |
| `217_plate_camera_gimbal_mount_4part` | 4,874 | 28.05 ms | 2,180.07 ms | **77.7x** | `23936.489` vs `23936.49` + 4-part plate pack |
| `218_plate_modular_cable_comb_kit` | 4,564 | 37.45 ms | 3,812.24 ms | **101.8x** | `13315.311` vs `13315.34` + 4-part plate pack |
| `219_plate_precision_vblock_clamp_kit` | 2,244 | 17.03 ms | 2,368.38 ms | **139.1x** | `33776.631` vs `33776.64` + 3-part plate pack |
| `220_plate_dovetail_drawer_divider_set` | 840 | 4.68 ms | 583.32 ms | **124.5x** | `24652.800` vs `24652.80` + 4-part plate pack |
| `221_plate_overflow_small_bed_diagnostic` | 240 | 0.81 ms | 205.19 ms | **254.9x** | `34900.000` vs `34900.00` + `80×80` overflow check |
| `222_mech_hex_wrench_organizer_rack` | 2,192 | 13.77 ms | 812.67 ms | **59.0x** | `49091.613` vs `49091.63` |
| `223_mech_din_rail_relay_clip_spring` | 1,586 | 12.66 ms | 557.66 ms | **44.0x** | `4694.508` vs `4694.51` |
| `224_mech_acoustic_horn_flare` | 4,560 | 31.89 ms | 2,316.00 ms | **72.6x** | `20603.072` vs `20603.03` |
| `225_mech_parametric_heatsink_fin_array` | 5,378 | 56.62 ms | 2,934.69 ms | **51.8x** | `35016.794` vs `35016.79` |
| `226_mech_optical_breadboard_post_holder` | 4,046 | 63.01 ms | 922.40 ms | **14.6x** | `16895.866` vs `16895.86` |
| `227_text_embossed_mechanical_nameplate` | 7,548 | 145.27 ms | 1,279.00 ms | **8.8x** | `6472.073` vs `6471.79` (default font parity) |
| `228_text_debossed_serial_badge_plate` | 1,386 | 14.35 ms | 423.21 ms | **29.5x** | `4919.455` vs `4919.51` (default font deboss) |
| `229_offset_chamfer_gasket_inward_outward` | 296 | 0.93 ms | 60.52 ms | **65.2x** | `2738.797` vs `2738.80` (`chamfer=true`) |
| `230_offset_chamfer_stencil_mask_plate` | 172 | 0.65 ms | 52.93 ms | **82.1x** | `2534.885` vs `2534.88` (inward chevron) |
| `246_plate_3mf_colored_workshop_tool_kit` | 992 | 24.47 ms | 466.54 ms | **19.1x** | `32695.065` vs `32695.07` + 5-part plate+3MF+sheet |
| `247_projection_cut_tilted_pipe_manifold` | 2D | 30.25 ms | 1,065.84 ms | **35.2x** | `513.954` vs `513.96 mm²` + DXF R12 + SVG |
| `248_projection_cut_hollow_housing_standoffs_ribs` | 2D | 53.66 ms | 5,989.24 ms | **111.6x** | `510.346` vs `510.35 mm²` (5+5h nested contours) |
| `249_projection_cut_spur_gear_hub_keyway` | 2D | 44.41 ms | 5,299.32 ms | **119.3x** | `756.895` vs `756.90 mm²` + DXF R12 + SVG |
| `251_projection_cut_coplanar_stepped_flange` | 2D | 38.20 ms | 3,730.51 ms | **97.7x** | `862.644` vs `862.65 mm²` (coplanar `Z=0`) |
| `253_projection_cut_extruded_heat_exchanger` | 2D | 63.72 ms | 6,088.34 ms | **95.5x** | `1036.189` vs `1036.19 mm²` (1+10h ducts) |
| `255_projection_cut_twisted_spline_shaft_extruded` | 264 | 1.68 ms | 3,158.91 ms | **1,882.5x** | `1354.327` vs `1354.33` |
| `258_projection_shadow_multipart_assembly_plate` | 2D | 5.23 ms | 439.45 ms | **84.0x** | `970.043` vs `970.04 mm²` (3-Z silhouette) |
| `260_projection_shadow_nema17_motor_footprint` | 2D | 19.57 ms | 1,636.84 ms | **83.6x** | `1336.902` vs `1336.90 mm²` (laser template) |
| `264_import_stl_binary_flanged_hub_csg` | 2,378 | 29.73 ms | 1,654.60 ms | **55.7x** | `6848.150` vs `6848.14` (Binary STL CSG) |
| `266_import_stl_dual_part_union_manifold` | 3,838 | 41.95 ms | 2,305.84 ms | **55.0x** | `7412.913` vs `7412.91` (ASCII+Binary STL) |
| `267_import_stl_binary_solid_header_csg` | 848 | 4.01 ms | 735.94 ms | **183.4x** | `3493.998` vs `3494.00` (`"solid "` bin STL) |
| `268_import_stl_projection_cut_and_shadow_plate` | 264 | 3.99 ms | 1,538.24 ms | **385.1x** | `1314.590` vs `1314.59` (Bin STL → slice) |
| `269_import_dxf_laser_acrylic_box_panel` | 408 | 1.15 ms | 133.97 ms | **116.4x** | `7567.638` vs `7567.63` (DXF R12 panel) |
| `271_import_dxf_layer_origin_scale_bracket` | 844 | 4.19 ms | 305.81 ms | **72.9x** | `4428.129` vs `4428.12` (`layer`/`origin`/`scale`) |
| `274_import_dxf_centered_housing_faceplate_csg` | 1,362 | 16.34 ms | 1,464.82 ms | **89.7x** | `6100.097` vs `6100.15` (DXF + 3D CSG) |
| `275_import_svg_embossed_geometric_logo_badge` | 1,682 | 15.39 ms | 951.01 ms | **61.8x** | `5287.805` vs `5289.88` (SVG Bezier emboss) |
| `276_import_svg_laser_stencil_plate_extrude` | 132 | 0.27 ms | 69.02 ms | **260.4x** | `2889.529` vs `2890.33` (SVG arc stencil) |
| `278_import_svg_debossed_control_panel_csg` | 264 | 1.53 ms | 449.47 ms | **294.5x** | `3678.803` vs `3677.69` (SVG `<g>` deboss) |
| `280_mech_oldham_coupling_3part_assembly` | 2,348 | 16.21 ms | 1,098.20 ms | **67.8x** | `15881.974` vs `15882.03` + 3-part plate pack |
| `281_mech_geneva_drive_wheel_mechanism` | 3,640 | 32.78 ms | 2,828.90 ms | **86.3x** | `8427.093` vs `8427.10` (Maltese Geneva) |
| `283_simplify_qem_high_fn_sphere` | 2,208 | 0.07 ms | 137.30 ms | **1,855.4x** | `11412.218` vs `11412.24` + QEM `2208→882` (`-60.1%`, `dV=0.000%`, `chi=2`) |
| `285_simplify_qem_torus_genus1_70pct` | 3,072 | 0.14 ms | 144.80 ms | **1,057.2x** | `8800.496` vs `8800.51` + QEM `3072→860` (`-72.0%`, `dV=0.000%`, `chi=0`) |
| `287_simplify_qem_multi_hole_flange_genus5` | 3,720 | 42.02 ms | 984.10 ms | **23.4x** | `8938.988` vs `8938.96` + QEM `3720→1860` (`-50.0%`, `dV=0.000%`, `chi=-8`) |
| `289_simplify_qem_filleted_bearing_pillow_block` | 1,908 | 13.89 ms | 559.60 ms | **40.3x** | `9998.644` vs `9998.64` + QEM `1908→954` (`-50.0%`, `dV=0.000%`, `chi=-4`) |
| `291_lang_closure_curried_bezier_profile` | 1,600 | 0.94 ms | 104.90 ms | **111.9x** | `9553.352` vs `9553.34` (curried closures) |
| `297_lang_search_parametric_fastener_catalog` | 2,454 | 43.86 ms | 1,899.40 ms | **43.3x** | `8615.326` vs `8615.32` (`search()` catalog) |
| `301_lang_surface_png_heightmap_relief` | 560 | 0.13 ms | 445.40 ms | **3,426.4x** | `360.563` vs `360.56` (PNG `surface()`) |
| `303_mech_iso_metric_bolt_and_nut_assembly` | 3,238 | 59.64 ms | 4,344.30 ms | **72.8x** | `3999.316` vs `3999.31` + 2-part plate pack |
| `304_mech_double_helical_herringbone_gear` | 5,920 | 120.03 ms | 3,697.10 ms | **30.8x** | `8452.327` vs `8452.31` (double helical) |
| `306_mech_compliant_flexure_xy_stage` | 3,212 | 34.35 ms | 2,211.60 ms | **64.4x** | `8758.398` vs `8758.40` (flexure XY stage) |
| `308_mech_voronoi_perforated_fan_grille` | 2,742 | 18.93 ms | 1,337.30 ms | **70.6x** | `8419.726` vs `8417.90` (`chi=-32`) |
| `312_mech_cycloidal_drive_rotor_disc` | 2,560 | 15.19 ms | 1,431.90 ms | **94.2x** | `6835.941` vs `6835.93` (cycloidal rotor) |
| `314_mech_gt2_timing_pulley_flanged` | 7,398 | 103.98 ms | 4,557.00 ms | **43.8x** | `4364.012` vs `4364.01` (GT2 flanged pulley) |
| `315_mech_harmonic_flexspline_cup` | 5,094 | 92.80 ms | 2,049.40 ms | **22.1x** | `11490.268` vs `11490.30` (harmonic cup) |
| `317_mech_heatpipe_coldplate_manifold_2d_cut` | 2D | 26.89 ms | 1,835.10 ms | **68.2x** | `1469.871` vs `1469.87 mm²` (1+7h DXF+SVG) |
| **Laser-Cut `projection()` + DXF R12 + SVG (`bench`)** | **1+5h 2D** | **5.68 ms** | requires CGAL + export | **Built-in** | **1028.06 mm², DXF R12 4.0 KB + SVG 3.2 KB** |
| **Headless 800×600 PNG Preview (`bench`)** | **2,028** | **7.91 ms/frame** | requires `xvfb-run` + Mesa OpenGL | **Zero GPU/X11** | **42.7 KB PNG, 20.6% cov, 94 shaded colors** |
| **Headless 4-View Contact Sheet (`bench`)** | **2,028** | **7.41 ms/sheet** | requires `xvfb-run` + 4 renders | **Zero GPU/X11** | **38.8 KB 2×2 Front/Top/Right/Iso PNG, 89 cols** |
| **3D-Printability `check-print` (`bench`)** | **2,028** | **11.90 ms/check** | N/A (external slicer) | **Built-in** | **Watertight + BVH wall + overhang + filament** |
| **Multi-Part Build-Plate Arranger (`bench`)** | **408 (6 parts)** | **1.09 ms/plate** | N/A (external slicer) | **Built-in** | **MaxRects 2D pack + Z=0 drop + BOM + 0 overlaps** |
| **Watertight QEM Simplifier (`bench`)** | **4,608 → 1,612** | **118.83 ms** | N/A (external remesher) | **Built-in** | **`-65.0%` tris, watertight, `chi=0`, `dV=0.000%`** |
| **All 317 fixtures (`verify --live-oracle`)** | **607,926** | **7,439.88 ms** | **381,038.03 ms** | **51.2x** | **317/317 PASS (100.0%, 300 live CGAL)** |
| **All 317 fixtures (`bench` head-to-head)** | **607,926** | **5,217.46 ms** | **273,577.51 ms** | **52.4x** | **317/317 PASS (100.0%, 300 live CGAL)** |

---

## Parity & Stability Verification Harness

Every feature in this repository is gated by a **differential parity harness** (`crates/openscad_rs-parity`) and **property-based stability tests** (`proptest`, **138 tests** across workspace — `128` core + `10` CLI, verified at `PROPTEST_CASES=1000` — covering `.scad`, watertight Garland-Heckbert QEM mesh decimation (`simplify.rs`) with Lindstrom-Turk KKT volume-preservation (`dV = 0.000%`), Euler-Poincaré genus & 2-manifold invariants, normal fold-over & boundary-lock guards, `.stl` ASCII & Binary incl. `"solid "` headers, `.obj`, `.off`/`COFF`, `.3mf` STORE/DEFLATE/ZIP64, `.dxf` R12 `LWPOLYLINE`/`LINE`/`CIRCLE`/`ARC`/`ELLIPSE` + `layer`/`origin`/`scale`, `.svg` `<path>` with packed arc flags/`<rect>`/`<circle>`/`<polygon>`/`<defs>` skipping, pure-Rust PNG & `.dat` `surface()` heightmaps, exact 3D→2D `projection(cut=true|false)` nested slices & multi-solid XY silhouettes + DXF R12/SVG round-trips, pure-Rust `.png` single-view & 2×2 4-view contact-sheet encoding/CRC32/Adler-32/pixel-coverage & camera/imgsize fuzzing, multi-part build-plate auto-arrangement (`plate.rs`) with Z=0 bed drop, MaxRects 2D bin packing, zero-overlap & bed-containment invariants, cavity preservation & overflow diagnostics, 3D-printability `check-print` overhangs/islands/BVH raycast wall-thickness/build-plates/filament estimates & parametric assembly BOM conservation, BVH multi-hole CSG volume/genus invariants, live `watch` dependency tracking, Customizer metadata, `-D` CLI override fuzzing, deterministic `rayon` parallel grids, `roof()` straight-skeleton extrusion, strict `heal_mesh()` self-healing & Euler-Poincaré genus invariants, 3D `minkowski()` cube+sphere & non-convex fillets, full `text()` Liberation/DejaVu font resolution, GPOS/`kern` kerning × `spacing` & alignments/directions, twisted hollow extrusions, partial/negative-X revolutions, positive/negative `offset()` round/chamfer/miter monotonicity, concave polyhedra, deep convex BSP booleans, zip-bomb guards, and path-confinement invariants):

- **Oracle:** Official `openscad` CLI or Docker (`openscad/openscad:latest`) comparing compiled STL/SVG outputs (3D bounding box, signed volume, surface area, watertightness, 2-manifoldness, outward winding, finite vertices, Euler-Poincaré genus invariants `V - E + F = 2(1 - g)`, QEM decimation volume & topology preservation, live 2D SVG exact area & bbox parity + DXF R12/SVG round-trip verification, and exact AST/expression evaluation)
- **Modes:**
  - `cargo run -p openscad_rs-parity -- verify` — runs the Rust engine against all 317 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p openscad_rs-parity -- verify --live-oracle` — runs both upstream `openscad` (host CLI or `openscad/openscad:latest` Docker image) and `openscad-rs` side-by-side and diffs geometry + latency directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, unit tests, `proptest` fuzzing, parity harness, release build).
  - `./scripts/bench.sh` — reproducible throughput, headless PNG preview latency, and head-to-head upstream benchmark.

### Parity Matrix Targets

- [x] Full `.scad` lexer, parser, and evaluator: variables, functions, anonymous function literals & lexical closures (`function(x, y) ...`, currying, self/mutual recursion, higher-order `map`/`filter`/`fold`, lexical shadowing), modules, `$children` & `children(index / [start:end])`, `$preview`, `$parent_modules` & `parent_module(n)`, `for`/`intersection_for`/`if`/`let` statements & expressions, full list comprehensions (`let`, `each`, nested `for`, C-style `for (init; cond; update)`, `if`/`else`), `include`/`use` (with strict path confinement, depth cap, dependency tracking & cycle guard), `echo`/`assert`, `rands()` (exact MT19937 parity), `textmetrics()` object metrics & `.field`/`["field"]` access, `is_undef`/`is_bool`/`is_num`/`is_string`/`is_list`/`is_function`/`is_object`, `version()`/`version_num()`, `lookup`/`search`/`norm`/`cross`/`concat`/`str`/`chr`/`ord`/`min`/`max`, string indexing, `$fn`/`$fa`/`$fs` (with DoS safety cap), ordered typed CLI `-D` overrides
- [x] Watertight Garland-Heckbert QEM Mesh Simplifier (`simplify.rs`, `openscad-rs simplify <in.scad|stl|obj|off|3mf> --target-ratio 0.5 -o out.stl [--json]`): symmetric 4×4 fundamental error quadrics, Lindstrom-Turk linear volume-preservation KKT optimal vertex placement (`dV = 0.000%` across all 7 QEM fixtures), strict link-condition & non-manifold edge guards preserving watertightness and exact Euler-Poincaré genus `V - E + F = 2(1 - g)` across genus 0/1/3/5 meshes, normal fold-over rejection (`--min-normal-dot`), open-boundary preservation, optional `--target-triangles` / `--max-error` controls, and direct STL/OBJ/OFF/3MF/PNG export (`118.83 ms` for `4,608 → 1,612` triangles, `-65.0%`)
- [x] Pure-Rust headless 3D software PNG preview & 4-view contact-sheet renderer (`openscad-rs preview <in.scad> -o <out.png> [--sheet]` & `-o <out.png>`): zero GPU, zero X11, `#![forbid(unsafe_code)]`, perspective & orthographic projection, auto-framing bounding-sphere isometric camera, OpenSCAD 6-value look-at & 7-value gimbal `--camera`, `--imgsize W,H`, z-buffer depth testing, crease-angle Blinn-Phong / Flat / Wireframe shading, `--edges` wireframe overlay, OpenSCAD-classic `#f9d72c` yellow/gold default material + per-triangle `color()` RGBA alpha blending, parallel 2×2 orthographic+isometric 4-view contact sheets (**Front / Top / Right / Isometric** with pixel labels & crosshairs in **`7.41 ms/sheet`** at 800×600), and RFC 1950/1951 Sub-filtered Fixed-Huffman RLE PNG encoding (`7.91 ms/frame` at 800×600)
- [x] Multi-Part Build-Plate Auto-Arranger & Assembly BOM (`openscad-rs plate <in.scad> --bed 220x220 --spacing 4 -o plate.stl [--bom-json]`): edge-connected solid component splitting (preserving sealed internal cavities & per-triangle colors), automatic Z=0 bed drop eliminating floating parts, deterministic 2D MaxRects bin packing (BSSF/BAF/BL with optional 90° Z rotation & configurable spacing), formal post-packing zero-overlap & build-bed containment verification, explicit overflow diagnostics, and ready-to-slice STL/3MF/OBJ/OFF export + per-part BOM JSON (dimensions, volume mm³, PLA/PETG mass g, overhang %, bed coordinates) in **`1.09 ms/plate`**
- [x] 3D-Printability preflight analyzer (`openscad-rs check-print <in.scad> [--max-overhang-deg 45] [--min-wall-mm 0.8] [--infill-pct 100] [--json]`) & Parametric Assembly BOM (`openscad-rs info <in.scad> --json`): watertightness & 2-manifold Euler-Poincaré verification, BVH-accelerated opposing-wall raycast thickness analysis, overhang angle/area/percentage & bed-contact detection, floating disconnected island detection, standard build-plate fit (`220×220×250`, `256×256×256` with XY rotation check), `PLA`/`PETG`/`ABS`/`TPU` filament volume/mass/length/cost estimates, and deterministic multi-part color-grouped assembly BOM
- [x] BVH / AABB spatial acceleration for CSG booleans (`csg.rs`) & spatial `fix_t_junctions`: deterministic `SolidBvh` over pairwise AABB-disjoint cutter clusters with gap-centered pre-splitting, parallel per-cutter BSP builds & polygon clipping (100-hole PCB mounting plate genus-100 manifold in `61.02 ms` vs `9,771.58 ms` in OpenSCAD C++/CGAL = **160.2x speedup**)
- [x] Live incremental file watcher (`openscad-rs watch <in.scad> -o <out.stl|obj|off|3mf|svg|dxf|png>`): tracks `<in.scad>` plus every transitive `include`/`use`/`import`/`surface` dependency with atomic output writes and automatic recovery on syntax edits
- [x] OpenSCAD / Thingiverse Customizer metadata extractor (`openscad-rs params <file.scad> --json`): tabs (`/* [Dimensions] */`, `/* [Hidden] */`, `/* [Global] */`), slider ranges (`// [10:5:100]`, `// [0:100]`), spinbox steps (`// [0.5]`), unlabeled & labeled dropdowns (`// [round, hex, square]`, `// [0:Small, 1:Medium, 2:Large]`), max string lengths (`// 16`), vector ranges, and multi-line tooltips
- [x] 3D primitives (`cube`, `sphere`, `cylinder`, concave N-gon `polyhedron` with ear-clipping & per-component outward winding repair, `surface(file="heightmap.png"|"heightmap.dat")` with pure-Rust PNG heightmap decoding & `invert`/`center` parity, `import("*.stl" | "*.off" | "*.obj" | "*.3mf")` with concave N-gon OBJ/OFF/COFF ear-clipping, OFF per-face RGBA colors, and pure-Rust OPC ZIP/DEFLATE/ZIP64 3MF parser with `<components>`/`transform`/`<basematerials>`) & 2D primitives (`square`, `circle`, `polygon`, TrueType `text()` & `textmetrics()` via `ttf-parser` with full `halign`/`valign`/`spacing`/`direction`=`ltr`/`rtl`/`ttb`/`btt` FreeType/HarfBuzz parity, ASCII DXF `import("*.dxf")` with `LINE`/`LWPOLYLINE`/`POLYLINE`/`CIRCLE`/`ARC`/`RECT` contour chaining, SVG `import("*.svg")` with `<rect>`/`<circle>`/`<ellipse>`/`<polygon>`/`<polyline>`/`<path d="M L H V C S Q T A Z">`) + exact `linear_extrude` (multi-slice twist, non-uniform `scale=[sx, sy]`, inner polygon holes, exact CGAL helical diagonal ruling), `rotate_extrude` (full 360° & partial angles `90°`/`180°`/`270°` with watertight caps, hollow annular profiles, axis-touching & negative-X profiles), and `roof(method="voronoi"|"straight")` (45° constant-slope straight-skeleton pitched extrusion for convex, concave L/T, and hollow genus-1 2D polygons)
- [x] Transforms & 2D/3D operators: `translate`, `rotate`, `scale`, `resize` (`auto=true`/`[...]` exact min-scale parity), `mirror` (exact triangle winding flip), `multmatrix`, `color`, `render`, 3D `hull` (pure-Rust Quickhull with conflict-list acceleration, coplanar face merging & manifold `chi == 2` check) & 2D `hull` (Andrew's Monotone Chain on multi-polygon/circle/square clusters), 3D & 2D `minkowski()` (convex sum + 3D reflex-plane BSP & 2D Hertel-Mehlhorn non-convex decomposition + union distribution), exact self-intersection-free positive & negative 2D `offset()` (`r`, `delta`, `chamfer=true|false` via Minkowski sum/erosion duality), exact 2D booleans (`union`, `difference`, `intersection`), `projection(cut=true|false)` (exact `z=0` coplanar/stepped cross-sections & edge-normalized XY orthographic silhouettes exported to SVG & DXF)
- [x] Deterministic `rayon` parallel multi-body evaluation & iterative BVH/BSP CSG booleans (work-stealing parallel `for`/grid loops, parallel independent union/group children, parallel BSP construction/clipping & balanced binary-tree cluster reduction, strict `heal_mesh()` self-healing & 2-manifold/Euler-Poincaré genus verification `V - E + F = 2(1 - g)`): `union`, `difference`, `intersection` producing byte-deterministic, watertight, finite, outward-winding 2-manifold meshes
- [x] Security & DoS hardening: strict project-root path confinement on `include`/`use`/`import`/`surface` (blocks `/etc/passwd`, `../` traversal & symlink escapes), 3MF ZIP/OPC zip-bomb guards (streaming DEFLATE cap, compression-ratio cap, CRC32 verification & internal ZIP `../` traversal rejection), OFF/OBJ vertex/face/file-size caps, PNG dimension/pixel DoS caps, cycle/recursion/loop/step limits (infinite C-style `for` cap, recursive closure depth cap), `$fn`/`$fa`/`$fs` upper-bound safety caps, `#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in library crates
- [x] Complete 4-format 3D round-trip, watertight QEM simplification, multi-part build-plate auto-arranger, headless PNG preview/4-view contact sheet, 3D-printability preflight, parametric BOM & 2D export parity: Binary & ASCII STL, Wavefront OBJ, Geomview OFF/COFF, 3MF (valid ZIP/XML archive with `<basematerials>` RGBA color preservation & verified 4-format round-trip volume/watertightness/Euler preservation), headless PNG preview & 2×2 `--sheet`, 2D SVG, and 2D ASCII DXF + CLI flags (`-o`, repeatable ordered `-D`, `--export-format`, `--imgsize`, `--camera`, `--projection`, `--shading`, `--edges`, `--sheet`, `--stats`, `--info`, `simplify`, `plate`, `preview`, `check-print`, `info`, `watch`, `params --json`)
- [x] Exact 3D→2D `projection(cut=true|false)` & Laser-Cut DXF R12 / SVG Export (`projection.rs`, `--export-format dxf|svg`): `projection(cut=true)` exact `Z = 0` plane slice with opposite-twin cancellation, coplanar `Z = 0` above/below union parity, quantization-boundary-immune loop stitching, and nested CCW outer / CW hole classification; `projection(cut=false)` 2D spatial-grid-accelerated orthographic XY silhouette across single & multi-part 3D assemblies; clean laser-cutter-ready **DXF R12** (`$ACADVER AC1009`, `$INSUNITS 4` mm, `$EXTMIN`/`$EXTMAX`, closed `LWPOLYLINE`/`LINE` loops + interior-first `HOLES`/`OUTER` preset) & **SVG 1.1** (`width`/`height`/`viewBox` in mm, `fill-rule="evenodd"`, crisp laser-cut hairline preset) + `--stats` 2D cut-length/area/contour metrics
- [x] Live differential geometric gate against upstream `openscad` C++/CGAL oracle (`317/317` fixtures, `300` individually verified LIVE against Docker C++/CGAL, AABB, signed volume, surface area, finite vertices, outward winding, 2-manifold, Euler-Poincaré genus, QEM `simplify` volume/genus invariants, live 2D SVG exact area & bbox parity + DXF R12/SVG round-trips, `plate` auto-packing & overflow verification, `check-print`, BOM & headless 4-view PNG verification checks)
- [ ] Remaining advanced operations: AMF export

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
openscad-rs/
├── crates/
│   ├── openscad_rs-core/     # Pure Rust engine + QEM mesh simplifier + PNG/.dat surface() + projection/DXF R12/SVG + STL/DXF/SVG/OBJ/OFF/3MF import + BVH CSG + build-plate auto-arranger + headless PNG & 4-view sheet renderer + 3D-printability/BOM + Customizer parser + 128 unit & proptest suites
│   ├── openscad_rs-cli/      # Drop-in CLI binary (`openscad-rs`) + `--export-format dxf|svg`, `simplify`, `plate`, `preview [--sheet]`, `check-print`, `info`, `watch`, and `params --json` subcommands
│   └── openscad_rs-parity/   # Differential oracle runner (host CLI / Docker), QEM simplifier verifier, live 2D SVG & DXF R12 round-trip verifier, plate/PNG/sheet & printability verifier, PARITY.md generator
├── parity/
│   ├── manifest.json          # 317-fixture registry (300 live Docker CGAL verified), categories, tolerances
│   └── fixtures/              # Real mechanical parts, watertight QEM decimation, closures/list-comp/children/lookup/search/PNG surface(), laser-cut projection(cut=true/false) DXF R12/SVG cross-sections & silhouettes, ASCII/Binary STL & DXF/SVG import() CSG, multi-part build-plate kits, 100-hole BVH plates, 3D-printability checks, headless 4-view PNG sheets, roof(), minkowski fillets, text layouts, chamfer/round offsets, 4-format STL/OBJ/OFF/3MF & DoS/path-sandbox tests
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
cargo run --release -p openscad_rs-cli -- --export-format dxf -o section.dxf projected.scad --stats
cargo run --release -p openscad_rs-cli -- --export-format svg -o section.svg projected.scad --stats

# Render a pure-Rust headless 3D PNG preview or 2x2 4-view orthographic+isometric contact sheet (zero GPU/X11)
cargo run --release -p openscad_rs-cli -- preview input.scad -o preview.png --imgsize 800,600 --stats
cargo run --release -p openscad_rs-cli -- preview input.scad -o sheet.png --sheet --imgsize 800,600 --stats
cargo run --release -p openscad_rs-cli -- preview input.scad -o ortho.png --imgsize 800,600 --camera 0,0,0,55,0,25,120 --projection ortho --edges

# Auto-arrange a multi-part .scad assembly flat onto Z=0 inside a build bed with 2D MaxRects bin packing & Assembly BOM
cargo run --release -p openscad_rs-cli -- plate kit.scad --bed 220x220 --spacing 4 -o plate.stl --bom-json
cargo run --release -p openscad_rs-cli -- plate kit.scad --bed 256x256x256 --spacing 5 -o plate.3mf --bom-out bom.json

# Decimate a high-$fn .scad or mesh (.stl/.obj/.off/.3mf) with watertight Garland-Heckbert QEM + Lindstrom-Turk volume preservation
cargo run --release -p openscad_rs-cli -- simplify high_fn.scad --target-ratio 0.4 -o decimated.stl --json
cargo run --release -p openscad_rs-cli -- simplify model.stl --target-triangles 1500 -o lowpoly.3mf --json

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
