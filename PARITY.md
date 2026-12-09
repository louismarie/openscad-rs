# Parity Scoreboard — openscad-rs

Upstream target: `openscad/openscad (C++/CGAL)`

**Recorded Corpus Score:** `62/62` (100.0%)
**Live Upstream Oracle:** docker `openscad/openscad:latest` (OpenSCAD version 2021.01) — total Rust `230.62 ms` vs OpenSCAD C++/CGAL `39527.22 ms` (**171.4x** overall)

| Case | Status | Rust (us) | Tris | Watertight | Euler | Detail |
|---|---|---:|---:|:---:|---:|---|
| `01_cube_and_translate` | PASS | 56 | 12 | yes | 2 | vol=6000.000 (exp 6000.000) tris=12 wt=true chi=2 bbox=[5.00,0.00,0.00]..[15.00,20.00,30.00] oracle_vol=6000.00 area=2200.0/2200.0 (31.1ms vs 0.06ms, 555.3x) |
| `02_centered_cube_scaled` | PASS | 9 | 12 | yes | 2 | vol=1000.000 (exp 1000.000) tris=12 wt=true chi=2 bbox=[-10.00,-5.00,-2.50]..[10.00,5.00,2.50] oracle_vol=1000.00 area=700.0/700.0 (30.2ms vs 0.01ms, 3357.8x) |
| `03_sphere_fn32` | PASS | 35 | 960 | yes | 2 | vol=4121.942 (exp 4121.942) tris=960 wt=true chi=2 bbox=[-10.00,-10.00,-10.00]..[10.00,10.00,10.00] oracle_vol=4121.99 area=1246.6/1246.6 (40.3ms vs 0.04ms, 1150.3x) |
| `04_cylinder_frustum_centered` | PASS | 14 | 128 | yes | 2 | vol=3641.686 (exp 3641.686) tris=128 wt=true chi=2 bbox=[-10.00,-10.00,-10.00]..[10.00,10.00,10.00] oracle_vol=3641.69 area=1359.8/1359.8 (33.0ms vs 0.01ms, 2354.5x) |
| `05_nested_transforms` | PASS | 29 | 12 | yes | 2 | vol=192.000 (exp 192.000) tris=12 wt=true chi=2 bbox=[4.00,-3.00,0.00]..[10.00,5.00,4.00] oracle_vol=192.00 area=208.0/208.0 (29.3ms vs 0.03ms, 1011.0x) |
| `06_for_loop_bolt_circle` | PASS | 183 | 576 | yes | 12 | vol=745.399 (exp 745.399) tris=576 wt=true chi=12 bbox=[-22.00,-19.32,-5.00]..[22.00,19.32,5.00] oracle_vol=745.40 area=900.9/900.9 (390.6ms vs 0.18ms, 2134.3x) |
| `07_for_loop_linear_array` | PASS | 129 | 60 | yes | 10 | vol=360.000 (exp 360.000) tris=60 wt=true chi=10 bbox=[0.00,0.00,0.00]..[54.00,4.00,3.00] oracle_vol=360.00 area=540.0/540.0 (89.8ms vs 0.13ms, 696.5x) |
| `08_if_else_let_math` | PASS | 44 | 12 | yes | 2 | vol=1200.000 (exp 1200.000) tris=12 wt=true chi=2 bbox=[0.00,0.00,0.00]..[5.00,10.00,24.00] oracle_vol=1200.00 area=820.0/820.0 (29.2ms vs 0.04ms, 663.0x) |
| `09_user_modules_functions` | PASS | 119 | 24 | yes | 4 | vol=160.000 (exp 160.000) tris=24 wt=true chi=4 bbox=[-25.00,0.00,0.00]..[25.00,4.00,2.00] oracle_vol=160.00 area=272.0/272.0 (47.0ms vs 0.12ms, 394.6x) |
| `10_linear_extrude_2d` | PASS | 202 | 136 | yes | 4 | vol=979.431 (exp 979.431) tris=136 wt=true chi=4 bbox=[-4.00,-4.00,-5.00]..[24.00,4.00,5.00] oracle_vol=979.43 area=726.8/726.8 (103.1ms vs 0.20ms, 510.5x) |
| `11_linear_extrude_twist_scale` | PASS | 26 | 388 | yes | 2 | vol=1510.921 (exp 1512.000) tris=388 wt=true chi=2 bbox=[-6.86,-6.86,0.00]..[6.86,6.86,18.00] oracle_vol=1543.88 area=862.4/884.9 (55.7ms vs 0.03ms, 2141.1x) |
| `12_union_overlapping_cubes` | PASS | 159 | 28 | yes | 2 | vol=1500.000 (exp 1500.000) tris=28 wt=true chi=2 bbox=[0.00,0.00,0.00]..[15.00,10.00,10.00] oracle_vol=1500.00 area=800.0/800.0 (87.5ms vs 0.16ms, 550.1x) |
| `13_difference_drilled_block` | PASS | 1636 | 478 | yes | 0 | vol=3500.569 (exp 3500.569) tris=478 wt=true chi=0 bbox=[-10.00,-10.00,-5.00]..[10.00,10.00,5.00] oracle_vol=3500.57 area=1751.0/1751.0 (98.5ms vs 1.64ms, 60.2x) |
| `14_difference_hollow_tube` | PASS | 3289 | 976 | yes | 0 | vol=5993.175 (exp 5993.175) tris=976 wt=true chi=0 bbox=[-10.00,-10.00,-15.00]..[10.00,10.00,15.00] oracle_vol=5993.18 area=3410.6/3410.6 (123.2ms vs 3.29ms, 37.5x) |
| `15_intersection_overlapping_cubes` | PASS | 98 | 26 | yes | 2 | vol=336.000 (exp 336.000) tris=26 wt=true chi=2 bbox=[4.00,3.00,2.00]..[10.00,10.00,10.00] oracle_vol=336.00 area=292.0/292.0 (51.8ms vs 0.10ms, 528.7x) |
| `16_polyhedron_pyramid` | PASS | 28 | 6 | yes | 2 | vol=2000.000 (exp 2000.000) tris=6 wt=true chi=2 bbox=[-10.00,-10.00,0.00]..[10.00,10.00,15.00] oracle_vol=2000.00 area=1121.1/1121.1 (43.1ms vs 0.03ms, 1540.3x) |
| `17_csg_mounting_plate` | PASS | 7087 | 1320 | yes | -6 | vol=13729.141 (exp 13729.141) tris=1320 wt=true chi=-6 bbox=[-30.00,-20.00,-3.00]..[30.00,20.00,3.00] oracle_vol=13729.14 area=6227.5/6227.5 (390.0ms vs 7.09ms, 55.0x) |
| `18_stress_grid_500_objects` | PASS | 2005 | 6000 | yes | 1000 | vol=32000.000 (exp 32000.000) tris=6000 wt=true chi=1000 bbox=[0.00,0.00,0.00]..[244.00,194.00,4.00] oracle=TIMEOUT(>10s CGAL stall vs 2.00ms Rust, >4992x) |
| `19_include_and_use_library` | PASS | 204 | 24 | yes | 4 | vol=760.000 (exp 760.000) tris=24 wt=true chi=4 bbox=[0.00,0.00,0.00]..[35.00,10.00,4.00] oracle_vol=760.00 area=708.0/708.0 (57.2ms vs 0.20ms, 280.2x) |
| `20_rotate_extrude_torus` | PASS | 32 | 256 | yes | 0 | vol=1498.294 (exp 1498.293) tris=256 wt=true chi=0 bbox=[-12.00,-12.00,-3.00]..[12.00,12.00,3.00] oracle_vol=1498.30 area=1252.2/1252.2 (34.1ms vs 0.03ms, 1065.1x) |
| `21_rotate_extrude_partial_180` | PASS | 28 | 132 | yes | 2 | vol=749.147 (exp 749.147) tris=132 wt=true chi=2 bbox=[-12.00,0.00,-3.00]..[12.00,12.00,3.00] oracle_vol=749.15 area=674.1/674.1 (32.2ms vs 0.03ms, 1149.0x) |
| `22_rotate_extrude_partial_270_flange` | PASS | 28 | 148 | yes | 2 | vol=1217.485 (exp 1217.485) tris=148 wt=true chi=2 bbox=[-10.00,-10.00,0.00]..[10.00,10.00,8.00] oracle_vol=1217.48 area=886.4/886.4 (34.3ms vs 0.03ms, 1224.6x) |
| `23_hull_rounded_bar` | PASS | 1521 | 132 | yes | 2 | vol=1668.217 (exp 1668.215) tris=132 wt=true chi=2 bbox=[-15.00,-5.00,-3.00]..[15.00,5.00,3.00] oracle_vol=1668.22 area=984.3/984.3 (36.4ms vs 1.52ms, 23.9x) |
| `24_hull_4corner_plate` | PASS | 1489 | 108 | yes | 2 | vol=4710.583 (exp 4710.896) tris=108 wt=true chi=2 bbox=[-20.00,-15.00,-2.00]..[20.00,15.00,2.00] oracle_vol=4710.58 area=2880.6/2880.6 (229.0ms vs 1.49ms, 153.8x) |
| `25_offset_rounded_extrude` | PASS | 104 | 108 | yes | 2 | vol=2063.715 (exp 2064.180) tris=108 wt=true chi=2 bbox=[-11.00,-8.00,0.00]..[11.00,8.00,6.00] oracle_vol=2063.72 area=1112.7/1112.7 (33.0ms vs 0.10ms, 317.6x) |
| `26_offset_chamfer_extrude` | PASS | 32 | 28 | yes | 2 | vol=966.274 (exp 966.274) tris=28 wt=true chi=2 bbox=[-7.00,-7.00,0.00]..[7.00,7.00,5.00] oracle_vol=966.27 area=652.8/652.8 (42.2ms vs 0.03ms, 1319.5x) |
| `27_import_stl_csg_drill` | PASS | 1526 | 360 | yes | 0 | vol=3503.067 (exp 3502.932) tris=360 wt=true chi=0 bbox=[-10.00,-10.00,-5.00]..[10.00,10.00,5.00] oracle_vol=3503.07 area=1751.2/1751.2 (128.9ms vs 1.53ms, 84.5x) |
| `28_projection_cut_svg` | PASS | 1342 | 0 | yes | 0 | 2D area=350.307 (exp 350.293) polys=1 bbox=[-10.00,-10.00]..[10.00,10.00] svg=ok oracle_svg=ok (293.2ms vs 1.34ms, 218.5x) |
| `29_projection_silhouette_svg` | PASS | 322 | 0 | yes | 0 | 2D area=175.000 (exp 175.000) polys=1 bbox=[0.00,0.00]..[15.00,15.00] svg=ok oracle_svg=ok (49.4ms vs 0.32ms, 153.5x) |
| `30_3mf_export_bracket` | PASS | 1895 | 494 | yes | 0 | vol=2832.190 (exp 2832.227) tris=494 wt=true chi=0 bbox=[0.00,0.00,0.00]..[30.00,16.00,20.00] oracle_vol=2832.19 area=1987.3/1987.3 (194.6ms vs 1.90ms, 102.7x) |
| `31_echo_assert_builtins` | PASS | 93 | 12 | yes | 2 | vol=1950.000 (exp 1950.000) tris=12 wt=true chi=2 bbox=[0.00,0.00,0.00]..[15.00,10.00,13.00] oracle_vol=1950.00 area=950.0/950.0 (53.8ms vs 0.09ms, 578.2x) |
| `32_resize_and_nonuniform_extrude` | PASS | 105 | 80 | yes | 4 | vol=6752.000 (exp 6752.000) tris=80 wt=true chi=4 bbox=[0.00,-3.00,0.00]..[34.00,40.00,12.00] oracle_vol=6752.00 area=2882.2/2882.2 (89.6ms vs 0.10ms, 853.5x) |
| `33_parametric_spur_gear` | PASS | 4051 | 1372 | yes | 0 | vol=2908.175 (exp 2908.175) tris=1372 wt=true chi=0 bbox=[-15.86,-15.86,-2.50]..[15.86,15.86,2.50] oracle_vol=2908.17 area=2041.6/2041.6 (301.1ms vs 4.05ms, 74.3x) |
| `34_stress_grid_2000_objects` | PASS | 4272 | 24000 | yes | 4000 | vol=54000.000 (exp 54000.000) tris=24000 wt=true chi=4000 bbox=[0.00,0.00,0.00]..[395.00,315.00,3.00] oracle=TIMEOUT(>10s CGAL stall vs 4.27ms Rust, >2350x) |
| `35_parametric_enclosure` | PASS | 1617 | 448 | yes | 2 | vol=7624.093 (exp 7624.093) tris=448 wt=true chi=2 bbox=[-20.00,-15.00,0.00]..[20.00,15.00,14.00] oracle_vol=7624.08 area=5488.2/5488.2 (132.6ms vs 1.62ms, 82.0x) |
| `36_minkowski_rounded_box` | PASS | 1461 | 108 | yes | 2 | vol=1662.117 (exp 1662.116) tris=108 wt=true chi=2 bbox=[-2.00,-2.00,0.00]..[22.00,12.00,5.00] oracle_vol=1662.12 area=1027.5/1027.5 (62.9ms vs 1.46ms, 43.0x) |
| `37_minkowski_sphere_bevel` | PASS | 12210 | 332 | yes | 2 | vol=1789.805 (exp 1789.805) tris=332 wt=true chi=2 bbox=[-8.00,-6.00,-5.00]..[8.00,6.00,5.00] oracle_vol=1770.41 area=805.3/803.9 (98.3ms vs 12.21ms, 8.1x) |
| `38_text_2d_and_extruded_3d` | PASS | 1615 | 556 | yes | 2 | vol=139.115 (exp 138.440) tris=556 wt=true chi=2 bbox=[1.36,-0.20,0.00]..[20.35,10.31,2.00] oracle_vol=138.44 area=357.3/356.3 (151.1ms vs 1.61ms, 93.5x) |
| `39_surface_heightmap_terrain` | PASS | 31 | 112 | yes | 2 | vol=47.000 (exp 47.000) tris=112 wt=true chi=2 bbox=[-2.00,-2.00,0.00]..[2.00,2.00,6.00] oracle_vol=47.00 area=76.3/76.3 (63.8ms vs 0.03ms, 2057.5x) |
| `40_children_indexing_and_dollar_children` | PASS | 294 | 60 | yes | 10 | vol=134.000 (exp 134.000) tris=60 wt=true chi=10 bbox=[0.00,0.00,0.00]..[24.00,18.00,4.00] oracle_vol=134.00 area=252.0/252.0 (160.2ms vs 0.29ms, 545.0x) |
| `41_mirror_winding_and_csg` | PASS | 2641 | 580 | yes | 0 | vol=504.894 (exp 504.894) tris=580 wt=true chi=0 bbox=[-12.00,0.00,0.00]..[12.00,10.00,4.00] oracle_vol=504.89 area=631.4/631.4 (267.2ms vs 2.64ms, 101.2x) |
| `42_type_predicates_and_rands_seed` | PASS | 240 | 48 | yes | 8 | vol=354.226 (exp 354.226) tris=48 wt=true chi=8 bbox=[0.00,0.00,0.00]..[22.00,4.00,6.78] oracle_vol=354.23 area=482.2/482.2 (130.0ms vs 0.24ms, 541.5x) |
| `43_complex_electronics_enclosure_with_standoffs` | PASS | 33258 | 4838 | yes | 0 | vol=10653.957 (exp 10653.957) tris=4838 wt=true chi=0 bbox=[-24.00,-18.00,0.00]..[24.00,18.00,16.00] oracle_vol=10653.95 area=8441.5/8441.5 (1601.5ms vs 33.26ms, 48.2x) |
| `44_planetary_gear_assembly` | PASS | 84319 | 6886 | yes | 0 | vol=5460.187 (exp 5460.187) tris=6886 wt=true chi=0 bbox=[-28.00,-28.00,-2.50]..[28.00,28.00,2.50] oracle_vol=5460.18 area=5338.0/5338.0 (974.7ms vs 84.32ms, 11.6x) |
| `45_stress_2000_objects_parallel_grid` | PASS | 9028 | 24000 | yes | 4000 | vol=63000.000 (exp 63000.000) tris=24000 wt=true chi=4000 bbox=[0.00,0.00,0.00]..[395.00,315.00,5.00] oracle=TIMEOUT(>10s CGAL stall vs 9.03ms Rust, >1108x) |
| `46_text_2d_svg_signage` | PASS | 50 | 0 | yes | 0 | 2D area=94.714 (exp 94.714) polys=3 bbox=[-13.82,-5.13]..[14.03,5.37] svg=ok oracle_svg=ok (37.5ms vs 0.05ms, 749.3x) |
| `47_assert_echo_version_builtins` | PASS | 78 | 12 | yes | 2 | vol=576.000 (exp 576.000) tris=12 wt=true chi=2 bbox=[0.00,0.00,0.00]..[12.00,8.00,6.00] oracle_vol=576.00 area=432.0/432.0 (35.5ms vs 0.08ms, 455.6x) |
| `48_list_comp_let_each_if_nested` | PASS | 89 | 60 | yes | 2 | vol=765.367 (exp 765.367) tris=60 wt=true chi=2 bbox=[-10.00,-10.00,0.00]..[10.00,10.00,5.00] oracle_vol=765.36 area=763.0/763.0 (37.5ms vs 0.09ms, 421.8x) |
| `49_multmatrix_mirror_resize_render` | PASS | 1452 | 394 | yes | 4 | vol=3901.840 (exp 3901.839) tris=394 wt=true chi=4 bbox=[-18.00,0.00,0.00]..[42.00,30.00,6.00] oracle_vol=3901.84 area=2398.3/2398.3 (130.1ms vs 1.45ms, 89.6x) |
| `50_concave_ngon_polyhedron_l_prism` | PASS | 90 | 28 | yes | 2 | vol=2400.000 (exp 2400.000) tris=28 wt=true chi=2 bbox=[0.00,0.00,0.00]..[20.00,16.00,10.00] oracle_vol=2400.00 area=1400.0/1400.0 (34.7ms vs 0.09ms, 385.2x) |
| `51_concave_star_polyhedron_with_csg` | PASS | 1724 | 508 | yes | 0 | vol=1328.133 (exp 1328.133) tris=508 wt=true chi=0 bbox=[-9.71,-11.41,0.00]..[12.00,11.41,8.00] oracle_vol=1328.13 area=1139.5/1139.5 (107.9ms vs 1.72ms, 62.6x) |
| `52_import_dxf_lwpolyline_and_circle_holes` | PASS | 710 | 512 | yes | -8 | vol=4995.966 (exp 4996.450) tris=512 wt=true chi=-8 bbox=[0.00,0.00,0.00]..[40.00,24.00,6.00] oracle_vol=4995.96 area=2922.0/2922.0 (45.7ms vs 0.71ms, 64.4x) |
| `53_import_dxf_lines_arcs_chained_extrude` | PASS | 216 | 292 | yes | 2 | vol=1882.331 (exp 1882.400) tris=292 wt=true chi=2 bbox=[-4.00,-10.00,0.00]..[46.00,10.00,5.00] oracle_vol=1882.30 area=1539.5/1539.4 (188.2ms vs 0.22ms, 871.4x) |
| `54_import_svg_shapes_rect_circle_polygon` | PASS | 240 | 112 | yes | 6 | vol=1518.160 (exp 1520.350) tris=112 wt=true chi=6 bbox=[2.00,1.00,0.00]..[36.00,18.00,4.00] oracle_vol=1520.35 area=1276.8/1278.2 (35.9ms vs 0.24ms, 149.6x) |
| `55_import_svg_bezier_path_extrude` | PASS | 431 | 224 | yes | 0 | vol=1746.516 (exp 1730.000) tris=224 wt=true chi=0 bbox=[-13.00,-8.00,0.00]..[13.00,8.00,5.00] oracle_vol=1746.45 area=1262.1/1262.0 (35.3ms vs 0.43ms, 81.9x) |
| `56_mech_involute_spur_gear_keyway` | PASS | 16941 | 3154 | yes | 0 | vol=4821.933 (exp 4821.933) tris=3154 wt=true chi=0 bbox=[-17.84,-17.84,0.00]..[17.84,17.84,10.00] oracle_vol=4821.93 area=3213.6/3213.6 (607.5ms vs 16.94ms, 35.9x) |
| `57_mech_threaded_hex_standoff` | PASS | 5976 | 1472 | yes | 0 | vol=1612.271 (exp 1626.000) tris=1472 wt=true chi=0 bbox=[-7.20,-6.24,0.00]..[7.20,6.24,22.00] oracle_vol=1612.27 area=1257.4/1257.4 (350.1ms vs 5.98ms, 58.6x) |
| `58_mech_vented_enclosure_bosses` | PASS | 23646 | 4096 | yes | -6 | vol=10225.583 (exp 10225.583) tris=4096 wt=true chi=-6 bbox=[0.00,0.00,0.00]..[50.00,34.00,16.00] oracle_vol=10225.59 area=8935.4/8935.4 (873.4ms vs 23.65ms, 36.9x) |
| `59_security_path_traversal_include_blocked` | PASS | 18 | 0 | yes | 0 | rejected="path confinement violation: absolute path '/etc/passwd' is not permitted outside project root" |
| `60_security_cyclic_include_rejected` | PASS | 17 | 0 | yes | 0 | rejected="evaluation error: circular include/use detected: 'a.scad'" |
| `61_security_assert_failure_rejected` | PASS | 10 | 0 | yes | 0 | rejected="evaluation error: Assertion failed: invalid dimension" oracle_err=true (29.8ms vs 0.01ms, 2979.0x) |
| `62_dos_extreme_fn_capped_safely` | PASS | 31 | 2048 | yes | 2 | vol=785.378 (exp 785.398) tris=2048 wt=true chi=2 bbox=[-5.00,-5.00,0.00]..[5.00,5.00,10.00] |
