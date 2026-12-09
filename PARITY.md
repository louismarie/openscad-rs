# Parity Scoreboard — openscad-rs

Upstream target: `openscad/openscad (C++/CGAL)`

**Recorded Corpus Score:** `46/46` (100.0%)
**Live Upstream Oracle:** docker `openscad/openscad:latest` (OpenSCAD version 2021.01) — total Rust `277.17 ms` vs OpenSCAD C++/CGAL `41692.24 ms` (**150.4x** overall)

| Case | Status | Rust (us) | Tris | Watertight | Euler | Detail |
|---|---|---:|---:|:---:|---:|---|
| `01_cube_and_translate` | PASS | 74 | 12 | yes | 2 | vol=6000.000 (exp 6000.000) tris=12 wt=true chi=2 bbox=[5.00,0.00,0.00]..[15.00,20.00,30.00] oracle_vol=6000.00 area=2200.0/2200.0 (38.8ms vs 0.07ms, 524.7x) |
| `02_centered_cube_scaled` | PASS | 14 | 12 | yes | 2 | vol=1000.000 (exp 1000.000) tris=12 wt=true chi=2 bbox=[-10.00,-5.00,-2.50]..[10.00,5.00,2.50] oracle_vol=1000.00 area=700.0/700.0 (38.1ms vs 0.01ms, 2720.4x) |
| `03_sphere_fn32` | PASS | 47 | 960 | yes | 2 | vol=4121.942 (exp 4121.942) tris=960 wt=true chi=2 bbox=[-10.00,-10.00,-10.00]..[10.00,10.00,10.00] oracle_vol=4121.99 area=1246.6/1246.6 (51.5ms vs 0.05ms, 1094.9x) |
| `04_cylinder_frustum_centered` | PASS | 31 | 128 | yes | 2 | vol=3641.686 (exp 3641.686) tris=128 wt=true chi=2 bbox=[-10.00,-10.00,-10.00]..[10.00,10.00,10.00] oracle_vol=3641.69 area=1359.8/1359.8 (42.8ms vs 0.03ms, 1380.4x) |
| `05_nested_transforms` | PASS | 55 | 12 | yes | 2 | vol=192.000 (exp 192.000) tris=12 wt=true chi=2 bbox=[4.00,-3.00,0.00]..[10.00,5.00,4.00] oracle_vol=192.00 area=208.0/208.0 (33.7ms vs 0.06ms, 612.1x) |
| `06_for_loop_bolt_circle` | PASS | 258 | 576 | yes | 12 | vol=745.399 (exp 745.399) tris=576 wt=true chi=12 bbox=[-22.00,-19.32,-5.00]..[22.00,19.32,5.00] oracle_vol=745.40 area=900.9/900.9 (515.6ms vs 0.26ms, 1998.4x) |
| `07_for_loop_linear_array` | PASS | 198 | 60 | yes | 10 | vol=360.000 (exp 360.000) tris=60 wt=true chi=10 bbox=[0.00,0.00,0.00]..[54.00,4.00,3.00] oracle_vol=360.00 area=540.0/540.0 (207.8ms vs 0.20ms, 1049.4x) |
| `08_if_else_let_math` | PASS | 124 | 12 | yes | 2 | vol=1200.000 (exp 1200.000) tris=12 wt=true chi=2 bbox=[0.00,0.00,0.00]..[5.00,10.00,24.00] oracle_vol=1200.00 area=820.0/820.0 (70.7ms vs 0.12ms, 570.4x) |
| `09_user_modules_functions` | PASS | 180 | 24 | yes | 4 | vol=160.000 (exp 160.000) tris=24 wt=true chi=4 bbox=[-25.00,0.00,0.00]..[25.00,4.00,2.00] oracle_vol=160.00 area=272.0/272.0 (78.4ms vs 0.18ms, 435.8x) |
| `10_linear_extrude_2d` | PASS | 133 | 136 | yes | 4 | vol=979.431 (exp 979.431) tris=136 wt=true chi=4 bbox=[-4.00,-4.00,-5.00]..[24.00,4.00,5.00] oracle_vol=979.43 area=726.8/726.8 (129.7ms vs 0.13ms, 975.2x) |
| `11_linear_extrude_twist_scale` | PASS | 37 | 388 | yes | 2 | vol=1510.921 (exp 1512.000) tris=388 wt=true chi=2 bbox=[-6.86,-6.86,0.00]..[6.86,6.86,18.00] oracle_vol=1543.88 area=862.4/884.9 (50.4ms vs 0.04ms, 1363.0x) |
| `12_union_overlapping_cubes` | PASS | 235 | 28 | yes | 2 | vol=1500.000 (exp 1500.000) tris=28 wt=true chi=2 bbox=[0.00,0.00,0.00]..[15.00,10.00,10.00] oracle_vol=1500.00 area=800.0/800.0 (115.5ms vs 0.23ms, 491.4x) |
| `13_difference_drilled_block` | PASS | 2759 | 478 | yes | 0 | vol=3500.569 (exp 3500.569) tris=478 wt=true chi=0 bbox=[-10.00,-10.00,-5.00]..[10.00,10.00,5.00] oracle_vol=3500.57 area=1751.0/1751.0 (131.3ms vs 2.76ms, 47.6x) |
| `14_difference_hollow_tube` | PASS | 5174 | 976 | yes | 0 | vol=5993.175 (exp 5993.175) tris=976 wt=true chi=0 bbox=[-10.00,-10.00,-15.00]..[10.00,10.00,15.00] oracle_vol=5993.18 area=3410.6/3410.6 (204.1ms vs 5.17ms, 39.4x) |
| `15_intersection_overlapping_cubes` | PASS | 165 | 26 | yes | 2 | vol=336.000 (exp 336.000) tris=26 wt=true chi=2 bbox=[4.00,3.00,2.00]..[10.00,10.00,10.00] oracle_vol=336.00 area=292.0/292.0 (166.5ms vs 0.17ms, 1008.9x) |
| `16_polyhedron_pyramid` | PASS | 39 | 6 | yes | 2 | vol=2000.000 (exp 2000.000) tris=6 wt=true chi=2 bbox=[-10.00,-10.00,0.00]..[10.00,10.00,15.00] oracle_vol=2000.00 area=1121.1/1121.1 (64.4ms vs 0.04ms, 1650.7x) |
| `17_csg_mounting_plate` | PASS | 22841 | 1320 | yes | -6 | vol=13729.141 (exp 13729.141) tris=1320 wt=true chi=-6 bbox=[-30.00,-20.00,-3.00]..[30.00,20.00,3.00] oracle_vol=13729.14 area=6227.5/6227.5 (809.4ms vs 22.84ms, 35.4x) |
| `18_stress_grid_500_objects` | PASS | 5525 | 6000 | yes | 1000 | vol=32000.000 (exp 32000.000) tris=6000 wt=true chi=1000 bbox=[0.00,0.00,0.00]..[244.00,194.00,4.00] oracle=TIMEOUT(>10s CGAL stall vs 5.53ms Rust, >1813x) |
| `19_include_and_use_library` | PASS | 243 | 24 | yes | 4 | vol=760.000 (exp 760.000) tris=24 wt=true chi=4 bbox=[0.00,0.00,0.00]..[35.00,10.00,4.00] oracle_vol=760.00 area=708.0/708.0 (116.3ms vs 0.24ms, 478.6x) |
| `20_rotate_extrude_torus` | PASS | 36 | 256 | yes | 0 | vol=1498.294 (exp 1498.293) tris=256 wt=true chi=0 bbox=[-12.00,-12.00,-3.00]..[12.00,12.00,3.00] oracle_vol=1498.30 area=1252.2/1252.2 (98.3ms vs 0.04ms, 2731.6x) |
| `21_rotate_extrude_partial_180` | PASS | 33 | 132 | yes | 2 | vol=749.147 (exp 749.147) tris=132 wt=true chi=2 bbox=[-12.00,0.00,-3.00]..[12.00,12.00,3.00] oracle_vol=749.15 area=674.1/674.1 (61.6ms vs 0.03ms, 1867.2x) |
| `22_rotate_extrude_partial_270_flange` | PASS | 33 | 148 | yes | 2 | vol=1217.485 (exp 1217.485) tris=148 wt=true chi=2 bbox=[-10.00,-10.00,0.00]..[10.00,10.00,8.00] oracle_vol=1217.48 area=886.4/886.4 (76.6ms vs 0.03ms, 2321.6x) |
| `23_hull_rounded_bar` | PASS | 2033 | 132 | yes | 2 | vol=1668.217 (exp 1668.215) tris=132 wt=true chi=2 bbox=[-15.00,-5.00,-3.00]..[15.00,5.00,3.00] oracle_vol=1668.22 area=984.3/984.3 (96.8ms vs 2.03ms, 47.6x) |
| `24_hull_4corner_plate` | PASS | 1776 | 108 | yes | 2 | vol=4710.583 (exp 4710.896) tris=108 wt=true chi=2 bbox=[-20.00,-15.00,-2.00]..[20.00,15.00,2.00] oracle_vol=4710.58 area=2880.6/2880.6 (363.1ms vs 1.78ms, 204.5x) |
| `25_offset_rounded_extrude` | PASS | 51 | 108 | yes | 2 | vol=2063.715 (exp 2064.180) tris=108 wt=true chi=2 bbox=[-11.00,-8.00,0.00]..[11.00,8.00,6.00] oracle_vol=2063.72 area=1112.7/1112.7 (52.6ms vs 0.05ms, 1030.5x) |
| `26_offset_chamfer_extrude` | PASS | 54 | 28 | yes | 2 | vol=966.274 (exp 966.274) tris=28 wt=true chi=2 bbox=[-7.00,-7.00,0.00]..[7.00,7.00,5.00] oracle_vol=966.27 area=652.8/652.8 (50.2ms vs 0.05ms, 929.6x) |
| `27_import_stl_csg_drill` | PASS | 1963 | 360 | yes | 0 | vol=3503.067 (exp 3502.932) tris=360 wt=true chi=0 bbox=[-10.00,-10.00,-5.00]..[10.00,10.00,5.00] oracle_vol=3503.07 area=1751.2/1751.2 (124.5ms vs 1.96ms, 63.4x) |
| `28_projection_cut_svg` | PASS | 5356 | 0 | yes | 0 | 2D area=350.307 (exp 350.293) polys=1 bbox=[-10.00,-10.00]..[10.00,10.00] svg=ok oracle_svg=ok (387.8ms vs 5.36ms, 72.4x) |
| `29_projection_silhouette_svg` | PASS | 468 | 0 | yes | 0 | 2D area=175.000 (exp 175.000) polys=1 bbox=[0.00,0.00]..[15.00,15.00] svg=ok oracle_svg=ok (34.8ms vs 0.47ms, 74.3x) |
| `30_3mf_export_bracket` | PASS | 2390 | 494 | yes | 0 | vol=2832.190 (exp 2832.227) tris=494 wt=true chi=0 bbox=[0.00,0.00,0.00]..[30.00,16.00,20.00] oracle_vol=2832.19 area=1987.3/1987.3 (137.0ms vs 2.39ms, 57.3x) |
| `31_echo_assert_builtins` | PASS | 140 | 12 | yes | 2 | vol=1950.000 (exp 1950.000) tris=12 wt=true chi=2 bbox=[0.00,0.00,0.00]..[15.00,10.00,13.00] oracle_vol=1950.00 area=950.0/950.0 (32.4ms vs 0.14ms, 231.6x) |
| `32_resize_and_nonuniform_extrude` | PASS | 153 | 80 | yes | 4 | vol=6752.000 (exp 6752.000) tris=80 wt=true chi=4 bbox=[0.00,-3.00,0.00]..[34.00,40.00,12.00] oracle_vol=6752.00 area=2882.2/2882.2 (54.0ms vs 0.15ms, 353.0x) |
| `33_parametric_spur_gear` | PASS | 7602 | 1168 | yes | 0 | vol=2908.175 (exp 2908.175) tris=1168 wt=true chi=0 bbox=[-15.86,-15.86,-2.50]..[15.86,15.86,2.50] oracle_vol=2908.17 area=2041.6/2041.6 (149.6ms vs 7.60ms, 19.7x) |
| `34_stress_grid_2000_objects` | PASS | 10327 | 24000 | yes | 4000 | vol=54000.000 (exp 54000.000) tris=24000 wt=true chi=4000 bbox=[0.00,0.00,0.00]..[395.00,315.00,3.00] oracle=TIMEOUT(>10s CGAL stall vs 10.33ms Rust, >971x) |
| `35_parametric_enclosure` | PASS | 2771 | 558 | yes | 2 | vol=7624.093 (exp 7624.093) tris=558 wt=true chi=2 bbox=[-20.00,-15.00,0.00]..[20.00,15.00,14.00] oracle_vol=7624.08 area=5488.2/5488.2 (139.9ms vs 2.77ms, 50.5x) |
| `36_minkowski_rounded_box` | PASS | 1764 | 108 | yes | 2 | vol=1662.117 (exp 1662.116) tris=108 wt=true chi=2 bbox=[-2.00,-2.00,0.00]..[22.00,12.00,5.00] oracle_vol=1662.12 area=1027.5/1027.5 (49.5ms vs 1.76ms, 28.1x) |
| `37_minkowski_sphere_bevel` | PASS | 27331 | 332 | yes | 2 | vol=1789.805 (exp 1789.805) tris=332 wt=true chi=2 bbox=[-8.00,-6.00,-5.00]..[8.00,6.00,5.00] oracle_vol=1770.41 area=805.3/803.9 (59.2ms vs 27.33ms, 2.2x) |
| `38_text_2d_and_extruded_3d` | PASS | 412 | 556 | yes | 2 | vol=139.115 (exp 138.440) tris=556 wt=true chi=2 bbox=[1.36,-0.20,0.00]..[20.35,10.31,2.00] oracle_vol=138.44 area=357.3/356.3 (3911.9ms vs 0.41ms, 9494.9x) |
| `39_surface_heightmap_terrain` | PASS | 27 | 112 | yes | 2 | vol=47.000 (exp 47.000) tris=112 wt=true chi=2 bbox=[-2.00,-2.00,0.00]..[2.00,2.00,6.00] oracle_vol=47.00 area=76.3/76.3 (37.4ms vs 0.03ms, 1386.6x) |
| `40_children_indexing_and_dollar_children` | PASS | 552 | 60 | yes | 10 | vol=134.000 (exp 134.000) tris=60 wt=true chi=10 bbox=[0.00,0.00,0.00]..[24.00,18.00,4.00] oracle_vol=134.00 area=252.0/252.0 (95.2ms vs 0.55ms, 172.4x) |
| `41_mirror_winding_and_csg` | PASS | 5814 | 580 | yes | 0 | vol=504.894 (exp 504.894) tris=580 wt=true chi=0 bbox=[-12.00,0.00,0.00]..[12.00,10.00,4.00] oracle_vol=504.89 area=631.4/631.4 (211.1ms vs 5.81ms, 36.3x) |
| `42_type_predicates_and_rands_seed` | PASS | 295 | 48 | yes | 8 | vol=354.226 (exp 354.226) tris=48 wt=true chi=8 bbox=[0.00,0.00,0.00]..[22.00,4.00,6.78] oracle_vol=354.23 area=482.2/482.2 (94.4ms vs 0.29ms, 320.1x) |
| `43_complex_electronics_enclosure_with_standoffs` | PASS | 45073 | 4136 | yes | 0 | vol=10653.957 (exp 10653.957) tris=4136 wt=true chi=0 bbox=[-24.00,-18.00,0.00]..[24.00,18.00,16.00] oracle_vol=10653.95 area=8441.5/8441.5 (1082.8ms vs 45.07ms, 24.0x) |
| `44_planetary_gear_assembly` | PASS | 118511 | 7502 | yes | 0 | vol=5460.187 (exp 5460.187) tris=7502 wt=true chi=0 bbox=[-28.00,-28.00,-2.50]..[28.00,28.00,2.50] oracle_vol=5460.18 area=5338.0/5338.0 (1322.2ms vs 118.51ms, 11.2x) |
| `45_stress_2000_objects_parallel_grid` | PASS | 4016 | 24000 | yes | 4000 | vol=63000.000 (exp 63000.000) tris=24000 wt=true chi=4000 bbox=[0.00,0.00,0.00]..[395.00,315.00,5.00] oracle=TIMEOUT(>10s CGAL stall vs 4.02ms Rust, >2492x) |
| `46_text_2d_svg_signage` | PASS | 55 | 0 | yes | 0 | 2D area=94.714 (exp 94.714) polys=3 bbox=[-13.82,-5.13]..[14.03,5.37] svg=ok oracle_svg=ok (54.6ms vs 0.06ms, 993.4x) |
