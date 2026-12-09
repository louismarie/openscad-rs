# Parity Scoreboard — openscad-rs

Upstream target: `openscad/openscad (C++/CGAL)`

**Recorded Corpus Score:** `35/35` (100.0%)
**Live Upstream Oracle:** docker `openscad/openscad:latest` (OpenSCAD version 2021.01) — total Rust `47.55 ms` vs OpenSCAD C++/CGAL `24211.90 ms` (**509.2x** overall)

| Case | Status | Rust (us) | Tris | Watertight | Euler | Detail |
|---|---|---:|---:|:---:|---:|---|
| `01_cube_and_translate` | PASS | 47 | 12 | yes | 2 | vol=6000.000 (exp 6000.000) tris=12 wt=true chi=2 bbox=[5.00,0.00,0.00]..[15.00,20.00,30.00] oracle_vol=6000.00 area=2200.0/2200.0 (40.5ms vs 0.05ms, 862.2x) |
| `02_centered_cube_scaled` | PASS | 9 | 12 | yes | 2 | vol=1000.000 (exp 1000.000) tris=12 wt=true chi=2 bbox=[-10.00,-5.00,-2.50]..[10.00,5.00,2.50] oracle_vol=1000.00 area=700.0/700.0 (32.1ms vs 0.01ms, 3566.9x) |
| `03_sphere_fn32` | PASS | 40 | 960 | yes | 2 | vol=4121.942 (exp 4121.942) tris=960 wt=true chi=2 bbox=[-10.00,-10.00,-10.00]..[10.00,10.00,10.00] oracle_vol=4121.99 area=1246.6/1246.6 (42.2ms vs 0.04ms, 1053.9x) |
| `04_cylinder_frustum_centered` | PASS | 16 | 128 | yes | 2 | vol=3641.686 (exp 3641.686) tris=128 wt=true chi=2 bbox=[-10.00,-10.00,-10.00]..[10.00,10.00,10.00] oracle_vol=3641.69 area=1359.8/1359.8 (44.1ms vs 0.02ms, 2756.6x) |
| `05_nested_transforms` | PASS | 26 | 12 | yes | 2 | vol=192.000 (exp 192.000) tris=12 wt=true chi=2 bbox=[4.00,-3.00,0.00]..[10.00,5.00,4.00] oracle_vol=192.00 area=208.0/208.0 (35.8ms vs 0.03ms, 1378.3x) |
| `06_for_loop_bolt_circle` | PASS | 190 | 576 | yes | 12 | vol=745.399 (exp 745.399) tris=576 wt=true chi=12 bbox=[-22.00,-19.32,-5.00]..[22.00,19.32,5.00] oracle_vol=745.40 area=900.9/900.9 (446.6ms vs 0.19ms, 2350.6x) |
| `07_for_loop_linear_array` | PASS | 170 | 60 | yes | 10 | vol=360.000 (exp 360.000) tris=60 wt=true chi=10 bbox=[0.00,0.00,0.00]..[54.00,4.00,3.00] oracle_vol=360.00 area=540.0/540.0 (96.4ms vs 0.17ms, 567.1x) |
| `08_if_else_let_math` | PASS | 60 | 12 | yes | 2 | vol=1200.000 (exp 1200.000) tris=12 wt=true chi=2 bbox=[0.00,0.00,0.00]..[5.00,10.00,24.00] oracle_vol=1200.00 area=820.0/820.0 (31.7ms vs 0.06ms, 527.9x) |
| `09_user_modules_functions` | PASS | 179 | 24 | yes | 4 | vol=160.000 (exp 160.000) tris=24 wt=true chi=4 bbox=[-25.00,0.00,0.00]..[25.00,4.00,2.00] oracle_vol=160.00 area=272.0/272.0 (64.6ms vs 0.18ms, 361.1x) |
| `10_linear_extrude_2d` | PASS | 120 | 136 | yes | 4 | vol=979.431 (exp 979.431) tris=136 wt=true chi=4 bbox=[-4.00,-4.00,-5.00]..[24.00,4.00,5.00] oracle_vol=979.43 area=726.8/726.8 (113.4ms vs 0.12ms, 945.3x) |
| `11_linear_extrude_twist_scale` | PASS | 34 | 388 | yes | 2 | vol=1510.921 (exp 1512.000) tris=388 wt=true chi=2 bbox=[-6.86,-6.86,0.00]..[6.86,6.86,18.00] oracle_vol=1543.88 area=862.4/884.9 (43.9ms vs 0.03ms, 1291.4x) |
| `12_union_overlapping_cubes` | PASS | 254 | 28 | yes | 2 | vol=1500.000 (exp 1500.000) tris=28 wt=true chi=2 bbox=[0.00,0.00,0.00]..[15.00,10.00,10.00] oracle_vol=1500.00 area=800.0/800.0 (111.2ms vs 0.25ms, 437.7x) |
| `13_difference_drilled_block` | PASS | 2480 | 478 | yes | 0 | vol=3500.569 (exp 3500.569) tris=478 wt=true chi=0 bbox=[-10.00,-10.00,-5.00]..[10.00,10.00,5.00] oracle_vol=3500.57 area=1751.0/1751.0 (121.0ms vs 2.48ms, 48.8x) |
| `14_difference_hollow_tube` | PASS | 4765 | 976 | yes | 0 | vol=5993.175 (exp 5993.175) tris=976 wt=true chi=0 bbox=[-10.00,-10.00,-15.00]..[10.00,10.00,15.00] oracle_vol=5993.18 area=3410.6/3410.6 (171.0ms vs 4.76ms, 35.9x) |
| `15_intersection_overlapping_cubes` | PASS | 159 | 26 | yes | 2 | vol=336.000 (exp 336.000) tris=26 wt=true chi=2 bbox=[4.00,3.00,2.00]..[10.00,10.00,10.00] oracle_vol=336.00 area=292.0/292.0 (64.3ms vs 0.16ms, 404.6x) |
| `16_polyhedron_pyramid` | PASS | 39 | 6 | yes | 2 | vol=2000.000 (exp 2000.000) tris=6 wt=true chi=2 bbox=[-10.00,-10.00,0.00]..[10.00,10.00,15.00] oracle_vol=2000.00 area=1121.1/1121.1 (55.6ms vs 0.04ms, 1425.0x) |
| `17_csg_mounting_plate` | PASS | 11370 | 1320 | yes | -6 | vol=13729.141 (exp 13729.141) tris=1320 wt=true chi=-6 bbox=[-30.00,-20.00,-3.00]..[30.00,20.00,3.00] oracle_vol=13729.14 area=6227.5/6227.5 (440.9ms vs 11.37ms, 38.8x) |
| `18_stress_grid_500_objects` | PASS | 2535 | 6000 | yes | 1000 | vol=32000.000 (exp 32000.000) tris=6000 wt=true chi=1000 bbox=[0.00,0.00,0.00]..[244.00,194.00,4.00] oracle=TIMEOUT(>10s CGAL stall vs 2.54ms Rust, >3950x) |
| `19_include_and_use_library` | PASS | 222 | 24 | yes | 4 | vol=760.000 (exp 760.000) tris=24 wt=true chi=4 bbox=[0.00,0.00,0.00]..[35.00,10.00,4.00] oracle_vol=760.00 area=708.0/708.0 (81.4ms vs 0.22ms, 366.5x) |
| `20_rotate_extrude_torus` | PASS | 32 | 256 | yes | 0 | vol=1498.294 (exp 1498.293) tris=256 wt=true chi=0 bbox=[-12.00,-12.00,-3.00]..[12.00,12.00,3.00] oracle_vol=1498.30 area=1252.2/1252.2 (52.2ms vs 0.03ms, 1631.6x) |
| `21_rotate_extrude_partial_180` | PASS | 27 | 132 | yes | 2 | vol=749.147 (exp 749.147) tris=132 wt=true chi=2 bbox=[-12.00,0.00,-3.00]..[12.00,12.00,3.00] oracle_vol=749.15 area=674.1/674.1 (52.1ms vs 0.03ms, 1931.3x) |
| `22_rotate_extrude_partial_270_flange` | PASS | 27 | 148 | yes | 2 | vol=1217.485 (exp 1217.485) tris=148 wt=true chi=2 bbox=[-10.00,-10.00,0.00]..[10.00,10.00,8.00] oracle_vol=1217.48 area=886.4/886.4 (73.4ms vs 0.03ms, 2719.7x) |
| `23_hull_rounded_bar` | PASS | 2113 | 132 | yes | 2 | vol=1668.217 (exp 1668.215) tris=132 wt=true chi=2 bbox=[-15.00,-5.00,-3.00]..[15.00,5.00,3.00] oracle_vol=1668.22 area=984.3/984.3 (89.1ms vs 2.11ms, 42.2x) |
| `24_hull_4corner_plate` | PASS | 1755 | 108 | yes | 2 | vol=4710.583 (exp 4710.896) tris=108 wt=true chi=2 bbox=[-20.00,-15.00,-2.00]..[20.00,15.00,2.00] oracle_vol=4710.58 area=2880.6/2880.6 (451.9ms vs 1.75ms, 257.5x) |
| `25_offset_rounded_extrude` | PASS | 42 | 108 | yes | 2 | vol=2063.715 (exp 2064.180) tris=108 wt=true chi=2 bbox=[-11.00,-8.00,0.00]..[11.00,8.00,6.00] oracle_vol=2063.72 area=1112.7/1112.7 (48.5ms vs 0.04ms, 1154.1x) |
| `26_offset_chamfer_extrude` | PASS | 24 | 28 | yes | 2 | vol=966.274 (exp 966.274) tris=28 wt=true chi=2 bbox=[-7.00,-7.00,0.00]..[7.00,7.00,5.00] oracle_vol=966.27 area=652.8/652.8 (41.9ms vs 0.02ms, 1746.3x) |
| `27_import_stl_csg_drill` | PASS | 1700 | 360 | yes | 0 | vol=3503.067 (exp 3502.932) tris=360 wt=true chi=0 bbox=[-10.00,-10.00,-5.00]..[10.00,10.00,5.00] oracle_vol=3503.07 area=1751.2/1751.2 (152.0ms vs 1.70ms, 89.4x) |
| `28_projection_cut_svg` | PASS | 1757 | 0 | yes | 0 | 2D area=350.307 (exp 350.293) polys=1 bbox=[-10.00,-10.00]..[10.00,10.00] svg=ok oracle_svg=ok (401.0ms vs 1.76ms, 228.2x) |
| `29_projection_silhouette_svg` | PASS | 437 | 0 | yes | 0 | 2D area=175.000 (exp 175.000) polys=1 bbox=[0.00,0.00]..[15.00,15.00] svg=ok oracle_svg=ok (52.6ms vs 0.44ms, 120.5x) |
| `30_3mf_export_bracket` | PASS | 2437 | 494 | yes | 0 | vol=2832.190 (exp 2832.227) tris=494 wt=true chi=0 bbox=[0.00,0.00,0.00]..[30.00,16.00,20.00] oracle_vol=2832.19 area=1987.3/1987.3 (178.5ms vs 2.44ms, 73.2x) |
| `31_echo_assert_builtins` | PASS | 141 | 12 | yes | 2 | vol=1950.000 (exp 1950.000) tris=12 wt=true chi=2 bbox=[0.00,0.00,0.00]..[15.00,10.00,13.00] oracle_vol=1950.00 area=950.0/950.0 (52.3ms vs 0.14ms, 370.7x) |
| `32_resize_and_nonuniform_extrude` | PASS | 146 | 80 | yes | 4 | vol=6752.000 (exp 6752.000) tris=80 wt=true chi=4 bbox=[0.00,-3.00,0.00]..[34.00,40.00,12.00] oracle_vol=6752.00 area=2882.2/2882.2 (77.1ms vs 0.15ms, 527.8x) |
| `33_parametric_spur_gear` | PASS | 4930 | 1168 | yes | 0 | vol=2908.175 (exp 2908.175) tris=1168 wt=true chi=0 bbox=[-15.86,-15.86,-2.50]..[15.86,15.86,2.50] oracle_vol=2908.17 area=2041.6/2041.6 (265.0ms vs 4.93ms, 53.7x) |
| `34_stress_grid_2000_objects` | PASS | 6562 | 24000 | yes | 4000 | vol=54000.000 (exp 54000.000) tris=24000 wt=true chi=4000 bbox=[0.00,0.00,0.00]..[395.00,315.00,3.00] oracle=TIMEOUT(>10s CGAL stall vs 6.56ms Rust, >1529x) |
| `35_parametric_enclosure` | PASS | 2703 | 558 | yes | 2 | vol=7624.093 (exp 7624.093) tris=558 wt=true chi=2 bbox=[-20.00,-15.00,0.00]..[20.00,15.00,14.00] oracle_vol=7624.08 area=5488.2/5488.2 (142.5ms vs 2.70ms, 52.7x) |
