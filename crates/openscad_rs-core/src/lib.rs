#![forbid(unsafe_code)]

pub mod ast;
pub mod csg;
pub mod csg_opt;
pub mod customizer;
pub mod error;
pub mod eval;
pub mod export;
pub mod extrude;
pub mod geom2d;
pub mod hull;
pub mod import2d;
pub mod import3mf;
pub mod lexer;
pub mod math;
pub mod mesh;
pub mod minkowski;
pub mod parser;
pub mod plate;
pub mod primitives;
pub mod printability;
pub mod projection;
pub mod render;
pub mod roof;
pub mod simplify;
pub mod surface;
pub mod text;
pub mod threemf_multi;

pub use csg::{
    csg_difference, csg_difference_many, csg_intersection, csg_intersection_many, csg_union,
    csg_union_many,
};
pub use csg_opt::{
    eval_csg_tree, eval_csg_tree_unoptimized, eval_csg_tree_with_color_groups,
    extract_color_subtrees, optimize_and_eval_csg_tree, optimize_csg_tree, CsgNode, CsgOptStats,
    CsgPrimitive,
};
pub use customizer::{
    extract_customizer_params, CustomizerParam, CustomizerSpec, ParamOption, ParamType, ParamValue,
};
pub use error::{ScadError, ScadResult};
pub use eval::{
    compile_scad, compile_scad_file, compile_scad_file_ordered, compile_scad_full,
    compile_scad_raw_csg, compile_scad_with_defines, eval_scad_expr, parse_define_arg,
    CompileOptions, CompileOutput, Value,
};
pub use export::{
    export_3mf, export_dxf, export_dxf_lines, export_dxf_r12, export_obj, export_off,
    export_stl_ascii, export_stl_binary, export_svg, export_svg_with_options, import_obj,
    import_off, import_stl, inspect_3mf_zip,
};
pub use extrude::{linear_extrude, rotate_extrude, triangulate_polygon_2d};
pub use geom2d::{
    difference_2d_polygons, intersection_2d_polygons, offset_2d, project_mesh_to_2d,
    union_2d_polygons,
};
pub use hull::{convex_hull_2d, convex_hull_3d};
pub use import2d::{center_geometry_2d, import_dxf, import_svg, transform_geometry_2d};
pub use import3mf::import_3mf;
pub use math::{Aabb, Mat4, Vec2, Vec3};
pub use mesh::{
    analyze_mesh, compact_mesh, fix_t_junctions, heal_mesh, merge_many_meshes, merge_meshes,
    weld_mesh, MeshMetrics, TriangleMesh,
};
pub use minkowski::{
    decompose_convex_2d, decompose_convex_3d, is_mesh_convex, minkowski_2d, minkowski_3d,
    split_connected_components,
};
pub use plate::{
    arrange_build_plate, parse_bed_spec, split_solid_components, PlateBom, PlateOptions,
    PlateOverflowPart, PlatePartPlacement, PlateResult,
};
pub use primitives::{
    fragments_for_radius, make_box, make_circle, make_cylinder, make_cylinder_full, make_polygon,
    make_polyhedron, make_sphere, make_square, Geometry2D, Polygon2D,
};
pub use printability::{
    build_assembly_bom, check_printability, AssemblyBom, BomColorGroup, BomPart, BuildPlateFit,
    ComponentSummary, FilamentEstimate, OverhangReport, PrintCheckOptions, PrintIssue,
    PrintabilityReport, WallThicknessReport,
};
pub use projection::{
    analyze_geometry_2d, parse_openscad_svg_2d, project_solids_to_2d, DxfEntityMode,
    DxfExportOptions, ProjectionMetrics, SvgExportOptions,
};
pub use render::{
    encode_png_rgb, inspect_png, parse_camera, parse_imgsize, parse_projection, parse_shading,
    render_contact_sheet_png, render_mesh_png, CameraSpec, ContactSheetOutput, PngInfo,
    ProjectionMode, RenderOptions, RenderOutput, ShadingMode, ViewPanelMetrics,
    OPENSCAD_DEFAULT_BG, OPENSCAD_DEFAULT_COLOR,
};
pub use roof::{roof_extrude, RoofMethod};
pub use simplify::{simplify_mesh, SimplifyOptions, SimplifyReport, SimplifyResult};
pub use surface::{make_surface_from_dat, make_surface_from_png};
pub use text::{make_text_2d, measure_text_2d, TextMetricsResult, TextParams};
pub use threemf_multi::{
    build_3mf_assembly_from_groups, build_3mf_assembly_from_mesh, export_3mf_assembly,
    export_3mf_multi, format_rgba_hex, import_3mf_assembly, ThreeMfAssembly,
    ThreeMfAssemblySummary, ThreeMfMaterial, ThreeMfObjectPart, ThreeMfObjectSummary,
};

/// Translate all vertices of a mesh by `(dx, dy, dz)`.
pub fn translate_mesh(mut mesh: TriangleMesh, dx: f64, dy: f64, dz: f64) -> TriangleMesh {
    mesh.transform(&Mat4::translate(dx, dy, dz));
    mesh
}

/// Scale all vertices of a mesh by `(sx, sy, sz)` (flipping winding if determinant < 0).
pub fn scale_mesh(mut mesh: TriangleMesh, sx: f64, sy: f64, sz: f64) -> TriangleMesh {
    mesh.transform(&Mat4::scale(sx, sy, sz));
    mesh
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::collections::BTreeMap;
    use std::f64::consts::PI;

    fn assert_close(a: f64, b: f64, tol: f64) {
        assert!(
            (a - b).abs() <= tol,
            "expected {a} to be within {tol} of {b} (diff = {})",
            (a - b).abs()
        );
    }

    #[test]
    fn test_01_lexer_comments_numbers_strings() {
        let src = r#"
            // line comment
            /* block
               comment */
            x = 1.5e-2 + .5;
            s = "hello\n\"world\"";
            $fn = 32;
        "#;
        let toks = lexer::tokenize(src).unwrap();
        assert!(toks.len() > 10);
    }

    #[test]
    fn test_02_arithmetic_and_precedence() {
        let v = eval_scad_expr("", "2 + 3 * 4 - 10 / 2 + 7 % 4").unwrap();
        assert_eq!(v, Value::Number(12.0));
        let pow_neg = eval_scad_expr("", "-2 ^ 2").unwrap();
        assert_eq!(pow_neg, Value::Number(-4.0));
        let pow_r = eval_scad_expr("", "2 ^ 3 ^ 2").unwrap();
        assert_eq!(pow_r, Value::Number(512.0));
    }

    #[test]
    fn test_03_trig_and_math_builtins_degrees() {
        let s90 = eval_scad_expr("", "sin(90)").unwrap().as_num().unwrap();
        assert_close(s90, 1.0, 1e-12);
        let c180 = eval_scad_expr("", "cos(180)").unwrap().as_num().unwrap();
        assert_close(c180, -1.0, 1e-12);
        let t45 = eval_scad_expr("", "tan(45)").unwrap().as_num().unwrap();
        assert_close(t45, 1.0, 1e-12);
        let misc = eval_scad_expr(
            "",
            "sqrt(16) + abs(-3) + min(5, 2, 8) + max([1, 9, 4]) + floor(2.9) + ceil(2.1) + round(2.6) + pow(2, 5) + len([1,2,3,4])",
        )
        .unwrap()
        .as_num()
        .unwrap();
        // 4 + 3 + 2 + 9 + 2 + 3 + 3 + 32 + 4 = 62
        assert_close(misc, 62.0, 1e-12);
    }

    #[test]
    fn test_04_vectors_indexing_and_ranges() {
        let v = eval_scad_expr("a = [10, 20, 30]; b = [1, 2, 3];", "a + b * 2").unwrap();
        assert_eq!(
            v,
            Value::Vector(vec![
                Value::Number(12.0),
                Value::Number(24.0),
                Value::Number(36.0),
            ])
        );
        let dot = eval_scad_expr("a = [1, 2, 3]; b = [4, 5, 6];", "a * b").unwrap();
        assert_eq!(dot, Value::Number(32.0));
        let idx = eval_scad_expr("v = [7, 8, 9];", "v[1] + v.z").unwrap();
        assert_eq!(idx, Value::Number(17.0));
    }

    #[test]
    fn test_05_user_functions_and_recursion() {
        let src = r#"
            function fact(n) = (n <= 1) ? 1 : n * fact(n - 1);
            function add(a, b = 10) = a + b;
        "#;
        assert_eq!(
            eval_scad_expr(src, "fact(6)").unwrap(),
            Value::Number(720.0)
        );
        assert_eq!(eval_scad_expr(src, "add(5)").unwrap(), Value::Number(15.0));
        assert_eq!(
            eval_scad_expr(src, "add(b=3, a=4)").unwrap(),
            Value::Number(7.0)
        );
    }

    #[test]
    fn test_06_let_expr_and_stmt() {
        let v = eval_scad_expr("", "let (a = 3, b = a * 4) a + b").unwrap();
        assert_eq!(v, Value::Number(15.0));
        let mesh = compile_scad("let (w = 5, h = w * 2) cube([w, h, 4]);").unwrap();
        let m = analyze_mesh(&mesh);
        assert_close(m.volume, 200.0, 1e-6);
        assert!(m.is_watertight);
    }

    #[test]
    fn test_07_cube_centered_and_non_centered() {
        let m1 = analyze_mesh(&compile_scad("cube([10, 20, 30]);").unwrap());
        assert_close(m1.volume, 6000.0, 1e-6);
        assert_eq!(m1.bbox_min, [0.0, 0.0, 0.0]);
        assert_eq!(m1.bbox_max, [10.0, 20.0, 30.0]);
        assert!(m1.is_watertight);
        assert_eq!(m1.euler_characteristic, 2);

        let m2 = analyze_mesh(&compile_scad("cube(10, center=true);").unwrap());
        assert_close(m2.volume, 1000.0, 1e-6);
        assert_eq!(m2.bbox_min, [-5.0, -5.0, -5.0]);
        assert_eq!(m2.bbox_max, [5.0, 5.0, 5.0]);
        assert!(m2.is_watertight);
    }

    #[test]
    fn test_08_sphere_r_and_d_with_fn() {
        let mesh = compile_scad("sphere(d=20, $fn=32);").unwrap();
        let m = analyze_mesh(&mesh);
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 2);
        assert_close(m.bbox_min[0], -10.0, 1e-6);
        assert_close(m.bbox_max[2], 10.0, 1e-6);
        let analytic = 4.0 / 3.0 * PI * 1000.0;
        assert!((m.volume - analytic).abs() / analytic < 0.02);
    }

    #[test]
    fn test_09_cylinder_frustum_and_cone() {
        let cyl = analyze_mesh(&compile_scad("cylinder(h=10, r=5, center=true, $fn=64);").unwrap());
        assert!(cyl.is_watertight);
        assert_eq!(cyl.euler_characteristic, 2);
        let expected_poly_vol = 64.0 * 0.5 * 25.0 * (2.0 * PI / 64.0).sin() * 10.0;
        assert_close(cyl.volume, expected_poly_vol, 1e-5);
        assert_close(cyl.bbox_min[2], -5.0, 1e-6);
        assert_close(cyl.bbox_max[2], 5.0, 1e-6);

        let cone = analyze_mesh(&compile_scad("cylinder(h=12, r1=6, r2=0, $fn=32);").unwrap());
        assert!(cone.is_watertight);
        assert_eq!(cone.euler_characteristic, 2);
        let expected_cone_vol = (32.0 * 0.5 * 36.0 * (2.0 * PI / 32.0).sin()) * 12.0 / 3.0;
        assert_close(cone.volume, expected_cone_vol, 1e-5);
    }

    #[test]
    fn test_10_polyhedron_pyramid() {
        let scad = r#"
            polyhedron(
                points=[ [10,10,0],[10,-10,0],[-10,-10,0],[-10,10,0],[0,0,15] ],
                faces=[ [0,1,4],[1,2,4],[2,3,4],[3,0,4],[1,0,3],[2,1,3] ]
            );
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 2);
        // Base 20x20=400, height 15 => V = 400 * 15 / 3 = 2000
        assert_close(m.volume, 2000.0, 1e-5);
        assert_close(m.signed_volume, 2000.0, 1e-5);
    }

    #[test]
    fn test_11_transforms_rotate_mirror_multmatrix_color() {
        let scad = r#"
            color("red")
            translate([10, 0, 0])
            rotate([0, 0, 90])
            mirror([1, 0, 0])
            cube([4, 6, 8]);
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 2);
        // Mirror flips orientation; mesh.transform must flip winding so signed_volume stays positive!
        assert_close(m.signed_volume, 192.0, 1e-5);

        let mm = r#"
            multmatrix([
                [2, 0, 0, 5],
                [0, 3, 0, 0],
                [0, 0, 4, 0],
                [0, 0, 0, 1]
            ]) cube(1);
        "#;
        let m2 = analyze_mesh(&compile_scad(mm).unwrap());
        assert_close(m2.volume, 24.0, 1e-6);
        assert_close(m2.bbox_min[0], 5.0, 1e-6);
        assert_close(m2.bbox_max[0], 7.0, 1e-6);
    }

    #[test]
    fn test_12_for_loop_and_step_range() {
        let scad = r#"
            for (x = [0 : 10 : 40]) {
                translate([x, 0, 0]) cube([5, 5, 5]);
            }
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        // 5 disjoint cubes of volume 125 each = 625
        assert_close(m.volume, 625.0, 1e-5);
        assert_eq!(m.euler_characteristic, 10);
        assert_close(m.bbox_max[0], 45.0, 1e-6);
    }

    #[test]
    fn test_13_if_else_control_flow() {
        let scad = r#"
            flag = true;
            if (flag && 3 > 2) {
                cube(10);
            } else {
                cube(2);
            }
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert_close(m.volume, 1000.0, 1e-6);
    }

    #[test]
    fn test_14_user_module_with_children() {
        let scad = r#"
            module twin(sep = 20) {
                children();
                translate([sep, 0, 0]) children();
            }
            twin(15) cube([5, 5, 5]);
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        assert_close(m.volume, 250.0, 1e-6);
        assert_close(m.bbox_min[0], 0.0, 1e-6);
        assert_close(m.bbox_max[0], 20.0, 1e-6);
    }

    #[test]
    fn test_15_linear_extrude_square_circle_polygon() {
        let m_sq = analyze_mesh(
            &compile_scad("linear_extrude(height=10, center=true) square([4, 6], center=true);")
                .unwrap(),
        );
        assert!(m_sq.is_watertight);
        assert_eq!(m_sq.euler_characteristic, 2);
        assert_close(m_sq.volume, 240.0, 1e-5);
        assert_close(m_sq.bbox_min[2], -5.0, 1e-6);
        assert_close(m_sq.bbox_max[2], 5.0, 1e-6);

        // Polygon with a hole: 10x10 outer square minus 4x4 inner square = area 84, height 5 => vol 420
        let poly_hole = r#"
            linear_extrude(height=5)
            polygon(
                points=[[0,0],[10,0],[10,10],[0,10], [3,3],[7,3],[7,7],[3,7]],
                paths=[[0,1,2,3], [4,5,6,7]]
            );
        "#;
        let m_hole = analyze_mesh(&compile_scad(poly_hole).unwrap());
        assert!(m_hole.is_watertight);
        assert_eq!(m_hole.euler_characteristic, 0); // genus 1!
        assert_close(m_hole.volume, 420.0, 1e-5);
    }

    #[test]
    fn test_16_linear_extrude_twist_and_scale() {
        let scad = r#"
            linear_extrude(height=12, twist=90, scale=0.5, slices=16)
            square([10, 10], center=true);
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 2);
        // Exact upstream OpenSCAD CGAL parity (132 facets, vol=721.735)
        assert_eq!(m.triangle_count, 132);
        assert_close(m.volume, 721.735, 1e-2);
    }

    #[test]
    fn test_17_csg_union_overlapping_cubes() {
        let scad = r#"
            union() {
                cube([10, 10, 10]);
                translate([5, 0, 0]) cube([10, 10, 10]);
            }
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 2);
        assert_close(m.signed_volume, 1500.0, 1e-3);
        assert_close(m.bbox_min[0], 0.0, 1e-6);
        assert_close(m.bbox_max[0], 15.0, 1e-6);
    }

    #[test]
    fn test_18_csg_difference_drilled_block() {
        let scad = r#"
            difference() {
                cube([20, 20, 10], center=true);
                cylinder(h=14, r=4, center=true, $fn=32);
            }
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 0);
        let v_block = 4000.0;
        let v_cyl = 32.0 * 0.5 * 16.0 * (2.0 * PI / 32.0).sin() * 10.0;
        assert_close(m.signed_volume, v_block - v_cyl, 1e-2);
    }

    #[test]
    fn test_19_csg_difference_exact_coplanar_height() {
        let scad = r#"
            difference() {
                cube([20, 20, 10], center=true);
                cube([10, 10, 10], center=true);
            }
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 0);
        assert_close(m.signed_volume, 3000.0, 1e-2);
    }

    #[test]
    fn test_20_csg_difference_hollow_tube() {
        let scad = r#"
            difference() {
                cylinder(h=30, r=10, center=true, $fn=32);
                cylinder(h=34, r=6, center=true, $fn=32);
            }
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 0);
        let sin_a = (2.0 * PI / 32.0).sin();
        let v_outer = 32.0 * 0.5 * 100.0 * sin_a * 30.0;
        let v_inner = 32.0 * 0.5 * 36.0 * sin_a * 30.0;
        assert_close(m.signed_volume, v_outer - v_inner, 1e-1);
    }

    #[test]
    fn test_21_csg_intersection_overlapping_cubes() {
        let scad = r#"
            intersection() {
                cube([10, 10, 10]);
                translate([4, 3, 2]) cube([10, 10, 10]);
            }
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 2);
        assert_close(m.signed_volume, 6.0 * 7.0 * 8.0, 1e-3);
        assert_close(m.bbox_min[0], 4.0, 1e-5);
        assert_close(m.bbox_max[0], 10.0, 1e-5);
    }

    #[test]
    fn test_22_csg_disjoint_intersection_is_empty() {
        let scad = r#"
            intersection() {
                cube(5);
                translate([20, 0, 0]) cube(5);
            }
        "#;
        let mesh = compile_scad(scad).unwrap();
        assert!(mesh.is_empty());
    }

    #[test]
    fn test_23_cli_defines_override_top_level_vars() {
        let scad = "w = 10; h = 2; cube([w, w, h]);";
        let mut defines = BTreeMap::new();
        defines.insert("w".to_string(), "5".to_string());
        defines.insert("h".to_string(), "4".to_string());
        let m = analyze_mesh(&compile_scad_with_defines(scad, &defines).unwrap());
        assert_close(m.volume, 100.0, 1e-6);
    }

    #[test]
    fn test_24_stl_binary_and_ascii_roundtrip() {
        let mesh = compile_scad("translate([1, 2, 3]) cube([4, 5, 6]);").unwrap();
        let orig = analyze_mesh(&mesh);

        let bin = export_stl_binary(&mesh);
        assert_eq!(bin.len(), 84 + 50 * mesh.triangles.len());
        let from_bin = import_stl(&bin).unwrap();
        let m_bin = analyze_mesh(&from_bin);
        assert_close(m_bin.volume, orig.volume, 1e-3);
        assert!(m_bin.is_watertight);

        let ascii = export_stl_ascii(&mesh, "test_cube");
        assert!(ascii.starts_with("solid test_cube\n"));
        assert!(ascii.contains("endsolid test_cube\n"));
        let from_ascii = import_stl(ascii.as_bytes()).unwrap();
        let m_ascii = analyze_mesh(&from_ascii);
        assert_close(m_ascii.volume, orig.volume, 1e-3);
        assert!(m_ascii.is_watertight);
    }

    #[test]
    fn test_25_obj_export_format() {
        let mesh = make_box(2.0, 3.0, 4.0, false);
        let obj = export_obj(&mesh);
        let v_lines = obj.lines().filter(|l| l.starts_with("v ")).count();
        let f_lines = obj.lines().filter(|l| l.starts_with("f ")).count();
        assert_eq!(v_lines, 8);
        assert_eq!(f_lines, 12);
    }

    #[test]
    fn test_26_list_comprehension_and_concat() {
        let v = eval_scad_expr("", "[for (i = [0:4]) if (i % 2 == 0) i * 10]").unwrap();
        assert_eq!(
            v,
            Value::Vector(vec![
                Value::Number(0.0),
                Value::Number(20.0),
                Value::Number(40.0),
            ])
        );
    }

    #[test]
    fn test_27_recursion_limit_never_panics() {
        let scad = "function boom(n) = boom(n + 1); cube(boom(0));";
        let err = compile_scad(scad).unwrap_err();
        assert!(matches!(err, ScadError::LimitExceeded(_)));
    }

    #[test]
    fn test_28_deterministic_output() {
        let scad = r#"
            difference() {
                cube([20, 20, 10], center=true);
                cylinder(h=14, r=4, center=true, $fn=16);
            }
        "#;
        let b1 = export_stl_binary(&compile_scad(scad).unwrap());
        let b2 = export_stl_binary(&compile_scad(scad).unwrap());
        assert_eq!(b1, b2);
    }

    #[test]
    fn test_29_include_and_use_semantics_and_cycle_guard() {
        let mut vfiles = BTreeMap::new();
        vfiles.insert(
            "lib_geom.scad".to_string(),
            b"BASE_H = 4;\nfunction double_it(x) = x * 2;\nmodule pillar(r=2) { cylinder(h=BASE_H, r=r, $fn=16); }\ncube([10, 10, BASE_H]);\n".to_vec(),
        );
        vfiles.insert(
            "lib_use.scad".to_string(),
            b"SECRET_W = 6;\nfunction calc_h(k) = k * 3;\nmodule bar(len=10) { cube([len, SECRET_W, 2]); }\ncube([99, 99, 99]);\n".to_vec(),
        );

        // `include` brings top-level geometry + vars + functions/modules
        let opts_inc = CompileOptions {
            virtual_files: vfiles.clone(),
            ..Default::default()
        };
        let out_inc = compile_scad_full(
            "include <lib_geom.scad>\ntranslate([20, 0, 0]) cube([double_it(2), 5, BASE_H]);",
            &opts_inc,
        )
        .unwrap();
        let m_inc = analyze_mesh(&out_inc.mesh);
        // 10*10*4 = 400 + 4*5*4 = 80 => 480
        assert_close(m_inc.volume, 480.0, 1e-4);
        assert!(m_inc.is_watertight);

        // `use` imports ONLY functions/modules (with private library vars), NO top-level geometry (99x99x99 skipped!)
        let out_use = compile_scad_full(
            "use <lib_use.scad>\nbar(calc_h(4));\n// SECRET_W must NOT leak into caller scope:\nassert(is_undef(SECRET_W));",
            &opts_inc,
        )
        .unwrap();
        let m_use = analyze_mesh(&out_use.mesh);
        // bar(12) => 12 * 6 * 2 = 144
        assert_close(m_use.volume, 144.0, 1e-4);
        assert!(m_use.is_watertight);

        // Cycle guard must return Err instead of recursing forever
        let mut cyc = BTreeMap::new();
        cyc.insert("a.scad".to_string(), b"include <b.scad>\ncube(1);".to_vec());
        cyc.insert("b.scad".to_string(), b"include <a.scad>\ncube(2);".to_vec());
        let opts_cyc = CompileOptions {
            virtual_files: cyc,
            ..Default::default()
        };
        assert!(compile_scad_full("include <a.scad>", &opts_cyc).is_err());
    }

    #[test]
    fn test_30_rotate_extrude_full_partial_and_axis_touching() {
        // Full 360-deg rectangular ring torus: x in [8, 12], y in [-3, 3] => cross section 4x6=24
        let torus = compile_scad(
            "rotate_extrude(angle=360, $fn=32) translate([10, 0, 0]) square([4, 6], center=true);",
        )
        .unwrap();
        let mt = analyze_mesh(&torus);
        assert!(mt.is_watertight);
        assert_eq!(mt.euler_characteristic, 0); // genus 1 torus
        let n = 32.0f64;
        // Exact polygonal torus volume = n * 0.5 * sin(2*pi/n) * (12^2 - 8^2) * 6
        let exp_full = n * 0.5 * (2.0 * PI / n).sin() * (144.0 - 64.0) * 6.0;
        assert_close(mt.signed_volume, exp_full, 1e-2);

        // Partial 180-deg arc with watertight end caps
        let half = compile_scad(
            "rotate_extrude(angle=180, $fn=32) translate([10, 0, 0]) square([4, 6], center=true);",
        )
        .unwrap();
        let mh = analyze_mesh(&half);
        assert!(mh.is_watertight);
        assert_eq!(mh.euler_characteristic, 2);
        assert_close(mh.signed_volume, exp_full / 2.0, 1e-2);
        assert_close(mh.bbox_min[1], 0.0, 1e-6);

        // Axis-touching triangle -> cone (x=0 pole welded)
        let cone =
            compile_scad("rotate_extrude($fn=24) polygon(points=[[0,0],[5,0],[0,10]]);").unwrap();
        let mc = analyze_mesh(&cone);
        assert!(mc.is_watertight);
        assert_eq!(mc.euler_characteristic, 2);
        let exp_cone = 24.0 * 0.5 * 25.0 * (2.0 * PI / 24.0).sin() * 10.0 / 3.0;
        assert_close(mc.signed_volume, exp_cone, 1e-2);
    }

    #[test]
    fn test_31_convex_hull_3d_and_2d() {
        // 3D hull of two cylinders -> stadium bar: area = pi*r^2 + 2*r*L
        let scad = r#"
            hull() {
                translate([-10, 0, 0]) cylinder(h=6, r=5, center=true, $fn=32);
                translate([10, 0, 0]) cylinder(h=6, r=5, center=true, $fn=32);
            }
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 2);
        let poly_circle_area = 32.0 * 0.5 * 25.0 * (2.0 * PI / 32.0).sin();
        let expected_vol = (poly_circle_area + 20.0 * 10.0) * 6.0;
        assert_close(m.signed_volume, expected_vol, 2.0);
        assert_close(m.bbox_min[0], -15.0, 1e-4);
        assert_close(m.bbox_max[0], 15.0, 1e-4);

        // 2D hull extruded
        let scad2d = r#"
            linear_extrude(height=4)
            hull() {
                translate([0, 0]) circle(r=5, $fn=32);
                translate([20, 0]) circle(r=5, $fn=32);
            }
        "#;
        let m2 = analyze_mesh(&compile_scad(scad2d).unwrap());
        assert!(m2.is_watertight);
        assert_eq!(m2.euler_characteristic, 2);
        assert_close(
            m2.signed_volume,
            (poly_circle_area + 20.0 * 10.0) * 4.0,
            2.0,
        );
    }

    #[test]
    fn test_32_offset_rounded_and_chamfer() {
        // Rounded square: 10x10 with r=2 => area = 100 + 4*20 + pi*4 ≈ 192.566
        let scad_r = "linear_extrude(height=5) offset(r=2, $fn=32) square([10, 10], center=true);";
        let mr = analyze_mesh(&compile_scad(scad_r).unwrap());
        assert!(mr.is_watertight);
        assert_eq!(mr.euler_characteristic, 2);
        assert_close(mr.bbox_min[0], -7.0, 1e-4);
        assert_close(mr.bbox_max[0], 7.0, 1e-4);
        assert!((mr.signed_volume - (100.0 + 80.0 + PI * 4.0) * 5.0).abs() < 3.0);

        // Chamfered square (OpenSCAD jtSquare): 14x14 minus 4 corner cuts of leg 2*(2 - sqrt(2))
        let scad_c =
            "linear_extrude(height=5) offset(delta=2, chamfer=true) square([10, 10], center=true);";
        let mc = analyze_mesh(&compile_scad(scad_c).unwrap());
        assert!(mc.is_watertight);
        assert_eq!(mc.euler_characteristic, 2);
        let cut_leg = 2.0 * (2.0 - 2.0_f64.sqrt());
        let expected_chamfer_vol = (196.0 - 2.0 * cut_leg * cut_leg) * 5.0;
        assert_close(mc.signed_volume, expected_chamfer_vol, 1e-3);

        // Negative delta inset: 10x10 with delta=-1 => 8x8, vol = 64 * 5 = 320
        let scad_in = "linear_extrude(height=5) offset(delta=-1) square([10, 10], center=true);";
        let mi = analyze_mesh(&compile_scad(scad_in).unwrap());
        assert!(mi.is_watertight);
        assert_close(mi.signed_volume, 320.0, 1e-3);
    }

    #[test]
    fn test_33_import_stl_and_csg_drill() {
        let base_stl = export_stl_binary(&make_box(20.0, 20.0, 10.0, true));
        let mut vfiles = BTreeMap::new();
        vfiles.insert("block.stl".to_string(), base_stl);
        let opts = CompileOptions {
            virtual_files: vfiles,
            ..Default::default()
        };
        let scad = r#"
            difference() {
                import("block.stl");
                cylinder(h=14, r=4, center=true, $fn=24);
            }
        "#;
        let out = compile_scad_full(scad, &opts).unwrap();
        let m = analyze_mesh(&out.mesh);
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 0);
        let v_cyl = 24.0 * 0.5 * 16.0 * (2.0 * PI / 24.0).sin() * 10.0;
        assert_close(m.signed_volume, 4000.0 - v_cyl, 0.5);
    }

    #[test]
    fn test_34_projection_svg_and_3mf_export() {
        // projection(cut=true) of drilled block -> 20x20 square minus r=4 hole
        let scad_cut = r#"
            projection(cut=true)
            difference() {
                cube([20, 20, 10], center=true);
                cylinder(h=14, r=4, center=true, $fn=24);
            }
        "#;
        let out_cut = compile_scad_full(scad_cut, &CompileOptions::default()).unwrap();
        let expected_area = 400.0 - 24.0 * 0.5 * 16.0 * (2.0 * PI / 24.0).sin();
        assert_close(out_cut.geometry_2d.total_area(), expected_area, 0.5);
        let svg = export_svg(&out_cut.geometry_2d);
        assert!(svg.contains("<svg"));
        assert!(svg.contains("fill-rule=\"evenodd\""));
        assert!(svg.contains("</svg>"));

        // projection(cut=false) silhouette of two overlapping cubes: 10x10 + 10x10 shifted [5,5] = area 175
        let scad_sil = r#"
            projection(cut=false) {
                cube([10, 10, 10]);
                translate([5, 5, 0]) cube([10, 10, 10]);
            }
        "#;
        let out_sil = compile_scad_full(scad_sil, &CompileOptions::default()).unwrap();
        assert_close(out_sil.geometry_2d.total_area(), 175.0, 0.5);

        // 3MF archive export + CRC32 + XML verification
        let mesh = compile_scad("cube([10, 20, 30]);").unwrap();
        let bytes_3mf = export_3mf(&mesh);
        let entries = inspect_3mf_zip(&bytes_3mf).unwrap();
        assert!(entries.contains_key("[Content_Types].xml"));
        assert!(entries.contains_key("_rels/.rels"));
        let model_xml = entries.get("3D/3dmodel.model").unwrap();
        assert!(model_xml.contains("<model unit=\"millimeter\""));
        assert_eq!(model_xml.matches("<vertex ").count(), 8);
        assert_eq!(model_xml.matches("<triangle ").count(), 12);
    }

    #[test]
    fn test_35_builtins_lookup_search_chr_ord_each_cfor_echo_assert_resize() {
        // norm & 2D/3D cross
        assert_close(
            eval_scad_expr("", "norm([3, 4])")
                .unwrap()
                .as_num()
                .unwrap(),
            5.0,
            1e-12,
        );
        assert_close(
            eval_scad_expr("", "cross([2, 3], [4, 5])")
                .unwrap()
                .as_num()
                .unwrap(),
            -2.0,
            1e-12,
        );
        assert_eq!(
            eval_scad_expr("", "cross([1, 0, 0], [0, 1, 0])").unwrap(),
            Value::Vector(vec![
                Value::Number(0.0),
                Value::Number(0.0),
                Value::Number(1.0),
            ])
        );

        // lookup linear interpolation & clamping
        let lk = eval_scad_expr("", "lookup(2.5, [[0, 0], [2, 10], [4, 30]])")
            .unwrap()
            .as_num()
            .unwrap();
        assert_close(lk, 15.0, 1e-12);
        let lk_lo = eval_scad_expr("", "lookup(-5, [[0, 10], [5, 20]])")
            .unwrap()
            .as_num()
            .unwrap();
        assert_close(lk_lo, 10.0, 1e-12);

        // search
        let sr = eval_scad_expr("", "search(\"a\", \"abracadabra\", 0)").unwrap();
        assert_eq!(
            sr,
            Value::Vector(vec![Value::Vector(vec![
                Value::Number(0.0),
                Value::Number(3.0),
                Value::Number(5.0),
                Value::Number(7.0),
                Value::Number(10.0),
            ])])
        );
        let sr_tbl = eval_scad_expr(
            "t = [[\"x\", 10], [\"y\", 20], [\"z\", 30]];",
            "search([\"z\", \"x\"], t, 1, 0)",
        )
        .unwrap();
        assert_eq!(
            sr_tbl,
            Value::Vector(vec![Value::Number(2.0), Value::Number(0.0)])
        );

        // chr / ord / str
        assert_eq!(
            eval_scad_expr("", "chr([72, 105])").unwrap(),
            Value::String("Hi".to_string())
        );
        assert_eq!(
            eval_scad_expr("", "ord(\"A\")").unwrap(),
            Value::Number(65.0)
        );
        assert_eq!(
            eval_scad_expr("", "str(\"v=\", 42)").unwrap(),
            Value::String("v=42".to_string())
        );

        // each + C-style for (sequential update parity with upstream OpenSCAD!)
        let pow2 = eval_scad_expr("", "[for (a = 0, b = 1; a < 20; a = b, b = a + b) a]").unwrap();
        assert_eq!(
            pow2,
            Value::Vector(vec![
                Value::Number(0.0),
                Value::Number(1.0),
                Value::Number(2.0),
                Value::Number(4.0),
                Value::Number(8.0),
                Value::Number(16.0),
            ])
        );
        let fib = eval_scad_expr(
            "",
            "[for (a = 0, b = 1, c = 1; a < 20; a = b, b = c, c = a + b) a]",
        )
        .unwrap();
        assert_eq!(
            fib,
            Value::Vector(vec![
                Value::Number(0.0),
                Value::Number(1.0),
                Value::Number(1.0),
                Value::Number(2.0),
                Value::Number(3.0),
                Value::Number(5.0),
                Value::Number(8.0),
                Value::Number(13.0),
            ])
        );
        let flattened = eval_scad_expr("", "[for (i = [1:3]) each [i, i * 10]]").unwrap();
        assert_eq!(
            flattened,
            Value::Vector(vec![
                Value::Number(1.0),
                Value::Number(10.0),
                Value::Number(2.0),
                Value::Number(20.0),
                Value::Number(3.0),
                Value::Number(30.0),
            ])
        );

        // echo capture & assert pass/fail
        let out = compile_scad_full(
            "x = 10; echo(\"dim\", val=x); assert(x == 10, \"must be 10\"); cube(x);",
            &CompileOptions::default(),
        )
        .unwrap();
        assert_eq!(out.echoes, vec!["ECHO: \"dim\", val = 10".to_string()]);
        assert_close(analyze_mesh(&out.mesh).volume, 1000.0, 1e-6);

        let fail = compile_scad_full(
            "assert(1 == 2, \"bad math\"); cube(1);",
            &CompileOptions::default(),
        );
        assert!(fail.is_err());

        // resize() with auto=true
        let resized = compile_scad("resize([20, 0, 0], auto=true) cube([5, 10, 2]);").unwrap();
        let mr = analyze_mesh(&resized);
        assert_close(mr.bbox_max[0] - mr.bbox_min[0], 20.0, 1e-6);
        assert_close(mr.bbox_max[1] - mr.bbox_min[1], 40.0, 1e-6);
        assert_close(mr.bbox_max[2] - mr.bbox_min[2], 8.0, 1e-6);
        assert_close(mr.signed_volume, 6400.0, 1e-3);
    }

    #[test]
    fn test_36_text_ttf_2d_and_3d_extrusion() {
        // Basic 3D extruded "HI" matching upstream OpenSCAD DejaVu Sans metrics
        let m_hi = analyze_mesh(
            &compile_scad(
                r#"linear_extrude(height=2) text("HI", size=10, font="DejaVu Sans", halign="left", valign="baseline", $fn=16);"#,
            )
            .unwrap(),
        );
        assert!(m_hi.is_watertight);
        assert_eq!(m_hi.euler_characteristic, 4); // two disjoint genus-0 letters
        assert_close(m_hi.bbox_min[0], 1.363, 0.05);
        assert_close(m_hi.bbox_max[0], 12.9318, 0.05);
        assert_close(m_hi.bbox_min[1], 0.0, 0.05);
        assert_close(m_hi.bbox_max[1], 10.1248, 0.05);
        assert_close(m_hi.signed_volume, 94.68, 1.0);

        // Letter "O" with inner hole => genus 1 (chi = 0)
        let m_o = analyze_mesh(
            &compile_scad(
                r#"linear_extrude(height=2) text("O", size=10, font="DejaVu Sans", $fn=16);"#,
            )
            .unwrap(),
        );
        assert!(m_o.is_watertight);
        assert_eq!(m_o.euler_characteristic, 0);
        assert_close(m_o.signed_volume, 71.49, 1.5);

        // Letter "B" with two inner holes => genus 2 (chi = -2)
        let m_b = analyze_mesh(
            &compile_scad(
                r#"linear_extrude(height=2) text("B", size=10, font="DejaVu Sans", $fn=16);"#,
            )
            .unwrap(),
        );
        assert!(m_b.is_watertight);
        assert_eq!(m_b.euler_characteristic, -2);
        assert!(m_b.signed_volume > 50.0);

        // Center alignment, right/top alignment, spacing, and directions (rtl / ttb / btt)
        let m_ctr = analyze_mesh(
            &compile_scad(
                r#"linear_extrude(height=2) text("HI", size=10, font="DejaVu Sans", halign="center", valign="center", $fn=16);"#,
            )
            .unwrap(),
        );
        assert!(m_ctr.is_watertight);
        assert!(m_ctr.bbox_min[0] < -4.0 && m_ctr.bbox_max[0] > 4.0);
        assert!(m_ctr.bbox_min[1] < -4.0 && m_ctr.bbox_max[1] > 4.0);

        let m_sp = analyze_mesh(
            &compile_scad(
                r#"linear_extrude(height=2) text("HI", size=10, font="DejaVu Sans", spacing=1.5, $fn=16);"#,
            )
            .unwrap(),
        );
        assert!(m_sp.is_watertight);
        assert!(m_sp.bbox_max[0] > m_hi.bbox_max[0] + 4.0);

        let m_ttb = analyze_mesh(
            &compile_scad(
                r#"linear_extrude(height=2) text("HI", size=10, font="DejaVu Sans", direction="ttb", $fn=16);"#,
            )
            .unwrap(),
        );
        assert!(m_ttb.is_watertight);
        assert!(m_ttb.bbox_max[1] - m_ttb.bbox_min[1] > 20.0);

        let out_2d = compile_scad_full(
            r#"text("RS", size=10, font="DejaVu Sans", halign="right", valign="bottom", direction="rtl", $fn=12);"#,
            &CompileOptions::default(),
        )
        .unwrap();
        assert!(out_2d.geometry_2d.total_area() > 40.0);
    }

    #[test]
    fn test_37_minkowski_3d_and_2d() {
        // Rounded box: cube([20,10,4]) (+) cylinder(r=2, h=1, $fn=24)
        let scad_cyl = r#"
            minkowski() {
                cube([20, 10, 4]);
                cylinder(r=2, h=1, $fn=24);
            }
        "#;
        let m1 = analyze_mesh(&compile_scad(scad_cyl).unwrap());
        assert!(m1.is_watertight);
        assert_eq!(m1.euler_characteristic, 2);
        assert_close(m1.bbox_min[0], -2.0, 1e-4);
        assert_close(m1.bbox_min[1], -2.0, 1e-4);
        assert_close(m1.bbox_min[2], 0.0, 1e-4);
        assert_close(m1.bbox_max[0], 22.0, 1e-4);
        assert_close(m1.bbox_max[1], 12.0, 1e-4);
        assert_close(m1.bbox_max[2], 5.0, 1e-4);
        assert_close(m1.signed_volume, 1662.116, 1.0);

        // Sphere-beveled box: cube([12,8,6], center=true) (+) sphere(r=2, $fn=16)
        let scad_sph = r#"
            minkowski() {
                cube([12, 8, 6], center=true);
                sphere(r=2, $fn=16);
            }
        "#;
        let m2 = analyze_mesh(&compile_scad(scad_sph).unwrap());
        assert!(m2.is_watertight);
        assert_eq!(m2.euler_characteristic, 2);
        assert_close(m2.bbox_min[0], -8.0, 1e-4);
        assert_close(m2.bbox_min[1], -6.0, 1e-4);
        assert_close(m2.bbox_min[2], -5.0, 1e-4);
        assert_close(m2.bbox_max[0], 8.0, 1e-4);
        assert_close(m2.bbox_max[1], 6.0, 1e-4);
        assert_close(m2.bbox_max[2], 5.0, 1e-4);

        // Non-convex union distributed over minkowski: (A U B) (+) C = (A (+) C) U (B (+) C)
        let scad_l = r#"
            minkowski() {
                union() {
                    cube([10, 4, 2]);
                    cube([4, 10, 2]);
                }
                cube([2, 2, 2]);
            }
        "#;
        let ml = analyze_mesh(&compile_scad(scad_l).unwrap());
        assert!(ml.is_watertight);
        assert_eq!(ml.euler_characteristic, 2);
        // [0..12]x[0..6] U [0..6]x[0..12] = area (72 + 72 - 36) = 108, height 4 => vol 432
        assert_close(ml.signed_volume, 432.0, 1e-2);

        // 2D minkowski extruded
        let scad_2d = r#"
            linear_extrude(height=3)
            minkowski() {
                square([10, 6]);
                circle(r=2, $fn=24);
            }
        "#;
        let m2d = analyze_mesh(&compile_scad(scad_2d).unwrap());
        assert!(m2d.is_watertight);
        assert_eq!(m2d.euler_characteristic, 2);
        let poly_circ = 24.0 * 0.5 * 4.0 * (2.0 * PI / 24.0).sin();
        assert_close(m2d.signed_volume, (60.0 + 64.0 + poly_circ) * 3.0, 1.0);
    }

    #[test]
    fn test_38_surface_heightmap_dat() {
        let mut vfiles = BTreeMap::new();
        vfiles.insert(
            "terrain.dat".to_string(),
            b"# comment\n1 2 3\n4 5 6\n".to_vec(),
        );
        vfiles.insert("neg.dat".to_string(), b"-2 0 1\n0 3 2\n".to_vec());
        vfiles.insert("zero.dat".to_string(), b"0 1\n2 3\n".to_vec());
        let opts = CompileOptions {
            virtual_files: vfiles,
            ..Default::default()
        };

        let out =
            compile_scad_full(r#"surface(file="terrain.dat", center=false);"#, &opts).unwrap();
        let m = analyze_mesh(&out.mesh);
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 2);
        assert_eq!(m.bbox_min, [0.0, 0.0, 0.0]);
        assert_eq!(m.bbox_max, [2.0, 1.0, 6.0]);
        assert_close(m.signed_volume, 7.0, 1e-6);

        let out_c =
            compile_scad_full(r#"surface(file="terrain.dat", center=true);"#, &opts).unwrap();
        let mc = analyze_mesh(&out_c.mesh);
        assert!(mc.is_watertight);
        assert_eq!(mc.bbox_min, [-1.0, -0.5, 0.0]);
        assert_eq!(mc.bbox_max, [1.0, 0.5, 6.0]);
        assert_close(mc.signed_volume, 7.0, 1e-6);

        let out_neg =
            compile_scad_full(r#"surface(file="neg.dat", center=false);"#, &opts).unwrap();
        let mn = analyze_mesh(&out_neg.mesh);
        assert!(mn.is_watertight);
        assert_eq!(mn.bbox_min, [0.0, 0.0, -3.0]);
        assert_eq!(mn.bbox_max, [2.0, 1.0, 3.0]);
        assert_close(mn.signed_volume, 7.75, 1e-6);

        let out_z = compile_scad_full(r#"surface(file="zero.dat", center=false);"#, &opts).unwrap();
        let mz = analyze_mesh(&out_z.mesh);
        assert!(mz.is_watertight);
        assert_eq!(mz.bbox_min, [0.0, 0.0, -1.0]);
        assert_close(mz.signed_volume, 2.5, 1e-6);
    }

    #[test]
    fn test_39_dollar_children_indexing_and_ranges() {
        let scad = r#"
            module rack(step = 10) {
                echo("n=", $children);
                for (i = [0 : $children - 1]) {
                    translate([i * step, 0, 0]) children(i);
                }
            }
            module subset_pair() {
                translate([0, 20, 0]) children([1:2]);
            }
            rack(10) {
                cube([2, 2, 2]);
                cube([3, 3, 3]);
                cube([4, 4, 4]);
            }
            subset_pair() {
                cube([1, 1, 1]);
                translate([0, 0, 0]) cube([2, 2, 2]);
                translate([10, 0, 0]) cube([3, 3, 3]);
            }
        "#;
        let out = compile_scad_full(scad, &CompileOptions::default()).unwrap();
        assert_eq!(out.echoes, vec!["ECHO: \"n=\", 3".to_string()]);
        let m = analyze_mesh(&out.mesh);
        assert!(m.is_watertight);
        // rack: 8 + 27 + 64 = 99; subset_pair(1..=2): 8 + 27 = 35 => total 134
        assert_close(m.signed_volume, 134.0, 1e-5);
    }

    #[test]
    fn test_40_rands_mt19937_type_predicates_and_let_listcomp() {
        // Exact upstream OpenSCAD MT19937 parity for seed=42
        let r = eval_scad_expr("", "rands(0, 10, 5, 42)").unwrap();
        let vals: Vec<f64> = r
            .as_vec()
            .unwrap()
            .iter()
            .map(|v| v.as_num().unwrap())
            .collect();
        let expected = [7.96543, 1.83435, 7.79691, 5.96850, 4.45833];
        assert_eq!(vals.len(), expected.len());
        for (a, b) in vals.iter().zip(expected.iter()) {
            assert_close(*a, *b, 1e-4);
        }

        // Swapped min/max & zero count
        assert_eq!(
            eval_scad_expr("", "rands(0, 10, 0, 42)").unwrap(),
            Value::Vector(Vec::new())
        );
        let r_swap = eval_scad_expr("", "rands(10, 0, 2, 42)").unwrap();
        let svals: Vec<f64> = r_swap
            .as_vec()
            .unwrap()
            .iter()
            .map(|v| v.as_num().unwrap())
            .collect();
        assert_close(svals[0], 7.96543, 1e-4);
        assert_close(svals[1], 1.83435, 1e-4);

        // Type predicates
        assert_eq!(
            eval_scad_expr(
                "",
                "[is_undef(undef), is_bool(true), is_num(3.5), is_string(\"ok\"), is_list([1,2])]"
            )
            .unwrap(),
            Value::Vector(vec![Value::Bool(true); 5])
        );
        assert_eq!(
            eval_scad_expr(
                "",
                "[is_undef(0), is_bool(1), is_num(\"1\"), is_string(1), is_list(\"a\")]"
            )
            .unwrap(),
            Value::Vector(vec![Value::Bool(false); 5])
        );

        // Recursive list comprehension with `let`
        let lc = eval_scad_expr(
            "",
            "[for (i = [1:4]) let(sq = i * i, cb = sq * i) if (sq > 2) cb]",
        )
        .unwrap();
        assert_eq!(
            lc,
            Value::Vector(vec![
                Value::Number(8.0),
                Value::Number(27.0),
                Value::Number(64.0),
            ])
        );
    }

    #[test]
    fn test_41_3mf_color_material_preservation() {
        let scad = r#"
            color("red") cube([5, 5, 5]);
            translate([10, 0, 0]) color([0, 0.5, 1, 0.5]) cube([5, 5, 5]);
        "#;
        let mesh = compile_scad(scad).unwrap();
        assert!(mesh.has_colors());
        let bytes = export_3mf(&mesh);
        let entries = inspect_3mf_zip(&bytes).unwrap();
        let xml = entries.get("3D/3dmodel.model").unwrap();
        assert!(xml.contains("<basematerials id=\"1\">"));
        assert!(xml.contains("displaycolor=\"#FF0000\""));
        assert!(xml.contains("displaycolor=\"#0080FF80\""));
        assert!(xml.contains("pid=\"1\" pindex=\"0\""));
        assert!(xml.contains("pid=\"1\" pindex=\"1\""));
        assert_eq!(xml.matches("<triangle ").count(), 24);
    }

    #[test]
    fn test_42_function_literals_is_function_version_and_echo_edge_cases() {
        assert_eq!(
            eval_scad_expr("", "version()").unwrap(),
            Value::Vector(vec![
                Value::Number(2021.0),
                Value::Number(1.0),
                Value::Number(0.0),
            ])
        );
        assert_eq!(
            eval_scad_expr("", "version_num()").unwrap(),
            Value::Number(20210100.0)
        );
        assert_eq!(
            eval_scad_expr(
                "f = function(x, y = 2) x * y; fs = [function(a) a + 10];",
                "[is_function(f), is_function(42), is_function(\"f\"), f(5), f(5, 3), fs[0](7), (function(z) z * z)(4)]"
            )
            .unwrap(),
            Value::Vector(vec![
                Value::Bool(true),
                Value::Bool(false),
                Value::Bool(false),
                Value::Number(10.0),
                Value::Number(15.0),
                Value::Number(17.0),
                Value::Number(16.0),
            ])
        );

        let out = compile_scad_full(
            "echo(); echo(a=1, b=\"hi\", c=1/0, d=0/0); cube(2);",
            &CompileOptions::default(),
        )
        .unwrap();
        assert_eq!(
            out.echoes,
            vec![
                "ECHO: ".to_string(),
                "ECHO: a = 1, b = \"hi\", c = inf, d = nan".to_string(),
            ]
        );
    }

    #[test]
    fn test_43_resize_auto_uses_min_scale_matching_upstream() {
        // sx = 30/10 = 3, sy = 20/5 = 4 => auto z scale = min(3, 4) = 3 => z: 2 -> 6
        let m1 = analyze_mesh(
            &compile_scad("resize([30, 20, 0], auto=true) cube([10, 5, 2]);").unwrap(),
        );
        assert_close(m1.bbox_max[0], 30.0, 1e-6);
        assert_close(m1.bbox_max[1], 20.0, 1e-6);
        assert_close(m1.bbox_max[2], 6.0, 1e-6);
        assert_close(m1.signed_volume, 3600.0, 1e-4);

        // sx = 20/5 = 4, sy = 30/10 = 3 => auto z scale = min(4, 3) = 3 => z: 2 -> 6
        let m2 = analyze_mesh(
            &compile_scad("resize([20, 30, 0], auto=true) cube([5, 10, 2]);").unwrap(),
        );
        assert_close(m2.bbox_max[2], 6.0, 1e-6);
        assert_close(m2.signed_volume, 3600.0, 1e-4);
    }

    #[test]
    fn test_44_concave_ngon_polyhedron_and_mixed_winding_repair() {
        // Concave L-shaped 6-gon prism of height 10: outer 10x10 minus 6x6 notch = area 64 => vol 640
        // Intentionally flip the top face winding to test per-component BFS orientation repair!
        let scad = r#"
            polyhedron(
                points = [
                    // bottom ring (z = 0)
                    [0,0,0], [10,0,0], [10,4,0], [4,4,0], [4,10,0], [0,10,0],
                    // top ring (z = 10)
                    [0,0,10], [10,0,10], [10,4,10], [4,4,10], [4,10,10], [0,10,10]
                ],
                faces = [
                    [0,1,2,3,4,5],
                    [6,7,8,9,10,11], // intentionally same winding as bottom -> repaired by BFS!
                    [0,6,7,1],
                    [1,7,8,2],
                    [2,8,9,3],
                    [3,9,10,4],
                    [4,10,11,5],
                    [5,11,6,0]
                ]
            );
        "#;
        let m = analyze_mesh(&compile_scad(scad).unwrap());
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 2);
        assert_close(m.signed_volume, 640.0, 1e-4);
    }

    #[test]
    fn test_45_dxf_import_lwpolyline_circle_and_line_arc_chaining() {
        // Closed LWPOLYLINE 20x10 rectangle with a r=2 CIRCLE hole
        let dxf = "\
0\nSECTION\n2\nENTITIES\n\
0\nLWPOLYLINE\n8\n0\n90\n4\n70\n1\n\
10\n0.0\n20\n0.0\n10\n20.0\n20\n0.0\n10\n20.0\n20\n10.0\n10\n0.0\n20\n10.0\n\
0\nCIRCLE\n8\n0\n10\n10.0\n20\n5.0\n40\n2.0\n\
0\nENDSEC\n0\nEOF\n";

        let mut vfiles = BTreeMap::new();
        vfiles.insert("plate.dxf".to_string(), dxf.as_bytes().to_vec());
        let opts = CompileOptions {
            virtual_files: vfiles,
            ..Default::default()
        };
        let out = compile_scad_full(
            "linear_extrude(height=5) import(\"plate.dxf\", $fn=32);",
            &opts,
        )
        .unwrap();
        let m = analyze_mesh(&out.mesh);
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 0); // genus 1 hole
        let hole_area = 32.0 * 0.5 * 4.0 * (2.0 * PI / 32.0).sin();
        assert_close(m.signed_volume, (200.0 - hole_area) * 5.0, 0.5);

        // Chained LINE + ARC stadium slot (length 10 between centers + semicircles of r=3)
        let dxf_slot = "\
0\nSECTION\n2\nENTITIES\n\
0\nLINE\n8\n0\n10\n0.0\n20\n-3.0\n11\n10.0\n21\n-3.0\n\
0\nARC\n8\n0\n10\n10.0\n20\n0.0\n40\n3.0\n50\n270.0\n51\n90.0\n\
0\nLINE\n8\n0\n10\n10.0\n20\n3.0\n11\n0.0\n21\n3.0\n\
0\nARC\n8\n0\n10\n0.0\n20\n0.0\n40\n3.0\n50\n90.0\n51\n270.0\n\
0\nENDSEC\n0\nEOF\n";
        let mut vf2 = BTreeMap::new();
        vf2.insert("slot.dxf".to_string(), dxf_slot.as_bytes().to_vec());
        let opts2 = CompileOptions {
            virtual_files: vf2,
            ..Default::default()
        };
        let out2 = compile_scad_full(
            "linear_extrude(height=4) import(\"slot.dxf\", $fn=32);",
            &opts2,
        )
        .unwrap();
        let m2 = analyze_mesh(&out2.mesh);
        assert!(m2.is_watertight);
        assert_eq!(m2.euler_characteristic, 2);
        let expected_area = 10.0 * 6.0 + PI * 9.0;
        assert_close(m2.signed_volume, expected_area * 4.0, 2.0);

        // Legacy POLYLINE/VERTEX/SEQEND + RECT + layer filtering
        let dxf_poly_rect = "\
0\nSECTION\n2\nENTITIES\n\
0\nPOLYLINE\n8\nkeep\n70\n1\n\
0\nVERTEX\n8\nkeep\n10\n0.0\n20\n0.0\n\
0\nVERTEX\n8\nkeep\n10\n10.0\n20\n0.0\n\
0\nVERTEX\n8\nkeep\n10\n10.0\n20\n6.0\n\
0\nVERTEX\n8\nkeep\n10\n0.0\n20\n6.0\n\
0\nSEQEND\n\
0\nRECT\n8\nkeep\n10\n20.0\n20\n0.0\n11\n25.0\n21\n4.0\n\
0\nRECT\n8\nskip\n10\n50.0\n20\n0.0\n11\n60.0\n21\n10.0\n\
0\nENDSEC\n0\nEOF\n";
        let g_keep = import_dxf(dxf_poly_rect.as_bytes(), Some("keep"), 16.0, 12.0, 2.0).unwrap();
        assert_close(g_keep.total_area(), 60.0 + 20.0, 1e-4);
    }

    #[test]
    fn test_46_svg_import_shapes_and_bezier_path_extrude() {
        // Distinct SVG elements union (matching upstream OpenSCAD); viewBox scales 2x to mm
        let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="20mm" viewBox="0 0 20 10">
            <rect x="2" y="1" width="10" height="4"/>
            <circle cx="16" cy="5" r="2"/>
        </svg>"#;
        let mut vfiles = BTreeMap::new();
        vfiles.insert("part.svg".to_string(), svg.as_bytes().to_vec());
        let opts = CompileOptions {
            virtual_files: vfiles,
            ..Default::default()
        };
        let out = compile_scad_full(
            "linear_extrude(height=5) import(\"part.svg\", $fn=32);",
            &opts,
        )
        .unwrap();
        let m = analyze_mesh(&out.mesh);
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 4); // two disjoint solids
                                               // Scaled 2x from viewBox -> rect 20x8 = 160, circle r=4 => pi*16 ≈ 50.265
        assert_close(m.bbox_min[0], 4.0, 1e-4);
        assert_close(m.bbox_max[0], 36.0, 1e-4);
        assert_close(m.signed_volume, (160.0 + PI * 16.0) * 5.0, 3.0);

        // SVG <path> with M L H V C Q Z + inner cutout
        let svg_path = r#"<svg xmlns="http://www.w3.org/2000/svg" width="20mm" height="20mm" viewBox="0 0 20 20">
            <path d="M 0,0 H 20 V 20 L 0,20 Z M 6,6 L 14,6 L 14,14 L 6,14 Z"/>
        </svg>"#;
        let mut vf2 = BTreeMap::new();
        vf2.insert("frame.svg".to_string(), svg_path.as_bytes().to_vec());
        let opts2 = CompileOptions {
            virtual_files: vf2,
            ..Default::default()
        };
        let out2 = compile_scad_full(
            "linear_extrude(height=3) import(\"frame.svg\", center=true);",
            &opts2,
        )
        .unwrap();
        let m2 = analyze_mesh(&out2.mesh);
        assert!(m2.is_watertight);
        assert_eq!(m2.euler_characteristic, 0);
        assert_close(m2.bbox_min[0], -10.0, 1e-5);
        assert_close(m2.bbox_max[0], 10.0, 1e-5);
        // 20*20 - 8*8 = 336, height 3 => 1008
        assert_close(m2.signed_volume, 1008.0, 1e-3);
    }

    #[test]
    fn test_47_security_path_confinement_and_dos_caps() {
        // 1. Absolute path rejected on include, use, import, surface
        for bad in [
            "include </etc/passwd>",
            "use </etc/passwd>",
            "import(\"/etc/passwd\");",
            "surface(\"/etc/passwd\");",
            "include <../../etc/passwd>",
            "use <../secret.scad>",
            "import(\"../../secret.stl\");",
            "surface(\"../secret.dat\");",
            "import(\"C:\\\\Windows\\\\win.ini\");",
        ] {
            let err = compile_scad_full(bad, &CompileOptions::default()).unwrap_err();
            assert!(
                matches!(err, ScadError::PathViolation(_)),
                "expected PathViolation for `{bad}`, got {err:?}"
            );
        }

        // 2. Subdirectory ../ back to project root IS allowed, but escaping past root is blocked
        let mut vfiles = BTreeMap::new();
        vfiles.insert("common.scad".to_string(), b"W = 7;\n".to_vec());
        vfiles.insert(
            "sub/part.scad".to_string(),
            b"include <../common.scad>\ncube([W, 2, 2]);\n".to_vec(),
        );
        vfiles.insert(
            "sub/evil.scad".to_string(),
            b"include <../../secret.scad>\n".to_vec(),
        );
        let opts = CompileOptions {
            virtual_files: vfiles,
            ..Default::default()
        };
        let ok = compile_scad_full("include <sub/part.scad>", &opts).unwrap();
        assert_close(analyze_mesh(&ok.mesh).signed_volume, 28.0, 1e-5);
        let bad_sub = compile_scad_full("include <sub/evil.scad>", &opts).unwrap_err();
        assert!(matches!(bad_sub, ScadError::PathViolation(_)));

        // 3. Extreme $fn DoS cap prevents OOM and still produces watertight geometry quickly
        let dos_cyl = compile_scad("cylinder(h=10, r=5, $fn=10000000);").unwrap();
        let mc = analyze_mesh(&dos_cyl);
        assert!(mc.is_watertight);
        assert!(mc.triangle_count <= 4 * primitives::MAX_FRAGMENTS);
        assert_close(mc.signed_volume, PI * 25.0 * 10.0, 0.2);

        let dos_sph = compile_scad("sphere(r=5, $fn=10000000);").unwrap();
        let ms = analyze_mesh(&dos_sph);
        assert!(ms.is_watertight);
        assert!(
            ms.triangle_count
                <= 2 * primitives::MAX_SPHERE_FRAGMENTS * primitives::MAX_SPHERE_FRAGMENTS
        );
    }

    proptest! {
        #[test]
        fn prop_arbitrary_stl_bytes_never_panics(bytes in prop::collection::vec(any::<u8>(), 0..512)) {
            let _ = import_stl(&bytes);
        }

        #[test]
        fn prop_arbitrary_dxf_never_panics(input in ".*") {
            let _ = import_dxf(input.as_bytes(), None, 16.0, 12.0, 2.0);
        }

        #[test]
        fn prop_arbitrary_svg_never_panics(input in ".*") {
            let _ = import_svg(input.as_bytes(), false, 72.0, 16.0, 12.0, 2.0);
        }

        #[test]
        fn prop_path_traversal_always_blocked(
            depth in 1usize..6,
            leaf in "[a-z]{1,8}\\.(scad|stl|dxf|svg|dat)",
        ) {
            let prefix = "../".repeat(depth);
            let scad = format!("import(\"{prefix}{leaf}\");");
            let err = compile_scad_full(&scad, &CompileOptions::default()).unwrap_err();
            prop_assert!(matches!(err, ScadError::PathViolation(_)));
        }

        #[test]
        fn prop_concave_l_polyhedron_watertight_and_outward(
            w in 6.0f64..30.0,
            d in 6.0f64..30.0,
            arm in 1.5f64..4.5,
            h in 1.0f64..20.0,
        ) {
            let scad = format!(
                "polyhedron(\
                    points=[[0,0,0],[{w},0,0],[{w},{arm},0],[{arm},{arm},0],[{arm},{d},0],[0,{d},0],\
                            [0,0,{h}],[{w},0,{h}],[{w},{arm},{h}],[{arm},{arm},{h}],[{arm},{d},{h}],[0,{d},{h}]],\
                    faces=[[0,1,2,3,4,5],[11,10,9,8,7,6],[0,6,7,1],[1,7,8,2],[2,8,9,3],[3,9,10,4],[4,10,11,5],[5,11,6,0]]);"
            );
            let mesh = compile_scad(&scad).unwrap();
            let m = analyze_mesh(&mesh);
            let expected_vol = (w * d - (w - arm) * (d - arm)) * h;
            prop_assert!(m.is_watertight);
            prop_assert_eq!(m.euler_characteristic, 2);
            prop_assert!((m.signed_volume - expected_vol).abs() < 1e-3 * expected_vol.max(1.0));
        }
    }

    proptest! {
        #[test]
        fn prop_minkowski_box_cylinder_watertight_and_exact_bbox(
            bx in 2.0f64..20.0,
            by in 2.0f64..20.0,
            bz in 1.0f64..10.0,
            cr in 0.5f64..4.0,
            ch in 0.5f64..4.0,
        ) {
            let scad = format!(
                "minkowski() {{ cube([{bx}, {by}, {bz}]); cylinder(r={cr}, h={ch}, $fn=12); }}"
            );
            let mesh = compile_scad(&scad).unwrap();
            let m = analyze_mesh(&mesh);
            prop_assert!(m.is_watertight);
            prop_assert_eq!(m.euler_characteristic, 2);
            prop_assert!((m.bbox_min[0] - (-cr)).abs() < 1e-2);
            prop_assert!((m.bbox_max[0] - (bx + cr)).abs() < 1e-2);
            prop_assert!((m.bbox_max[2] - (bz + ch)).abs() < 1e-2);
            prop_assert!(m.signed_volume > bx * by * bz);
        }

        #[test]
        fn prop_surface_heightmap_watertight_and_exact_volume(
            z00 in 1.0f64..10.0,
            z10 in 1.0f64..10.0,
            z01 in 1.0f64..10.0,
            z11 in 1.0f64..10.0,
        ) {
            let dat = format!("{z00:.3} {z10:.3}\n{z01:.3} {z11:.3}\n");
            let mesh = make_surface_from_dat(dat.as_bytes(), false, false).unwrap();
            let m = analyze_mesh(&mesh);
            prop_assert!(m.is_watertight);
            prop_assert_eq!(m.euler_characteristic, 2);
            let z00r = (z00 * 1000.0).round() / 1000.0;
            let z10r = (z10 * 1000.0).round() / 1000.0;
            let z01r = (z01 * 1000.0).round() / 1000.0;
            let z11r = (z11 * 1000.0).round() / 1000.0;
            let expected_vol = 0.25 * (z00r + z10r + z01r + z11r);
            prop_assert!((m.signed_volume - expected_vol).abs() < 1e-3);
        }

        #[test]
        fn prop_rands_deterministic_and_bounded(
            lo in -100.0f64..100.0,
            span in 0.0f64..100.0,
            count in 0usize..32,
            seed in 0u32..10000,
        ) {
            let hi = lo + span;
            let expr = format!("rands({lo}, {hi}, {count}, {seed})");
            let v1 = eval_scad_expr("", &expr).unwrap();
            let v2 = eval_scad_expr("", &expr).unwrap();
            prop_assert_eq!(&v1, &v2);
            let list = v1.as_vec().unwrap();
            prop_assert_eq!(list.len(), count);
            for item in list {
                let n = item.as_num().unwrap();
                prop_assert!(n >= lo - 1e-9 && n <= hi + 1e-9);
            }
        }
    }

    proptest! {
        #[test]
        fn prop_convex_hull_3d_watertight_and_chi2(
            dx in 2.0f64..30.0,
            dy in 2.0f64..30.0,
            dz in 2.0f64..30.0,
            r in 1.0f64..8.0,
        ) {
            let scad = format!(
                "hull() {{ cube([2,2,2]); translate([{dx},{dy},{dz}]) cylinder(h=4, r={r}, $fn=12); }}"
            );
            let mesh = compile_scad(&scad).unwrap();
            let m = analyze_mesh(&mesh);
            prop_assert!(m.is_watertight);
            prop_assert_eq!(m.euler_characteristic, 2);
            prop_assert!(m.signed_volume > 0.0);
        }

        #[test]
        fn prop_rotate_extrude_partial_watertight(
            r_center in 8.0f64..20.0,
            w in 1.0f64..4.0,
            h in 1.0f64..8.0,
            ang in 30.0f64..350.0,
        ) {
            let scad = format!(
                "rotate_extrude(angle={ang}, $fn=16) translate([{r_center}, 0]) square([{w}, {h}], center=true);"
            );
            let mesh = compile_scad(&scad).unwrap();
            let m = analyze_mesh(&mesh);
            prop_assert!(m.is_watertight);
            prop_assert_eq!(m.euler_characteristic, 2);
            prop_assert!(m.signed_volume > 0.0);
        }

        #[test]
        fn prop_3mf_crc_and_xml_valid(
            w in 1.0f64..20.0,
            d in 1.0f64..20.0,
            h in 1.0f64..20.0,
        ) {
            let mesh = make_box(w, d, h, false);
            let zbytes = export_3mf(&mesh);
            let entries = inspect_3mf_zip(&zbytes).unwrap();
            prop_assert_eq!(entries.len(), 3);
            let model = entries.get("3D/3dmodel.model").unwrap();
            prop_assert_eq!(model.matches("<vertex ").count(), 8);
            prop_assert_eq!(model.matches("<triangle ").count(), 12);
        }
    }

    proptest! {
        #[test]
        fn prop_arbitrary_scad_never_panics(input in ".*") {
            let _ = compile_scad(&input);
        }

        #[test]
        fn prop_box_volume_and_euler_hold(
            x in 0.5f64..100.0,
            y in 0.5f64..100.0,
            z in 0.5f64..100.0,
        ) {
            let m = analyze_mesh(&make_box(x, y, z, false));
            prop_assert!((m.volume - x * y * z).abs() < 1e-6);
            prop_assert_eq!(m.euler_characteristic, 2);
            prop_assert!(m.is_watertight);
        }

        #[test]
        fn prop_transforms_preserve_scaled_volume(
            sx in 0.5f64..10.0,
            sy in 0.5f64..10.0,
            sz in 0.5f64..10.0,
            tx in -50.0f64..50.0,
            ty in -50.0f64..50.0,
            tz in -50.0f64..50.0,
            ang in -360.0f64..360.0,
        ) {
            let scad = format!(
                "translate([{tx}, {ty}, {tz}]) rotate([0, 0, {ang}]) scale([{sx}, {sy}, {sz}]) cube([2, 3, 4], center=true);"
            );
            let mesh = compile_scad(&scad).unwrap();
            let m = analyze_mesh(&mesh);
            let expected = 24.0 * sx * sy * sz;
            prop_assert!((m.signed_volume - expected).abs() < 1e-4 * expected.max(1.0));
            prop_assert!(m.is_watertight);
            prop_assert_eq!(m.euler_characteristic, 2);
        }

        #[test]
        fn prop_binary_and_ascii_stl_structurally_valid(
            w in 1.0f64..20.0,
            d in 1.0f64..20.0,
            h in 1.0f64..20.0,
        ) {
            let mesh = make_box(w, d, h, true);
            let bin = export_stl_binary(&mesh);
            prop_assert_eq!(bin.len(), 84 + 50 * mesh.triangles.len());
            let parsed_bin = import_stl(&bin).unwrap();
            let m_bin = analyze_mesh(&parsed_bin);
            prop_assert!((m_bin.volume - w * d * h).abs() < 1e-2);

            let ascii = export_stl_ascii(&mesh, "prop_box");
            prop_assert!(ascii.starts_with("solid prop_box\n"));
            prop_assert!(ascii.ends_with("endsolid prop_box\n"));
            let facet_count = ascii.matches("endfacet").count();
            prop_assert_eq!(facet_count, mesh.triangles.len());
        }

        #[test]
        fn prop_arbitrary_off_never_panics(input in ".*") {
            let _ = import_off(input.as_bytes());
        }

        #[test]
        fn prop_arbitrary_obj_never_panics(input in ".*") {
            let _ = import_obj(input.as_bytes());
        }

        #[test]
        fn prop_arbitrary_define_arg_never_panics(input in ".*") {
            let _ = parse_define_arg(&input);
        }

        #[test]
        fn prop_off_obj_dxf_export_roundtrip(
            w in 1.0f64..25.0,
            d in 1.0f64..25.0,
            h in 1.0f64..25.0,
        ) {
            let mesh = make_box(w, d, h, true);
            let off = export_off(&mesh);
            let off_m = analyze_mesh(&import_off(off.as_bytes()).unwrap());
            prop_assert!(off_m.is_watertight);
            prop_assert!(off_m.all_vertices_finite);
            prop_assert!(off_m.is_outward_winding);
            prop_assert!((off_m.volume - w * d * h).abs() < 1e-2);

            let obj = export_obj(&mesh);
            let obj_m = analyze_mesh(&import_obj(obj.as_bytes()).unwrap());
            prop_assert!(obj_m.is_watertight);
            prop_assert!(obj_m.all_vertices_finite);
            prop_assert!(obj_m.is_outward_winding);
            prop_assert!((obj_m.volume - w * d * h).abs() < 1e-2);

            let sq = make_square(w, d, true);
            let dxf = export_dxf(&sq);
            let rt_2d = import_dxf(dxf.as_bytes(), None, 16.0, 12.0, 2.0).unwrap();
            prop_assert!((rt_2d.total_area() - w * d).abs() < 1e-2);
        }
    }

    #[test]
    fn test_48_closures_lexical_scope_recursion_and_shadowing() {
        // Self-recursive closure, mutual recursion, forward var ref, currying, parameter shadowing
        let prelude = r#"
            function f(x) = x + 1000;
            function apply(f, x) = f(x);
            fact = function(n) n <= 1 ? 1 : n * fact(n - 1);
            even_sum = function(n) n <= 0 ? 0 : n + odd_sum(n - 1);
            odd_sum = function(n) n <= 0 ? 0 : n + even_sum(n - 1);
            add_k = function(x) x + k;
            k = 10;
            make_adder = function(a) let(base = a * 2) function(b) base + b;
            add6 = make_adder(3);
        "#;
        assert_eq!(
            eval_scad_expr(prelude, "fact(6)").unwrap(),
            Value::Number(720.0)
        );
        assert_eq!(
            eval_scad_expr(prelude, "even_sum(4)").unwrap(),
            Value::Number(10.0)
        );
        assert_eq!(
            eval_scad_expr(prelude, "add_k(5)").unwrap(),
            Value::Number(15.0)
        );
        assert_eq!(
            eval_scad_expr(prelude, "add6(4)").unwrap(),
            Value::Number(10.0)
        );
        assert_eq!(
            eval_scad_expr(prelude, "apply(function(n) n * 7, 6)").unwrap(),
            Value::Number(42.0)
        );
        // Lexical shadowing inside nested let
        assert_eq!(
            eval_scad_expr("", "let(x = 10, g = function() x) let(x = 99) g()").unwrap(),
            Value::Number(10.0)
        );
        // Unbounded recursive closure hits MAX_CALL_DEPTH cleanly
        let err =
            compile_scad("bomb = function(n) bomb(n + 1); x = bomb(0); cube(x);").unwrap_err();
        assert!(matches!(err, ScadError::LimitExceeded(_)));
    }

    #[test]
    fn test_49_cstyle_for_comprehensions_and_infinite_loop_cap() {
        let fib = eval_scad_expr(
            "",
            "[for (a = 0, b = 1; a < 100; next = a + b, a = b, b = next) a]",
        )
        .unwrap();
        assert_eq!(
            fib,
            Value::Vector(
                [0, 1, 1, 2, 3, 5, 8, 13, 21, 34, 55, 89]
                    .into_iter()
                    .map(|n| Value::Number(f64::from(n)))
                    .collect()
            )
        );
        // Sequential update parity (a = b then b = a + b doubles)
        let seq = eval_scad_expr("", "[for (a = 0, b = 1; a < 20; a = b, b = a + b) a]").unwrap();
        assert_eq!(
            seq,
            Value::Vector(
                [0, 1, 2, 4, 8, 16]
                    .into_iter()
                    .map(|n| Value::Number(f64::from(n)))
                    .collect()
            )
        );
        // Infinite C-style loop hits MAX_LOOP_ITERS cleanly
        let err =
            compile_scad("v = [for (i = 0; i >= 0; i = i + 1) i]; cube(len(v));").unwrap_err();
        assert!(matches!(err, ScadError::LimitExceeded(_)));
    }

    #[test]
    fn test_50_ordered_typed_cli_defines() {
        let raw = [
            "count=8",
            "size=[10,20,30]",
            "label=\"V2\"",
            "hollow=true",
            "z=3;",
            "dep=z*4",
            "count=12",
        ];
        let ordered: Vec<(String, String)> =
            raw.iter().map(|s| parse_define_arg(s).unwrap()).collect();
        let scad = r#"
            count = 1;
            size = [1, 1, 1];
            label = "V0";
            hollow = false;
            dep = 0;
            echo(count, size, label, hollow, dep);
            cube(size);
        "#;
        let opts = CompileOptions {
            ordered_defines: ordered,
            ..Default::default()
        };
        let out = compile_scad_full(scad, &opts).unwrap();
        assert_eq!(
            out.echoes,
            vec!["ECHO: 12, [10, 20, 30], \"V2\", true, 12".to_string()]
        );
        let m = analyze_mesh(&out.mesh);
        assert_close(m.volume, 6000.0, 1e-6);
        assert!(parse_define_arg("bad_no_eq").is_err());
        assert!(parse_define_arg("123bad=5").is_err());
        assert!(parse_define_arg("x=1 +").is_err());
    }

    #[test]
    fn test_51_textmetrics_and_object_member_access() {
        let scad = r#"
            tm = textmetrics("OpenSCAD", size=12, halign="center", valign="center");
            echo(is_object(tm), tm.size[0] > 0, tm.size[1] > 0, tm["advance"][0] > 0, tm.ascent > tm.descent);
            linear_extrude(height=2) text("OpenSCAD", size=12, halign="center", valign="center");
        "#;
        let out = compile_scad_full(scad, &CompileOptions::default()).unwrap();
        assert_eq!(
            out.echoes,
            vec!["ECHO: true, true, true, true, true".to_string()]
        );

        // Verify textmetrics bounding box matches actual rendered text_2d geometry bbox!
        let params = TextParams {
            text: "OpenSCAD",
            size: 12.0,
            halign: "center",
            valign: "center",
            ..Default::default()
        };
        let g2d = make_text_2d(&params).unwrap();
        let tm = measure_text_2d(&params).unwrap();
        let (min_x, min_y, max_x, max_y) = g2d.bbox().unwrap();
        assert_close(tm.position[0], min_x, 1e-9);
        assert_close(tm.position[1], min_y, 1e-9);
        assert_close(tm.size[0], max_x - min_x, 1e-9);
        assert_close(tm.size[1], max_y - min_y, 1e-9);
    }

    #[test]
    fn test_52_parent_module_dollar_preview_and_builtins() {
        let scad = r#"
            module outer() { translate([1, 0, 0]) inner() { cube(2); cube(3); } }
            module inner() {
                echo($preview, $parent_modules, parent_module(0), parent_module(1), parent_module(2), $children);
                let(step = 5) {
                    for (i = [0 : $children - 1])
                        translate([i * step, 0, 0]) children(i);
                }
            }
            outer();
        "#;
        let out = compile_scad_full(scad, &CompileOptions::default()).unwrap();
        assert_eq!(
            out.echoes,
            vec!["ECHO: false, 2, \"inner\", \"outer\", undef, 2".to_string()]
        );
        // Verify `-D $preview=true` override
        let opts_prev = CompileOptions {
            ordered_defines: vec![parse_define_arg("$preview=true").unwrap()],
            ..Default::default()
        };
        let out_prev = compile_scad_full("echo($preview); cube(1);", &opts_prev).unwrap();
        assert_eq!(out_prev.echoes, vec!["ECHO: true".to_string()]);
    }

    #[test]
    fn test_53_off_obj_dxf_export_and_import_roundtrip() {
        let mesh = compile_scad(
            "difference() { cube([16, 12, 10]); translate([8, 6, -1]) cylinder(h=12, r=3, $fn=24); }",
        )
        .unwrap();
        let orig = analyze_mesh(&mesh);
        assert!(orig.is_watertight);
        assert!(orig.all_vertices_finite);
        assert!(orig.is_outward_winding);
        assert_eq!(orig.euler_characteristic, 0);

        let off_txt = export_off(&mesh);
        assert!(off_txt.starts_with("OFF\n"));
        let off_m = analyze_mesh(&import_off(off_txt.as_bytes()).unwrap());
        assert!(off_m.is_watertight);
        assert_eq!(off_m.euler_characteristic, 0);
        assert_close(off_m.volume, orig.volume, 1e-2);

        let obj_txt = export_obj(&mesh);
        let obj_m = analyze_mesh(&import_obj(obj_txt.as_bytes()).unwrap());
        assert!(obj_m.is_watertight);
        assert_eq!(obj_m.euler_characteristic, 0);
        assert_close(obj_m.volume, orig.volume, 1e-2);

        // 2D DXF round-trip through projection(cut=true)
        let out2d = compile_scad_full(
            "projection(cut=true) translate([0,0,-5]) difference() { cube([16, 12, 10]); translate([8, 6, -1]) cylinder(h=12, r=3, $fn=24); }",
            &CompileOptions::default(),
        )
        .unwrap();
        let dxf_txt = export_dxf(&out2d.geometry_2d);
        let rt_2d = import_dxf(dxf_txt.as_bytes(), None, 24.0, 12.0, 2.0).unwrap();
        assert_close(rt_2d.total_area(), out2d.geometry_2d.total_area(), 1e-2);
    }

    #[test]
    fn test_54_degenerate_zero_thickness_booleans_and_deep_convex_bsp() {
        // Zero-thickness cutters must not corrupt watertight solid
        let m_zero = analyze_mesh(
            &compile_scad(
                "difference() { cube([10, 10, 10]); translate([2, 2, 5]) cube([6, 6, 0]); cylinder(h=0, r=4); }",
            )
            .unwrap(),
        );
        assert!(m_zero.is_watertight);
        assert!(m_zero.all_vertices_finite);
        assert!(m_zero.is_outward_winding);
        assert_eq!(m_zero.euler_characteristic, 2);
        assert_close(m_zero.volume, 1000.0, 1e-6);

        // Overlapping high-$fn spheres (>500 convex faces) must not truncate in iterative BSP
        let m_spheres = analyze_mesh(
            &compile_scad(
                "union() { sphere(r=6, $fn=20); translate([6, 0, 0]) sphere(r=6, $fn=20); }",
            )
            .unwrap(),
        );
        assert!(m_spheres.is_watertight);
        assert!(m_spheres.all_vertices_finite);
        assert!(m_spheres.is_outward_winding);
        assert_eq!(m_spheres.euler_characteristic, 2);
        // Analytic union of two r=6 spheres separated by d=6: 2*V - V_lens = 2*(4/3*pi*216) - (pi/12)*(12+6)*(12-6)^2 = 1809.56 - 282.74 = 1526.81
        assert!((m_spheres.volume - 1526.8).abs() < 60.0);
    }

    #[test]
    fn test_55_twisted_scaled_linear_extrude_with_holes_cgal_parity() {
        // Rotate-before-scale parity vs upstream CGAL:
        // linear_extrude(height=20, twist=90, slices=20, scale=[0.5, 1.5]) square([10, 6], center=true)
        let m = analyze_mesh(
            &compile_scad(
                "linear_extrude(height=20, twist=90, slices=20, scale=[0.5, 1.5]) square([10, 6], center=true);",
            )
            .unwrap(),
        );
        assert!(m.is_watertight);
        assert!(m.is_outward_winding);
        assert_eq!(m.euler_characteristic, 2);
        assert_close(m.bbox_min[0], -5.145, 5e-3);
        assert_close(m.bbox_max[0], 5.145, 5e-3);
        assert_close(m.bbox_min[1], -7.955, 5e-3);
        assert_close(m.bbox_max[1], 7.955, 5e-3);
        assert_close(m.volume, 1134.88, 5.0);

        // Hollow twisted & non-uniformly scaled vase via 2D difference()
        let hollow = analyze_mesh(
            &compile_scad(
                "linear_extrude(height=20, twist=90, slices=20, scale=[0.6, 0.8]) difference() { circle(r=10, $fn=24); circle(r=5, $fn=24); }",
            )
            .unwrap(),
        );
        assert!(hollow.is_watertight);
        assert!(hollow.is_outward_winding);
        assert_eq!(hollow.euler_characteristic, 0);
        assert_close(hollow.volume, 3393.53, 25.0);

        // Single-axis collapse scale=[0, 1] produces watertight wedge
        let wedge = analyze_mesh(
            &compile_scad("linear_extrude(height=20, scale=[0, 1]) square([10, 6], center=true);")
                .unwrap(),
        );
        assert!(wedge.is_watertight);
        assert!(wedge.is_outward_winding);
        assert_eq!(wedge.euler_characteristic, 2);
        assert_close(wedge.volume, 600.0, 1e-3);
    }

    #[test]
    fn test_56_partial_rotate_extrude_negative_x_and_hollow_bend() {
        // Negative-X 270-degree revolution matching upstream CGAL volume & bbox
        let neg270 = analyze_mesh(
            &compile_scad("rotate_extrude(angle=270, $fn=32) translate([-15, 0]) square([4, 8]);")
                .unwrap(),
        );
        assert!(neg270.is_watertight);
        assert!(neg270.is_outward_winding);
        assert_eq!(neg270.euler_characteristic, 2);
        assert_close(neg270.volume, 1947.7813, 1e-2);
        assert_close(neg270.bbox_min[0], -15.0, 1e-3);
        assert_close(neg270.bbox_max[0], 15.0, 1e-3);

        // Negative-X 90-degree revolution sits in third quadrant (-X, -Y)
        let neg90 = analyze_mesh(
            &compile_scad("rotate_extrude(angle=90, $fn=32) translate([-15, 0]) square([4, 8]);")
                .unwrap(),
        );
        assert!(neg90.is_watertight);
        assert!(neg90.is_outward_winding);
        assert_eq!(neg90.euler_characteristic, 2);
        assert_close(neg90.bbox_min[0], -15.0, 1e-3);
        assert_close(neg90.bbox_max[0], 0.0, 1e-3);
        assert_close(neg90.bbox_min[1], -15.0, 1e-3);
        assert_close(neg90.bbox_max[1], 0.0, 1e-3);

        // Hollow 90-degree pipe bend (revolving a 2D annulus!) -> genus 1, chi == 0
        let bend = analyze_mesh(
            &compile_scad(
                "rotate_extrude(angle=90, $fn=32) translate([15, 0]) difference() { circle(r=5, $fn=20); circle(r=3, $fn=20); }",
            )
            .unwrap(),
        );
        assert!(bend.is_watertight);
        assert!(bend.is_outward_winding);
        assert_eq!(bend.euler_characteristic, 0);
        // Approximate Pappus volume: (pi/2)*15 * pi*(25-9) = 1184.35
        assert!((bend.volume - 1184.0).abs() < 60.0);
    }

    #[test]
    fn test_57_offset_positive_negative_chamfer_round_and_2d_booleans() {
        // Positive chamfer matches Clipper jtSquare (193.2548)
        let pos_ch = analyze_mesh(
            &compile_scad(
                "linear_extrude(1) offset(delta=2, chamfer=true) square(10, center=true);",
            )
            .unwrap(),
        );
        assert!(pos_ch.is_watertight);
        assert_close(pos_ch.volume, 193.2548, 1e-2);

        // Negative chamfer on concave U-shape matches upstream CGAL (125.3726)
        let neg_ch = analyze_mesh(
            &compile_scad(
                "linear_extrude(1) offset(delta=-2, chamfer=true) difference() { square(20, center=true); translate([0, 5]) square([8, 12], center=true); }",
            )
            .unwrap(),
        );
        assert!(neg_ch.is_watertight);
        assert_close(neg_ch.volume, 125.3726, 5e-2);

        // Shrinking a rounded square cleanly recovers 10x10 without cusp self-intersection
        let rt = analyze_mesh(
            &compile_scad(
                "linear_extrude(1) offset(r=-2, $fn=16) offset(r=2, $fn=16) square(10, center=true);",
            )
            .unwrap(),
        );
        assert!(rt.is_watertight);
        assert_close(rt.volume, 100.0, 0.5);

        // Negative inset pinch-off splits dumbbell cleanly into two 6x6 squares (area = 72)
        let split = analyze_mesh(
            &compile_scad(
                "linear_extrude(1) offset(delta=-2) union() { square([10, 10]); translate([10, 3.5]) square([6, 3]); translate([16, 0]) square([10, 10]); }",
            )
            .unwrap(),
        );
        assert!(split.is_watertight);
        assert_close(split.volume, 72.0, 1e-2);

        // 2D intersection()
        let inter = analyze_mesh(
            &compile_scad(
                "linear_extrude(2) intersection() { square([10, 10]); translate([4, 4]) square([10, 10]); }",
            )
            .unwrap(),
        );
        assert!(inter.is_watertight);
        assert_close(inter.volume, 72.0, 1e-2);
    }

    #[test]
    fn test_58_hull_3d_coplanar_merging_and_2d_multi_cluster() {
        // 3D hull of two aligned cubes must merge coplanar sides down to 12 clean triangles with chi == 2
        let h3 = analyze_mesh(
            &compile_scad("hull() { cube(10); translate([20, 0, 0]) cube(10); }").unwrap(),
        );
        assert!(h3.is_watertight);
        assert!(h3.is_outward_winding);
        assert_eq!(h3.euler_characteristic, 2);
        assert_eq!(h3.triangle_count, 12);
        assert_close(h3.volume, 3000.0, 1e-4);

        // 2D hull over mixed circles & squares
        let h2 = analyze_mesh(
            &compile_scad(
                "linear_extrude(5) hull() { circle(r=6, $fn=24); translate([20, 0]) circle(r=4, $fn=24); translate([10, 12]) square([6, 6], center=true); }",
            )
            .unwrap(),
        );
        assert!(h2.is_watertight);
        assert!(h2.is_outward_winding);
        assert_eq!(h2.euler_characteristic, 2);
        assert!(h2.volume > 1000.0);
    }

    #[test]
    fn test_59_customizer_parameter_extractor() {
        let scad = r#"
// File banner comment separated by blank line (must NOT attach to first param)

/* [Dimensions] */
// Overall box width in millimeters
width = 80; // [20:5:200]
// Wall thickness
wall = 2.4; // [0.8:0.2:6.0]
// Spinbox precision step
clearance = 0.25; // [0.05]
// Outer mounting vector
dims = [40, 30, 12]; // [10:1:100]

/* [Style] */
// Profile corner style
corner_style = "round"; // [round, hex, square]
// Preset size tier
size_tier = 1; // [0:Small, 1:Medium, 2:Large]
// Custom embossed label
label = "OPENSCAD"; // 16
// Enable ventilation slots
vented = true;

/* [Hidden] */
$fn = 32;
internal_margin = 0.5;
derived_inner = width - 2 * wall;

module box() {
    not_a_param = 999;
    cube(width);
}
box();
"#;
        let spec = extract_customizer_params(scad);
        assert_eq!(spec.tabs, vec!["Dimensions", "Style", "Hidden"]);
        assert_eq!(spec.parameters.len(), 9);

        let p_width = &spec.parameters[0];
        assert_eq!(p_width.name, "width");
        assert_eq!(p_width.tab, "Dimensions");
        assert!(!p_width.hidden);
        assert_eq!(p_width.param_type, ParamType::Number);
        assert_eq!(p_width.default, ParamValue::Number(80.0));
        assert_eq!(
            p_width.description.as_deref(),
            Some("Overall box width in millimeters")
        );
        assert_eq!(p_width.min, Some(20.0));
        assert_eq!(p_width.step, Some(5.0));
        assert_eq!(p_width.max, Some(200.0));

        let p_clear = &spec.parameters[2];
        assert_eq!(p_clear.step, Some(0.05));
        assert_eq!(p_clear.min, None);

        let p_dims = &spec.parameters[3];
        assert_eq!(p_dims.param_type, ParamType::Vector);
        assert_eq!(p_dims.min, Some(10.0));
        assert_eq!(p_dims.step, Some(1.0));
        assert_eq!(p_dims.max, Some(100.0));

        let p_style = &spec.parameters[4];
        assert_eq!(p_style.param_type, ParamType::String);
        let style_opts = p_style.options.as_ref().unwrap();
        assert_eq!(style_opts.len(), 3);
        assert_eq!(style_opts[0].value, ParamValue::String("round".to_string()));
        assert_eq!(style_opts[2].label, "square");

        let p_tier = &spec.parameters[5];
        assert_eq!(p_tier.param_type, ParamType::Number);
        let tier_opts = p_tier.options.as_ref().unwrap();
        assert_eq!(tier_opts.len(), 3);
        assert_eq!(tier_opts[0].value, ParamValue::Number(0.0));
        assert_eq!(tier_opts[0].label, "Small");
        assert_eq!(tier_opts[2].value, ParamValue::Number(2.0));
        assert_eq!(tier_opts[2].label, "Large");

        let p_label = &spec.parameters[6];
        assert_eq!(p_label.param_type, ParamType::String);
        assert_eq!(p_label.max_length, Some(16));

        let p_vented = &spec.parameters[7];
        assert_eq!(p_vented.param_type, ParamType::Boolean);
        assert_eq!(p_vented.default, ParamValue::Bool(true));

        let p_hidden = &spec.parameters[8];
        assert_eq!(p_hidden.name, "internal_margin");
        assert_eq!(p_hidden.tab, "Hidden");
        assert!(p_hidden.hidden);
    }

    proptest! {
        #[test]
        fn prop_customizer_extractor_never_panics(src in ".*") {
            let spec = extract_customizer_params(&src);
            prop_assert!(spec.tabs.len() <= spec.parameters.len());
        }

        #[test]
        fn prop_offset_pos_and_neg_never_panics_and_valid_area(
            w in 6.0f64..30.0,
            h in 6.0f64..30.0,
            d in -4.0f64..4.0,
            use_r in any::<bool>(),
            chamfer in any::<bool>(),
        ) {
            let g = make_square(w, h, true);
            let shifted = if use_r {
                offset_2d(&g, Some(d), None, false, 12.0, 12.0, 2.0)
            } else {
                offset_2d(&g, None, Some(d), chamfer, 12.0, 12.0, 2.0)
            };
            let area = shifted.total_area();
            prop_assert!(area.is_finite());
            prop_assert!(area >= 0.0);
        }

        #[test]
        fn prop_twisted_hollow_extrude_watertight(
            outer_r in 8.0f64..20.0,
            hole_ratio in 0.25f64..0.65,
            height in 5.0f64..30.0,
            twist in -180.0f64..180.0,
            sx in 0.4f64..1.6,
            sy in 0.4f64..1.6,
            slices in 4usize..16,
        ) {
            let inner_r = outer_r * hole_ratio;
            let outer = make_circle(outer_r, 16);
            let hole = make_circle(inner_r, 16);
            let ring = difference_2d_polygons(&outer, &[hole]);
            let mesh = linear_extrude(&ring, height, false, twist, [sx, sy], slices);
            let m = analyze_mesh(&mesh);
            prop_assert!(m.all_vertices_finite);
            prop_assert!(m.is_watertight);
            prop_assert!(m.is_outward_winding);
            prop_assert_eq!(m.euler_characteristic, 0);
            prop_assert!(m.volume > 0.0);
        }

        #[test]
        fn prop_rotate_extrude_partial_and_neg_x_watertight(
            offset_x in 4.0f64..18.0,
            neg_x in any::<bool>(),
            w in 2.0f64..6.0,
            h in 2.0f64..10.0,
            angle in 20.0f64..340.0,
        ) {
            let mut g = make_square(w, h, false);
            let tx = if neg_x { -(offset_x + w) } else { offset_x };
            g.transform(&Mat4::translate(tx, 0.0, 0.0));
            let mesh = rotate_extrude(&g, angle, 16.0, 12.0, 2.0);
            let m = analyze_mesh(&mesh);
            prop_assert!(m.all_vertices_finite);
            prop_assert!(m.is_watertight);
            prop_assert!(m.is_outward_winding);
            prop_assert_eq!(m.euler_characteristic, 2);
            prop_assert!(m.volume > 0.0);
        }

        #[test]
        fn prop_import_3mf_never_panics_on_arbitrary_bytes(bytes in proptest::collection::vec(any::<u8>(), 0..512)) {
            let _ = import_3mf(&bytes);
        }

        #[test]
        fn prop_minkowski_cube_sphere_watertight_and_exact_bbox(
            bx in 4.0f64..20.0,
            by in 4.0f64..20.0,
            bz in 3.0f64..12.0,
            sr in 1.0f64..3.5,
        ) {
            let scad = format!(
                "minkowski() {{ cube([{bx}, {by}, {bz}]); sphere(r={sr}, $fn=12); }}"
            );
            let mesh = compile_scad(&scad).unwrap();
            let m = analyze_mesh(&mesh);
            prop_assert!(m.all_vertices_finite);
            prop_assert!(m.is_watertight);
            prop_assert!(m.is_outward_winding);
            prop_assert_eq!(m.euler_characteristic, 2);
            prop_assert!((m.bbox_min[0] + sr).abs() < 1e-3);
            prop_assert!((m.bbox_min[1] + sr).abs() < 1e-3);
            prop_assert!((m.bbox_min[2] + sr).abs() < 1e-3);
            prop_assert!((m.bbox_max[0] - (bx + sr)).abs() < 1e-3);
            prop_assert!((m.bbox_max[1] - (by + sr)).abs() < 1e-3);
            prop_assert!((m.bbox_max[2] - (bz + sr)).abs() < 1e-3);
        }

        #[test]
        fn prop_projection_cut_and_shadow_box_exact_area(
            w in 4.0f64..20.0,
            d in 4.0f64..20.0,
            h in 4.0f64..15.0,
            rot_x in -45.0f64..45.0,
            cut in any::<bool>(),
        ) {
            let scad = format!(
                "projection(cut={cut}) rotate([{rot_x}, 0, 0]) cube([{w}, {d}, {h}], center=true);"
            );
            let out = compile_scad_full(&scad, &CompileOptions::default()).unwrap();
            let area = out.geometry_2d.total_area();
            prop_assert!(area.is_finite());
            prop_assert!(area > 1.0);
            let svg = export_svg(&out.geometry_2d);
            let dxf = export_dxf(&out.geometry_2d);
            prop_assert!(svg.contains("<path"));
            prop_assert!(dxf.contains("LINE"));
        }

        #[test]
        fn prop_text_directions_and_alignments_finite(
            h_idx in 0usize..3,
            v_idx in 0usize..4,
            d_idx in 0usize..4,
            spacing in 0.8f64..1.8,
        ) {
            let haligns = ["left", "center", "right"];
            let valigns = ["top", "center", "baseline", "bottom"];
            let dirs = ["ltr", "rtl", "ttb", "btt"];
            let params = TextParams {
                text: "AB",
                size: 8.0,
                font: "DejaVu Sans",
                halign: haligns[h_idx],
                valign: valigns[v_idx],
                spacing,
                direction: dirs[d_idx],
                fn_val: 8.0,
                fa: 12.0,
                fs: 2.0,
            };
            let geom = make_text_2d(&params).unwrap();
            let tm = measure_text_2d(&params).unwrap();
            let bbox = geom.bbox().unwrap();
            prop_assert!(geom.total_area() > 0.0);
            prop_assert!((bbox.0 - tm.position[0]).abs() < 1e-6);
            prop_assert!((bbox.1 - tm.position[1]).abs() < 1e-6);
            prop_assert!(((bbox.2 - bbox.0) - tm.size[0]).abs() < 1e-6);
            prop_assert!(((bbox.3 - bbox.1) - tm.size[1]).abs() < 1e-6);
        }
    }

    #[test]
    fn test_56_minkowski_nonconvex_3d_and_2d_exact() {
        // Non-convex extruded L-bracket filleted with cylinder must equal union-distributed L-shape
        let scad_poly = r#"
            minkowski() {
                linear_extrude(4) polygon([[0,0],[20,0],[20,6],[6,6],[6,16],[0,16]]);
                cylinder(r=2, h=1, $fn=16);
            }
        "#;
        let scad_diff = r#"
            minkowski() {
                difference() {
                    cube([20, 16, 4]);
                    translate([6, 6, -1]) cube([20, 20, 6]);
                }
                cylinder(r=2, h=1, $fn=16);
            }
        "#;
        let m_poly = analyze_mesh(&compile_scad(scad_poly).unwrap());
        let m_diff = analyze_mesh(&compile_scad(scad_diff).unwrap());
        assert!(m_poly.is_watertight && m_poly.is_outward_winding);
        assert!(m_diff.is_watertight && m_diff.is_outward_winding);
        assert!(
            (m_poly.volume - 1676.537).abs() < 1.0,
            "got {}",
            m_poly.volume
        );
        assert!(
            (m_diff.volume - 1676.537).abs() < 1.0,
            "got {}",
            m_diff.volume
        );
    }

    #[test]
    fn test_57_projection_cut_stepped_z0_and_tilted_shadow_svg_dxf() {
        // Stepped solid touching z=0 from both above and below: both parts must appear in cut=true!
        let stepped = r#"
            linear_extrude(2)
                projection(cut=true)
                    union() {
                        cube([10, 10, 5]);
                        translate([10, 0, -5]) cube([10, 10, 5]);
                    }
        "#;
        let ms = analyze_mesh(&compile_scad(stepped).unwrap());
        assert!(ms.is_watertight);
        assert!((ms.volume - 400.0).abs() < 1e-2, "got {}", ms.volume);
        assert!((ms.bbox_max[0] - 20.0).abs() < 1e-3);

        // Tilted hollow cylinder cross-section SVG + DXF roundtrip
        let tilted = r#"
            projection(cut=true)
                rotate([45, 0, 0])
                    difference() {
                        cylinder(h=24, r=6, center=true, $fn=24);
                        cylinder(h=26, r=3, center=true, $fn=24);
                    }
        "#;
        let out = compile_scad_full(tilted, &CompileOptions::default()).unwrap();
        assert!((out.geometry_2d.total_area() - 118.592).abs() < 0.5);
        let dxf = export_dxf(&out.geometry_2d);
        let re_dxf = import_dxf(dxf.as_bytes(), None, 24.0, 12.0, 2.0).unwrap();
        assert!((re_dxf.total_area() - out.geometry_2d.total_area()).abs() < 0.5);
    }

    #[test]
    fn test_58_text_full_alignments_spacing_and_vertical_directions() {
        // Verify vertical ttb/btt layout matches upstream FreeType/HarfBuzz origin & valign parity
        let p_ttb = TextParams {
            text: "Ag",
            size: 10.0,
            font: "DejaVu Sans",
            halign: "left",
            valign: "baseline",
            spacing: 1.0,
            direction: "ttb",
            fn_val: 16.0,
            fa: 12.0,
            fs: 2.0,
        };
        let tm_ttb = measure_text_2d(&p_ttb).unwrap();
        assert!(
            (tm_ttb.position[1] - (-25.62)).abs() < 0.05,
            "got {:?}",
            tm_ttb
        );
        assert!(((tm_ttb.position[1] + tm_ttb.size[1]) - (-1.60)).abs() < 0.05);

        let p_ttb_top = TextParams {
            valign: "top",
            ..p_ttb.clone()
        };
        let tm_top = measure_text_2d(&p_ttb_top).unwrap();
        assert!((tm_top.position[1] - 1.51).abs() < 0.05, "got {:?}", tm_top);

        let p_btt_cc = TextParams {
            direction: "btt",
            halign: "center",
            valign: "center",
            ..p_ttb
        };
        let tm_btt = measure_text_2d(&p_btt_cc).unwrap();
        assert!(
            (tm_btt.position[0] - (-9.06)).abs() < 0.05,
            "got {:?}",
            tm_btt
        );
        assert!(
            (tm_btt.position[1] - (-11.72)).abs() < 0.05,
            "got {:?}",
            tm_btt
        );
    }

    #[test]
    fn test_59_import_obj_concave_ngon_ear_clipping_and_csg() {
        let obj = "\
            # Concave L-prism\n\
            v 0 0 0 # corner 1\n\
            v 20 0 0\n\
            v 20 6 0\n\
            v 6 6 0\n\
            v 6 16 0\n\
            v 0 16 0\n\
            v 0 0 5\n\
            v 20 0 5\n\
            v 20 6 5\n\
            v 6 6 5\n\
            v 6 16 5\n\
            v 0 16 5\n\
            f 1 6 5 4 3 2 # concave bottom 6-gon\n\
            f 7 8 9 10 11 12 # concave top 6-gon\n\
            f 1 2 8 7\n\
            f 2 3 9 8\n\
            f 3 4 10 9\n\
            f 4 5 11 10\n\
            f 5 6 12 11\n\
            f 6 1 7 12\n";
        let mesh = import_obj(obj.as_bytes()).unwrap();
        let m = analyze_mesh(&mesh);
        assert!(m.is_watertight && m.is_outward_winding);
        assert_eq!(m.euler_characteristic, 2);
        // L-shape area = 20*6 + 6*10 = 180, height = 5 => volume = 900.0 exact!
        assert!((m.volume - 900.0).abs() < 1e-4, "got {}", m.volume);

        // Participate seamlessly in CSG difference + scale + translate
        let mut vfiles = BTreeMap::new();
        vfiles.insert("l.obj".to_string(), obj.as_bytes().to_vec());
        let opts = CompileOptions {
            virtual_files: vfiles,
            ..CompileOptions::default()
        };
        let scad = r#"
            difference() {
                translate([2, 3, 0]) scale([1, 1, 2]) import("l.obj");
                translate([5, 6, -1]) cylinder(h=12, r=1.5, $fn=16);
            }
        "#;
        let out = compile_scad_full(scad, &opts).unwrap();
        let dm = analyze_mesh(&out.mesh);
        assert!(dm.is_watertight && dm.is_outward_winding);
        assert_eq!(dm.euler_characteristic, 0);
        assert!(
            dm.volume > 1720.0 && dm.volume < 1740.0,
            "got {}",
            dm.volume
        );
    }

    #[test]
    fn test_60_import_3mf_roundtrip_components_colors_and_security_guards() {
        // 1. Export colored mesh to 3MF and round-trip back through import_3mf()
        let colored = compile_scad("color(\"crimson\") cube([10, 8, 6]);").unwrap();
        let zbytes = export_3mf(&colored);
        let rt = import_3mf(&zbytes).unwrap();
        let m = analyze_mesh(&rt);
        assert!(m.is_watertight && m.is_outward_winding);
        assert!((m.volume - 480.0).abs() < 1e-3);
        assert!(rt.has_colors());

        // 2. Tampering a payload byte must fail CRC32 check
        let mut tampered = zbytes.clone();
        if let Some(pos) = tampered.windows(7).position(|w| w == b"vertex ") {
            tampered[pos] ^= 0x01;
            assert!(import_3mf(&tampered).is_err());
        }

        // 3. Path traversal inside ZIP entry must be blocked with PathViolation
        let evil_zip = {
            let name = b"../../evil.model";
            let data = b"<model/>";
            let mut out = Vec::new();
            let mut cd = Vec::new();
            out.extend_from_slice(&0x0403_4B50u32.to_le_bytes());
            out.extend_from_slice(&20u16.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(&0u32.to_le_bytes());
            out.extend_from_slice(&(data.len() as u32).to_le_bytes());
            out.extend_from_slice(&(data.len() as u32).to_le_bytes());
            out.extend_from_slice(&(name.len() as u16).to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(name);
            out.extend_from_slice(data);

            let cd_off = out.len() as u32;
            cd.extend_from_slice(&0x0201_4B50u32.to_le_bytes());
            cd.extend_from_slice(&20u16.to_le_bytes());
            cd.extend_from_slice(&20u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u32.to_le_bytes());
            cd.extend_from_slice(&(data.len() as u32).to_le_bytes());
            cd.extend_from_slice(&(data.len() as u32).to_le_bytes());
            cd.extend_from_slice(&(name.len() as u16).to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes());
            cd.extend_from_slice(&0u32.to_le_bytes());
            cd.extend_from_slice(&0u32.to_le_bytes());
            cd.extend_from_slice(name);
            let cd_size = cd.len() as u32;
            out.extend_from_slice(&cd);
            out.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(&1u16.to_le_bytes());
            out.extend_from_slice(&1u16.to_le_bytes());
            out.extend_from_slice(&cd_size.to_le_bytes());
            out.extend_from_slice(&cd_off.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out
        };
        let err = import_3mf(&evil_zip).unwrap_err();
        assert!(matches!(err, ScadError::PathViolation(_)), "got {err}");

        // 4. Zip bomb (declared 50 MiB uncompressed inside tiny entry) rejected with LimitExceeded
        let mut bomb = zbytes.clone();
        // Overwrite declared uncompressed size in central directory of entry 0 to 50 MiB
        if let Some(cd_pos) = bomb
            .windows(4)
            .position(|w| w == 0x0201_4B50u32.to_le_bytes())
        {
            let fake_uncomp = (50u32 * 1024 * 1024).to_le_bytes();
            bomb[cd_pos + 24..cd_pos + 28].copy_from_slice(&fake_uncomp);
            let err = import_3mf(&bomb).unwrap_err();
            assert!(matches!(err, ScadError::LimitExceeded(_)), "got {err}");
        }
    }

    #[test]
    fn test_61_parallel_lattice_1000_and_2000_byte_deterministic() {
        // 10x10x10 = 1,000-cell 3D lattice (tests nested-grid rayon parallelization)
        let scad_1000 = r#"
            for (x = [0 : 9])
                for (y = [0 : 9])
                    for (z = [0 : 9])
                        translate([x * 4, y * 4, z * 4]) cube([2, 2, 2]);
        "#;
        let m1 = compile_scad(scad_1000).unwrap();
        let m2 = compile_scad(scad_1000).unwrap();
        assert_eq!(export_stl_binary(&m1), export_stl_binary(&m2));
        assert_eq!(export_3mf(&m1), export_3mf(&m2));
        let metrics = analyze_mesh(&m1);
        assert!(metrics.is_watertight);
        assert!(metrics.is_manifold);
        assert_eq!(metrics.connected_components, 1000);
        assert_eq!(metrics.euler_characteristic, 2000);
        assert_eq!(metrics.genus, Some(0));
        assert_close(metrics.volume, 8000.0, 1e-4);

        // 50x40 = 2,000-cell parametric lattice + parallel multi-child union with echoes
        let scad_2000 = r#"
            union() {
                for (x = [0 : 49])
                    for (y = [0 : 39])
                        translate([x * 6, y * 6, 0]) cube([2, 2, 3]);
            }
        "#;
        let b1 = compile_scad(scad_2000).unwrap();
        let b2 = compile_scad(scad_2000).unwrap();
        assert_eq!(export_stl_binary(&b1), export_stl_binary(&b2));
        let bm = analyze_mesh(&b1);
        assert!(bm.is_watertight);
        assert!(bm.is_manifold);
        assert_eq!(bm.connected_components, 2000);
        assert_eq!(bm.euler_characteristic, 4000);
        assert_close(bm.volume, 24000.0, 1e-4);

        // Verify echo ordering stays 100% deterministic under parallel multi-child evaluation.
        let scad_echoes = r#"
            union() {
                for (i = [0 : 5]) { echo("a", i); translate([i * 10, 0, 0]) cube(3); }
                for (i = [0 : 5]) { echo("b", i); translate([i * 10, 10, 0]) cube(3); }
                for (i = [0 : 5]) { echo("c", i); translate([i * 10, 20, 0]) cube(3); }
                for (i = [0 : 5]) { echo("d", i); translate([i * 10, 30, 0]) cube(3); }
            }
        "#;
        let out1 = compile_scad_full(scad_echoes, &CompileOptions::default()).unwrap();
        let out2 = compile_scad_full(scad_echoes, &CompileOptions::default()).unwrap();
        assert_eq!(out1.echoes, out2.echoes);
        assert_eq!(out1.echoes.len(), 24);
        assert_eq!(out1.echoes[0], "ECHO: \"a\", 0");
        assert_eq!(out1.echoes[6], "ECHO: \"b\", 0");
        assert_eq!(out1.echoes[23], "ECHO: \"d\", 5");
        assert_eq!(export_stl_binary(&out1.mesh), export_stl_binary(&out2.mesh));
    }

    #[test]
    fn test_62_roof_convex_concave_and_hollow_watertight_manifold() {
        // 1. Square [10, 10]: pyramid height 5, volume 10^3 / 6 = 166.6667
        let sq = compile_scad("roof() square([10, 10]);").unwrap();
        let m_sq = analyze_mesh(&sq);
        assert!(m_sq.is_watertight);
        assert!(m_sq.is_manifold);
        assert!(m_sq.is_outward_winding);
        assert_eq!(m_sq.euler_characteristic, 2);
        assert_eq!(m_sq.genus, Some(0));
        assert_close(m_sq.bbox_max[2], 5.0, 1e-5);
        assert_close(m_sq.volume, 1000.0 / 6.0, 1e-4);

        // 2. Rectangle [10, 6]: hipped roof height 3, volume W^2*(3L-W)/12 = 36*24/12 = 72
        let rect = compile_scad("roof(method=\"straight\") square([10, 6]);").unwrap();
        let m_rect = analyze_mesh(&rect);
        assert!(m_rect.is_watertight);
        assert!(m_rect.is_manifold);
        assert_eq!(m_rect.euler_characteristic, 2);
        assert_eq!(m_rect.genus, Some(0));
        assert_close(m_rect.bbox_max[2], 3.0, 1e-5);
        assert_close(m_rect.volume, 72.0, 1e-4);

        // 3. Circle r=8, $fn=32: apothem h = 8 * cos(pi/32), cone-pyramid vol = A * h / 3
        let circ = compile_scad("roof() circle(r=8, $fn=32);").unwrap();
        let m_circ = analyze_mesh(&circ);
        assert!(m_circ.is_watertight);
        assert!(m_circ.is_manifold);
        assert_eq!(m_circ.euler_characteristic, 2);
        let h_exp = 8.0 * (PI / 32.0).cos();
        let area_exp = 32.0 * 0.5 * 64.0 * (2.0 * PI / 32.0).sin();
        assert_close(m_circ.bbox_max[2], h_exp, 1e-4);
        assert_close(m_circ.volume, area_exp * h_exp / 3.0, 1e-3);

        // 4. Concave symmetric L-shape: height 3, exact integral of A(z) = (6-2z)(30-2z) over [0,3] = 252.0
        let l_sym =
            compile_scad("roof() polygon([[0,0],[20,0],[20,6],[6,6],[6,16],[0,16]]);").unwrap();
        let m_lsym = analyze_mesh(&l_sym);
        assert!(m_lsym.is_watertight);
        assert!(m_lsym.is_manifold);
        assert_eq!(m_lsym.euler_characteristic, 2);
        assert_close(m_lsym.bbox_max[2], 3.0, 1e-4);
        assert_close(m_lsym.volume, 252.0, 1e-4);

        // 5. Concave asymmetric L-shape (width 10 & width 6 arms): height 5
        let l_asym = compile_scad(
            "roof(method=\"straight\") polygon([[0,0],[20,0],[20,6],[10,6],[10,16],[0,16]]);",
        )
        .unwrap();
        let m_lasym = analyze_mesh(&l_asym);
        assert!(m_lasym.is_watertight);
        assert!(m_lasym.is_manifold);
        assert_eq!(m_lasym.euler_characteristic, 2);
        assert_close(m_lasym.bbox_max[2], 5.0, 1e-4);

        // 6. Hollow square frame (genus-1 torus roof): height 3, exact volume 504, chi = 0, genus = 1
        let hollow = compile_scad(
            "roof() difference() { square(20, center=true); square(8, center=true); }",
        )
        .unwrap();
        let m_hol = analyze_mesh(&hollow);
        assert!(m_hol.is_watertight);
        assert!(m_hol.is_manifold);
        assert_eq!(m_hol.euler_characteristic, 0);
        assert_eq!(m_hol.genus, Some(1));
        assert_close(m_hol.bbox_max[2], 3.0, 1e-4);
        assert_close(m_hol.volume, 504.0, 1e-2);

        // 7. Unknown roof method returns clean error
        assert!(compile_scad("roof(method=\"bogus\") square(10);").is_err());
    }

    #[test]
    fn test_63_import_off_coff_ngon_colors_and_4_format_roundtrip() {
        // COFF concave 6-gon L-prism with inline header counts, comments, and RGBA face colors
        let coff = "\
# Concave L-bracket prism in COFF format
COFF 12 8 0
0 0 0 255 0 0 255
20 0 0 255 0 0 255
20 6 0 255 0 0 255
6 6 0 255 0 0 255
6 16 0 255 0 0 255
0 16 0 255 0 0 255
0 0 5 0 128 255 255
20 0 5 0 128 255 255
20 6 5 0 128 255 255
6 6 5 0 128 255 255
6 16 5 0 128 255 255
0 16 5 0 128 255 255
6 0 5 4 3 2 1 0.8 0.2 0.2 1.0 # concave bottom
6 6 7 8 9 10 11 0.2 0.6 0.9 1.0 # concave top
4 0 1 7 6 200 200 200
4 1 2 8 7 200 200 200
4 2 3 9 8 200 200 200
4 3 4 10 9 200 200 200
4 4 5 11 10 200 200 200
4 5 0 6 11 200 200 200
";
        let mesh = import_off(coff.as_bytes()).unwrap();
        assert!(mesh.has_colors());
        let m = analyze_mesh(&mesh);
        assert!(m.is_watertight);
        assert!(m.is_manifold);
        assert!(m.is_outward_winding);
        assert_eq!(m.euler_characteristic, 2);
        assert_eq!(m.genus, Some(0));
        // Area = 20*6 + 6*10 = 180, height = 5 => volume = 900
        assert_close(m.volume, 900.0, 1e-3);

        // Full 4-format round-trip chain on a genus-1 drilled block:
        // CSG -> Binary STL -> ASCII STL -> OBJ -> OFF -> 3MF -> verify V - E + F = 2*(1 - g)
        let orig = compile_scad(
            "difference() { cube([20, 20, 10], center=true); cylinder(h=14, r=4, center=true, $fn=24); }",
        )
        .unwrap();
        let m0 = analyze_mesh(&orig);
        assert!(m0.is_watertight && m0.is_manifold);
        assert_eq!(m0.euler_characteristic, 0);
        assert_eq!(m0.genus, Some(1));

        let m_bin = import_stl(&export_stl_binary(&orig)).unwrap();
        let m_asc = import_stl(export_stl_ascii(&m_bin, "drilled").as_bytes()).unwrap();
        let m_obj = import_obj(export_obj(&m_asc).as_bytes()).unwrap();
        let m_off = import_off(export_off(&m_obj).as_bytes()).unwrap();
        let m_3mf = import_3mf(&export_3mf(&m_off)).unwrap();

        for (label, cur) in [
            ("binstl", &m_bin),
            ("asciistl", &m_asc),
            ("obj", &m_obj),
            ("off", &m_off),
            ("3mf", &m_3mf),
        ] {
            let cm = analyze_mesh(cur);
            assert!(cm.is_watertight, "{label} not watertight");
            assert!(cm.is_manifold, "{label} not manifold");
            assert_eq!(cm.euler_characteristic, 0, "{label} euler mismatch");
            assert_eq!(cm.genus, Some(1), "{label} genus mismatch");
            assert_close(cm.volume, m0.volume, 0.2);
            assert_close(cm.surface_area, m0.surface_area, 0.2);
        }
    }

    #[test]
    fn test_64_strict_mesh_self_healing_winding_duplicates_and_holes() {
        let base = compile_scad("cube([10, 10, 10]);").unwrap();
        assert_eq!(base.triangles.len(), 12);

        // 1. Corrupt winding on half the faces + inject duplicate face + opposite fin pair
        let mut corrupted = base.clone();
        for (i, tri) in corrupted.triangles.iter_mut().enumerate() {
            if i % 2 == 0 {
                tri.swap(1, 2);
            }
        }
        let dup = corrupted.triangles[0];
        corrupted.triangles.push(dup);
        // Add zero-volume fin pair [0,1,2] + [0,2,1] using valid vertices
        corrupted.triangles.push([0, 1, 6]);
        corrupted.triangles.push([0, 6, 1]);

        let healed = heal_mesh(corrupted);
        let hm = analyze_mesh(&healed);
        assert!(hm.is_watertight);
        assert!(hm.is_manifold);
        assert!(hm.is_outward_winding);
        assert_eq!(hm.euler_characteristic, 2);
        assert_eq!(hm.genus, Some(0));
        assert_close(hm.volume, 1000.0, 1e-6);

        // 2. Remove one triangle (open triangular hole) and heal back to watertight manifold
        let mut holed = base.clone();
        holed.triangles.pop();
        assert!(!analyze_mesh(&holed).is_watertight);
        assert_eq!(analyze_mesh(&holed).boundary_edges, 3);
        let stitched = heal_mesh(holed);
        let sm = analyze_mesh(&stitched);
        assert!(sm.is_watertight);
        assert!(sm.is_manifold);
        assert!(sm.is_outward_winding);
        assert_eq!(sm.euler_characteristic, 2);
        assert_eq!(sm.genus, Some(0));
        assert_close(sm.volume, 1000.0, 1e-6);

        // 3. Remove two coplanar triangles (open quad face) and heal back to watertight manifold
        let mut open_top = base;
        open_top.triangles.retain(|&[a, b, c]| {
            let za = open_top.vertices[a].2;
            let zb = open_top.vertices[b].2;
            let zc = open_top.vertices[c].2;
            !((za - 10.0).abs() < 1e-6 && (zb - 10.0).abs() < 1e-6 && (zc - 10.0).abs() < 1e-6)
        });
        assert_eq!(analyze_mesh(&open_top).boundary_edges, 4);
        let healed_top = heal_mesh(open_top);
        let tm = analyze_mesh(&healed_top);
        assert!(tm.is_watertight);
        assert!(tm.is_manifold);
        assert_eq!(tm.euler_characteristic, 2);
        assert_close(tm.volume, 1000.0, 1e-6);
    }

    proptest! {
        #[test]
        fn prop_roof_rectangle_exact_volume_and_manifold(
            l in 2.0f64..80.0,
            w in 2.0f64..80.0,
        ) {
            let big = l.max(w);
            let small = l.min(w);
            let scad = format!("roof() square([{l:.3}, {w:.3}]);");
            let mesh = compile_scad(&scad).unwrap();
            let m = analyze_mesh(&mesh);
            prop_assert!(m.all_vertices_finite);
            prop_assert!(m.is_watertight);
            prop_assert!(m.is_manifold);
            prop_assert!(m.is_outward_winding);
            prop_assert_eq!(m.euler_characteristic, 2);
            prop_assert_eq!(m.genus, Some(0));
            let expected_h = small * 0.5;
            let expected_v = small * small * (3.0 * big - small) / 12.0;
            prop_assert!((m.bbox_max[2] - expected_h).abs() < 1e-2);
            prop_assert!((m.volume - expected_v).abs() <= (expected_v * 1e-3).max(1e-2));
        }

        #[test]
        fn prop_heal_mesh_never_panics_and_preserves_finiteness(
            coords in proptest::collection::vec((-50.0f64..50.0, -50.0f64..50.0, -50.0f64..50.0), 3..16),
            tris in proptest::collection::vec((0usize..20, 0usize..20, 0usize..20), 0..24),
        ) {
            let vertices: Vec<Vec3> = coords.into_iter().map(|(x, y, z)| Vec3(x, y, z)).collect();
            let triangles: Vec<[usize; 3]> = tris.into_iter().map(|(a, b, c)| [a, b, c]).collect();
            let mesh = TriangleMesh {
                vertices,
                triangles,
                triangle_colors: Vec::new(),
            };
            let healed = heal_mesh(mesh);
            let m = analyze_mesh(&healed);
            prop_assert!(m.all_vertices_finite);
        }

        #[test]
        fn prop_parallel_grid_deterministic_stl_and_volume(
            nx in 2usize..7,
            ny in 2usize..7,
        ) {
            let scad = format!(
                "for (x=[0:{}]) for (y=[0:{}]) translate([x*5, y*5, 0]) cube([2, 2, 3]);",
                nx - 1,
                ny - 1
            );
            let m1 = compile_scad(&scad).unwrap();
            let m2 = compile_scad(&scad).unwrap();
            prop_assert_eq!(export_stl_binary(&m1), export_stl_binary(&m2));
            let m = analyze_mesh(&m1);
            prop_assert!(m.is_watertight);
            prop_assert!(m.is_manifold);
            prop_assert_eq!(m.connected_components, nx * ny);
            prop_assert_eq!(m.euler_characteristic, (2 * nx * ny) as i64);
            let exp_vol = (nx * ny) as f64 * 12.0;
            prop_assert!((m.volume - exp_vol).abs() < 1e-3);
        }

        #[test]
        fn prop_parse_imgsize_and_camera_never_panic(raw in ".*") {
            let _ = parse_imgsize(&raw);
            let _ = parse_camera(&raw);
            let _ = parse_projection(&raw);
            let _ = parse_shading(&raw);
        }

        #[test]
        fn prop_render_png_valid_and_deterministic(
            sx in 4.0f64..30.0,
            sy in 4.0f64..30.0,
            sz in 4.0f64..30.0,
            rx in 15.0f64..85.0,
            rz in 0.0f64..359.0,
            ortho in proptest::bool::ANY,
            edges in proptest::bool::ANY,
        ) {
            let mesh = make_box(sx, sy, sz, true);
            let opts = RenderOptions {
                width: 96,
                height: 72,
                camera: CameraSpec::Gimbal {
                    target: Vec3::ZERO,
                    rot_deg: Vec3(rx, 0.0, rz),
                    distance: 0.0,
                },
                projection: if ortho {
                    ProjectionMode::Orthographic
                } else {
                    ProjectionMode::Perspective
                },
                shading: ShadingMode::Phong,
                draw_edges: edges,
                ..RenderOptions::default()
            };
            let r1 = render_mesh_png(&mesh, &opts).unwrap();
            let r2 = render_mesh_png(&mesh, &opts).unwrap();
            prop_assert_eq!(&r1.png_bytes, &r2.png_bytes);
            let info = inspect_png(&r1.png_bytes, OPENSCAD_DEFAULT_BG).unwrap();
            prop_assert_eq!(info.width, 96);
            prop_assert_eq!(info.height, 72);
            prop_assert!(info.non_background_pixels > 50);
        }

        #[test]
        fn prop_bvh_multi_hole_difference_exact_volume_and_genus(
            nx in 2usize..=3,
            ny in 1usize..=2,
            r_raw in 1.2f64..2.2,
        ) {
            let r = (r_raw * 1000.0).round() / 1000.0;
            let pitch = 8.0;
            let w = (nx as f64) * pitch + 8.0;
            let h = (ny as f64) * pitch + 8.0;
            let t = 4.0;
            let scad = format!(
                "difference() {{\n\
                    cube([{w:.3}, {h:.3}, {t:.3}]);\n\
                    for (ix = [0:{}], iy = [0:{}])\n\
                        translate([8.0 + ix * {pitch:.3}, 8.0 + iy * {pitch:.3}, -1])\n\
                            cylinder(r={r:.3}, h={:.3}, $fn=12);\n\
                }}",
                nx - 1,
                ny - 1,
                t + 2.0
            );
            let mesh = compile_scad(&scad).unwrap();
            let m = analyze_mesh(&mesh);
            let holes = nx * ny;
            // Exact polygon cylinder area for $fn=12: (12/2) * r^2 * sin(2*pi/12) = 3 * r^2
            let hole_area = 6.0 * r * r * (2.0 * PI / 12.0).sin();
            let expected_vol = w * h * t - (holes as f64) * hole_area * t;
            prop_assert!(m.all_vertices_finite);
            prop_assert!(m.is_watertight);
            prop_assert!(m.is_manifold);
            prop_assert!(m.is_outward_winding);
            prop_assert_eq!(m.euler_characteristic, 2 * (1 - holes as i64));
            prop_assert!((m.volume - expected_vol).abs() <= 0.05);
        }
    }

    #[test]
    fn test_99_render_png_auto_camera_phong_colored_and_wireframe() {
        let scad = r#"
            color([0.9, 0.2, 0.2, 1.0]) translate([-14, 0, 0]) cube([10, 10, 10], center=true);
            color([0.2, 0.75, 0.3, 1.0]) cylinder(r=6, h=14, center=true, $fn=24);
            color([0.2, 0.4, 0.95, 0.65]) translate([14, 0, 0]) sphere(r=6, $fn=20);
        "#;
        let mesh = compile_scad(scad).unwrap();

        // 1. Default 800x600 auto-framed Phong render
        let out_default = render_mesh_png(&mesh, &RenderOptions::default()).unwrap();
        let info_default = inspect_png(&out_default.png_bytes, OPENSCAD_DEFAULT_BG).unwrap();
        assert_eq!(info_default.width, 800);
        assert_eq!(info_default.height, 600);
        assert!(info_default.non_background_pixels > 20_000);
        assert!(info_default.distinct_colors > 40);
        assert_eq!(
            out_default.png_bytes,
            render_mesh_png(&mesh, &RenderOptions::default())
                .unwrap()
                .png_bytes
        );

        // 2. Custom LookAt camera + Orthographic + Flat + Edges
        let opts_ortho = RenderOptions {
            width: 320,
            height: 240,
            camera: parse_camera("35,-40,28,0,0,0").unwrap(),
            projection: ProjectionMode::Orthographic,
            shading: ShadingMode::Flat,
            draw_edges: true,
            ..RenderOptions::default()
        };
        let out_ortho = render_mesh_png(&mesh, &opts_ortho).unwrap();
        let info_ortho = inspect_png(&out_ortho.png_bytes, OPENSCAD_DEFAULT_BG).unwrap();
        assert_eq!(info_ortho.width, 320);
        assert_eq!(info_ortho.height, 240);
        assert!(info_ortho.non_background_pixels > 2_000);

        // 3. Wireframe mode
        let opts_wire = RenderOptions {
            width: 320,
            height: 240,
            shading: ShadingMode::Wireframe,
            ..RenderOptions::default()
        };
        let out_wire = render_mesh_png(&mesh, &opts_wire).unwrap();
        let info_wire = inspect_png(&out_wire.png_bytes, OPENSCAD_DEFAULT_BG).unwrap();
        assert!(info_wire.non_background_pixels > 1_000);

        // 4. Empty mesh yields valid background-only PNG
        let out_empty = render_mesh_png(
            &TriangleMesh::empty(),
            &RenderOptions {
                width: 64,
                height: 48,
                ..RenderOptions::default()
            },
        )
        .unwrap();
        let info_empty = inspect_png(&out_empty.png_bytes, OPENSCAD_DEFAULT_BG).unwrap();
        assert_eq!(info_empty.non_background_pixels, 0);

        // 5. Reject corrupted CRC / invalid imgsize / invalid camera
        let mut corrupt = out_empty.png_bytes;
        if let Some(last) = corrupt.last_mut() {
            *last ^= 0xFF;
        }
        assert!(inspect_png(&corrupt, OPENSCAD_DEFAULT_BG).is_err());
        assert!(parse_imgsize("0,100").is_err());
        assert!(parse_imgsize("8192,8192").is_err());
        assert!(parse_camera("1,2,3").is_err());
        assert!(parse_camera("1,2,3,NaN,0,0").is_err());
    }

    #[test]
    fn test_100_bvh_100_hole_perforated_plate_exact_manifold() {
        let scad = r#"
            difference() {
                cube([110, 110, 4]);
                for (ix = [0:9], iy = [0:9])
                    translate([10 + ix * 10, 10 + iy * 10, -1])
                        cylinder(r=2.0, h=6, $fn=16);
            }
        "#;
        let mesh = compile_scad(scad).unwrap();
        let m = analyze_mesh(&mesh);
        let hole_area = 8.0 * 4.0 * (2.0 * PI / 16.0).sin();
        let expected_vol = 110.0 * 110.0 * 4.0 - 100.0 * hole_area * 4.0;
        assert!(m.all_vertices_finite);
        assert!(m.is_watertight);
        assert!(m.is_manifold);
        assert!(m.is_outward_winding);
        assert_eq!(m.connected_components, 1);
        assert_eq!(m.euler_characteristic, 2 * (1 - 100));
        assert_eq!(m.genus, Some(100));
        assert_close(m.volume, expected_vol, 0.25);

        // Determinism check across repeated runs
        let mesh2 = compile_scad(scad).unwrap();
        assert_eq!(export_stl_binary(&mesh), export_stl_binary(&mesh2));
    }

    #[test]
    fn test_101_bvh_difference_preserves_cavities_and_flush_coplanar_cutters() {
        // Cutter with overlapping + disjoint + flush coplanar + edge-notched geometry
        let scad = r#"
            difference() {
                cube([40, 20, 6]);
                // Flush coplanar pocket on top face
                translate([4, 4, 3]) cube([8, 12, 3]);
                // Disjoint through-hole
                translate([22, 10, -1]) cylinder(r=3, h=8, $fn=20);
                // Edge notch breaking through +X wall
                translate([36, 6, -1]) cube([8, 8, 8]);
            }
        "#;
        let mesh = compile_scad(scad).unwrap();
        let m = analyze_mesh(&mesh);
        let hole_area = 10.0 * 9.0 * (2.0 * PI / 20.0).sin();
        let expected_vol =
            40.0 * 20.0 * 6.0 - (8.0 * 12.0 * 3.0) - (hole_area * 6.0) - (4.0 * 8.0 * 6.0);
        assert!(m.is_watertight);
        assert!(m.is_manifold);
        assert!(m.is_outward_winding);
        assert_close(m.volume, expected_vol, 0.1);
    }

    #[test]
    fn test_102_compile_scad_file_tracks_include_and_use_dependencies() {
        let dir =
            std::env::temp_dir().join(format!("openscad_rs_dep_track_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let inc_path = dir.join("constants.scad");
        let use_path = dir.join("helpers.scad");
        let main_path = dir.join("main.scad");
        std::fs::write(&inc_path, "SIZE = 12;\n").unwrap();
        std::fs::write(&use_path, "module blk(s) { cube([s, s, s]); }\n").unwrap();
        std::fs::write(
            &main_path,
            "include <constants.scad>\nuse <helpers.scad>\nblk(SIZE);\n",
        )
        .unwrap();

        let out = compile_scad_file(&main_path, &BTreeMap::new()).unwrap();
        let m = analyze_mesh(&out.mesh);
        assert_close(m.volume, 1728.0, 1e-3);
        assert!(out
            .dependencies
            .contains(&std::fs::canonicalize(&main_path).unwrap()));
        assert!(out
            .dependencies
            .contains(&std::fs::canonicalize(&inc_path).unwrap()));
        assert!(out
            .dependencies
            .contains(&std::fs::canonicalize(&use_path).unwrap()));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn test_103_check_printability_clean_solid_vs_overhang_vs_floating_vs_thin_wall() {
        // 1. Clean printable solid block (20x20x20 sitting on Z=0)
        let clean = compile_scad("cube([20, 20, 20]);").unwrap();
        let rep = check_printability(&clean, &PrintCheckOptions::default());
        assert!(rep.printable);
        assert!(rep.ready_without_supports);
        assert_eq!(rep.connected_components, 1);
        assert_eq!(rep.floating_islands, 0);
        assert!(!rep.overhangs.needs_supports);
        assert_close(rep.overhangs.overhang_area_mm2, 0.0, 1e-6);
        assert_close(rep.overhangs.bed_contact_area_mm2, 400.0, 1e-2);
        assert!(!rep.wall_thickness.has_thin_walls);
        assert!(rep.wall_thickness.min_wall_mm.unwrap() >= 19.9);
        assert!(rep.build_plates.iter().all(|bp| bp.fits));
        assert_eq!(rep.filament_estimates.len(), 4);
        let pla = rep
            .filament_estimates
            .iter()
            .find(|f| f.material == "PLA")
            .unwrap();
        // 8 cm^3 * 1.24 g/cm^3 = 9.92 g
        assert_close(pla.mass_g, 9.92, 0.02);

        // 2. 90-degree horizontal cantilever overhang
        let overhang = compile_scad(
            "union() { cube([10, 10, 20]); translate([0, 0, 14]) cube([28, 10, 6]); }",
        )
        .unwrap();
        let orep = check_printability(&overhang, &PrintCheckOptions::default());
        assert!(orep.printable);
        assert!(!orep.ready_without_supports);
        assert!(orep.overhangs.needs_supports);
        assert!(orep.overhangs.worst_overhang_deg >= 89.0);
        assert_close(orep.overhangs.overhang_area_mm2, 180.0, 1.0);

        // 3. Floating disconnected island above base
        let floating =
            compile_scad("cube([20, 20, 4]); translate([5, 5, 12]) cube([10, 10, 6]);").unwrap();
        let frep = check_printability(&floating, &PrintCheckOptions::default());
        assert_eq!(frep.connected_components, 2);
        assert_eq!(frep.floating_islands, 1);
        assert!(frep.overhangs.needs_supports);
        assert!(frep.issues.iter().any(|i| i.code == "floating_island"));
        assert!(frep
            .issues
            .iter()
            .any(|i| i.code == "disconnected_components"));

        // 4. Ultra-thin 0.4mm wall enclosure
        let thin = compile_scad(
            "difference() { cube([20, 20, 12]); translate([0.4, 0.4, 0.4]) cube([19.2, 19.2, 13]); }",
        )
        .unwrap();
        let trep = check_printability(&thin, &PrintCheckOptions::default());
        assert!(trep.wall_thickness.has_thin_walls);
        assert!(trep.wall_thickness.min_wall_mm.unwrap() < 0.8);
        assert!(trep.issues.iter().any(|i| i.code == "thin_wall"));

        // 5. Oversized part exceeding both 220x220x250 and 256x256x256 plates
        let huge = compile_scad("cube([300, 100, 10]);").unwrap();
        let hrep = check_printability(&huge, &PrintCheckOptions::default());
        assert!(hrep
            .build_plates
            .iter()
            .all(|bp| !bp.fits && !bp.fits_rotated_xy));
        assert!(hrep.issues.iter().any(|i| i.code == "exceeds_build_plate"));
    }

    #[test]
    fn test_104_parametric_assembly_bom_multi_color_and_volume_conservation() {
        let scad = r#"
            color([0.85, 0.2, 0.2, 1.0]) cube([10, 10, 10]);
            color([0.2, 0.5, 0.9, 1.0]) translate([20, 0, 0]) cube([12, 8, 6]);
            color([0.85, 0.2, 0.2, 1.0]) translate([40, 0, 0]) cube([6, 6, 6]);
        "#;
        let mesh = compile_scad(scad).unwrap();
        let bom = build_assembly_bom(&mesh);
        assert_eq!(bom.total_parts, 3);
        assert_eq!(bom.color_groups.len(), 2);
        let sum_vol: f64 = bom.parts.iter().map(|p| p.volume_mm3).sum();
        assert_close(sum_vol, 1000.0 + 576.0 + 216.0, 1e-2);
        assert_close(bom.total_volume_mm3, sum_vol, 1e-2);
    }

    #[test]
    fn test_105_render_contact_sheet_png_4view_deterministic_and_valid() {
        let scad = r#"
            $fn = 20;
            difference() {
                union() {
                    cube([36, 22, 10]);
                    translate([0, 0, 10]) cube([12, 22, 14]);
                }
                translate([24, 11, -1]) cylinder(r=4, h=14);
            }
        "#;
        let mesh = compile_scad(scad).unwrap();
        let opts = RenderOptions {
            width: 800,
            height: 600,
            ..RenderOptions::default()
        };
        let sheet1 = render_contact_sheet_png(&mesh, &opts).unwrap();
        let sheet2 = render_contact_sheet_png(&mesh, &opts).unwrap();
        assert_eq!(sheet1.png_bytes, sheet2.png_bytes);
        assert_eq!(sheet1.width, 800);
        assert_eq!(sheet1.height, 600);
        assert_eq!(sheet1.views.len(), 4);
        assert_eq!(sheet1.views[0].name, "FRONT");
        assert_eq!(sheet1.views[1].name, "TOP");
        assert_eq!(sheet1.views[2].name, "RIGHT");
        assert_eq!(sheet1.views[3].name, "ISO");
        for v in &sheet1.views {
            assert!(
                v.coverage_ratio > 0.08,
                "expected non-trivial geometry in view {}, got {:.4}",
                v.name,
                v.coverage_ratio
            );
        }
        let info = inspect_png(&sheet1.png_bytes, OPENSCAD_DEFAULT_BG).unwrap();
        assert_eq!(info.width, 800);
        assert_eq!(info.height, 600);
        assert!(info.distinct_colors >= 20);

        // Reject degenerate dimensions
        let tiny_opts = RenderOptions {
            width: 2,
            height: 2,
            ..RenderOptions::default()
        };
        assert!(render_contact_sheet_png(&mesh, &tiny_opts).is_err());
    }

    proptest! {
        #[test]
        fn prop_check_printability_and_bom_invariants(
            w in 2.0f64..80.0,
            d in 2.0f64..80.0,
            h in 2.0f64..80.0,
            max_ovh in 10.0f64..85.0,
            min_wall in 0.2f64..5.0
        ) {
            let mesh = make_box(w, d, h, false);
            let opts = PrintCheckOptions {
                max_overhang_deg: max_ovh,
                min_wall_mm: min_wall,
                ..PrintCheckOptions::default()
            };
            let rep = check_printability(&mesh, &opts);
            prop_assert!(rep.printable);
            prop_assert_eq!(rep.connected_components, 1);
            prop_assert_eq!(rep.floating_islands, 0);
            prop_assert!((0.0..=100.0).contains(&rep.overhangs.overhang_area_pct));
            prop_assert!((rep.volume_mm3 - w * d * h).abs() < 0.05);
            let min_dim = w.min(d).min(h);
            if let Some(mw) = rep.wall_thickness.min_wall_mm {
                prop_assert!((mw - min_dim).abs() < 0.05);
            }
            let bom = build_assembly_bom(&mesh);
            prop_assert_eq!(bom.total_parts, 1);
            prop_assert!((bom.total_volume_mm3 - rep.volume_mm3).abs() < 0.05);
        }

        #[test]
        fn prop_contact_sheet_png_always_valid(
            w in 64u32..320,
            h in 64u32..240,
            sx in 4.0f64..30.0,
            sy in 4.0f64..30.0,
            sz in 4.0f64..30.0
        ) {
            let mesh = make_box(sx, sy, sz, true);
            let opts = RenderOptions {
                width: w,
                height: h,
                ..RenderOptions::default()
            };
            let sheet = render_contact_sheet_png(&mesh, &opts).unwrap();
            let info = inspect_png(&sheet.png_bytes, OPENSCAD_DEFAULT_BG).unwrap();
            prop_assert_eq!(info.width, w);
            prop_assert_eq!(info.height, h);
            prop_assert!(sheet.views.iter().all(|v| v.covered_pixels > 0));
        }

        #[test]
        fn prop_plate_arranger_zero_overlap_and_bed_containment(
            w1 in 8.0f64..40.0,
            d1 in 8.0f64..40.0,
            h1 in 4.0f64..25.0,
            w2 in 8.0f64..40.0,
            d2 in 8.0f64..40.0,
            h2 in 4.0f64..25.0,
            z_off in 5.0f64..60.0,
            spacing in 1.0f64..10.0,
        ) {
            let mut m1 = make_box(w1, d1, h1, false);
            let mut m2 = make_box(w2, d2, h2, false);
            m2.transform(&Mat4::translate(0.0, 0.0, h1 + z_off));
            let mut m3 = make_box(w1 * 0.6, d2 * 0.6, h2 * 0.8, false);
            m3.transform(&Mat4::translate(5.0, 5.0, h1 + h2 + z_off * 2.0));
            m1.transform(&Mat4::translate(-20.0, -15.0, 0.0));
            let combined = merge_many_meshes(vec![m1, m2, m3]);
            let orig_vol = analyze_mesh(&combined).volume;

            let opts = PlateOptions {
                bed_width_mm: 220.0,
                bed_depth_mm: 220.0,
                bed_height_mm: Some(250.0),
                spacing_mm: spacing,
                allow_rotation_90: true,
                max_overhang_deg: 45.0,
            };
            let res = arrange_build_plate(&combined, &opts).unwrap();
            prop_assert!(res.bom.all_fit);
            prop_assert_eq!(res.bom.total_parts, 3);
            prop_assert_eq!(res.bom.placed_parts, 3);
            prop_assert_eq!(res.bom.overflow_parts, 0);
            prop_assert_eq!(res.bom.floating_parts_eliminated, 2);
            prop_assert!(res.bom.zero_overlaps_verified);
            prop_assert!(res.bom.bed_contained_verified);
            for p in &res.bom.parts {
                prop_assert!(p.bed_bbox_min[2].abs() < 1e-4);
                prop_assert!(p.bed_bbox_min[0] >= -1e-4);
                prop_assert!(p.bed_bbox_min[1] >= -1e-4);
                prop_assert!(p.bed_bbox_max[0] <= 220.0 + 1e-4);
                prop_assert!(p.bed_bbox_max[1] <= 220.0 + 1e-4);
            }
            let out_metrics = analyze_mesh(&res.mesh);
            prop_assert!((out_metrics.volume - orig_vol).abs() < 0.05);
            prop_assert!(out_metrics.bbox_min[2].abs() < 1e-4);
        }

        #[test]
        fn prop_offset_2d_area_monotonicity_and_stability(
            w in 12.0f64..50.0,
            h in 12.0f64..50.0,
            d_pos in 0.5f64..5.0,
            d_neg in 0.5f64..4.0,
            chamfer in proptest::bool::ANY,
        ) {
            let base = make_square(w, h, true);
            let base_area = base.total_area();
            let expanded_r = offset_2d(&base, Some(d_pos), None, false, 16.0, 12.0, 2.0);
            let expanded_d = offset_2d(&base, None, Some(d_pos), chamfer, 16.0, 12.0, 2.0);
            let inset_d = offset_2d(&base, None, Some(-d_neg), chamfer, 16.0, 12.0, 2.0);
            prop_assert!(expanded_r.total_area() > base_area);
            prop_assert!(expanded_d.total_area() > base_area);
            prop_assert!(inset_d.total_area() > 0.0 && inset_d.total_area() < base_area);
            let expected_inset = (w - 2.0 * d_neg) * (h - 2.0 * d_neg);
            prop_assert!((inset_d.total_area() - expected_inset).abs() < 1e-2);
        }
    }

    #[test]
    fn test_106_plate_arranger_drops_floating_parts_and_packs_without_overlap() {
        let scad = r#"
            // Base at Z=0, Lid floating at Z=30, 3 cylindrical spacers floating at Z=50..70
            color([0.2, 0.5, 0.8, 1.0]) cube([50, 36, 12]);
            color([0.85, 0.3, 0.2, 1.0]) translate([0, 0, 30]) cube([50, 36, 4]);
            for (i = [0:2])
                color([0.3, 0.75, 0.4, 1.0])
                    translate([10 + i * 12, 10, 50 + i * 10])
                        cylinder(r = 5, h = 8, $fn = 24);
        "#;
        let mesh = compile_scad(scad).unwrap();
        let orig_vol = analyze_mesh(&mesh).volume;
        let opts = PlateOptions {
            bed_width_mm: 220.0,
            bed_depth_mm: 220.0,
            bed_height_mm: Some(250.0),
            spacing_mm: 4.0,
            allow_rotation_90: true,
            max_overhang_deg: 45.0,
        };
        let res = arrange_build_plate(&mesh, &opts).unwrap();
        assert!(res.bom.all_fit);
        assert_eq!(res.bom.total_parts, 5);
        assert_eq!(res.bom.placed_parts, 5);
        assert_eq!(res.bom.overflow_parts, 0);
        assert_eq!(res.bom.floating_parts_eliminated, 4);
        assert!(res.bom.zero_overlaps_verified);
        assert!(res.bom.bed_contained_verified);
        assert_close(res.bom.total_volume_mm3, orig_vol, 0.05);
        assert!(res.mesh.has_colors());

        // Determinism: running twice produces byte-identical STL and BOM JSON.
        let res2 = arrange_build_plate(&mesh, &opts).unwrap();
        assert_eq!(export_stl_binary(&res.mesh), export_stl_binary(&res2.mesh));
        assert_eq!(res.bom, res2.bom);

        // Verify 3MF round-trip preserves volume and components.
        let zbytes = export_3mf(&res.mesh);
        let rt = import_3mf(&zbytes).unwrap();
        assert_close(analyze_mesh(&rt).volume, orig_vol, 0.5);
    }

    #[test]
    fn test_107_plate_arranger_overflow_diagnostics_and_bed_parser() {
        assert_eq!(parse_bed_spec("220x220").unwrap(), (220.0, 220.0, None));
        assert_eq!(
            parse_bed_spec("256X256x250").unwrap(),
            (256.0, 256.0, Some(250.0))
        );
        assert_eq!(parse_bed_spec("180,180").unwrap(), (180.0, 180.0, None));
        assert!(parse_bed_spec("").is_err());
        assert!(parse_bed_spec("-10x20").is_err());
        assert!(parse_bed_spec("220").is_err());

        // 4 parts of 60x60 mm cannot all fit on a 100x100 mm bed with 4mm spacing.
        let scad = r#"
            for (i = [0:3])
                translate([0, 0, i * 20]) cube([60, 60, 10]);
        "#;
        let mesh = compile_scad(scad).unwrap();
        let opts = PlateOptions {
            bed_width_mm: 100.0,
            bed_depth_mm: 100.0,
            bed_height_mm: None,
            spacing_mm: 4.0,
            allow_rotation_90: true,
            max_overhang_deg: 45.0,
        };
        let res = arrange_build_plate(&mesh, &opts).unwrap();
        assert!(!res.bom.all_fit);
        assert_eq!(res.bom.total_parts, 4);
        assert_eq!(res.bom.placed_parts, 1);
        assert_eq!(res.bom.overflow_parts, 3);
        assert!(res.bom.zero_overlaps_verified);
        assert!(res.bom.bed_contained_verified);
        assert_eq!(res.bom.overflows.len(), 3);

        // Tall part exceeds explicit Z height limit.
        let tall = make_box(20.0, 20.0, 120.0, false);
        let z_opts = PlateOptions {
            bed_width_mm: 220.0,
            bed_depth_mm: 220.0,
            bed_height_mm: Some(100.0),
            spacing_mm: 4.0,
            allow_rotation_90: true,
            max_overhang_deg: 45.0,
        };
        let z_res = arrange_build_plate(&tall, &z_opts).unwrap();
        assert!(!z_res.bom.all_fit);
        assert_eq!(z_res.bom.overflow_parts, 1);
        assert!(z_res.bom.overflows[0].reason.contains("Z limit"));
    }

    #[test]
    fn test_108_plate_arranger_preserves_sealed_hollow_cavity_as_single_part() {
        // Outer cube with a completely sealed internal hollow cavity + a separate lid part.
        let scad = r#"
            difference() {
                cube([30, 30, 20]);
                translate([5, 5, 5]) cube([20, 20, 10]);
            }
            translate([0, 0, 35]) cube([30, 30, 4]);
        "#;
        let mesh = compile_scad(scad).unwrap();
        let orig_vol = analyze_mesh(&mesh).volume;
        let parts = split_solid_components(&mesh);
        assert_eq!(
            parts.len(),
            2,
            "sealed hollow cavity must stay attached to its outer solid"
        );
        let res = arrange_build_plate(&mesh, &PlateOptions::default()).unwrap();
        assert!(res.bom.all_fit);
        assert_eq!(res.bom.total_parts, 2);
        assert_eq!(res.bom.floating_parts_eliminated, 1);
        assert_close(res.bom.total_volume_mm3, orig_vol, 0.05);
    }

    #[test]
    fn test_109_text_default_font_kerning_spacing_and_offset_precision() {
        // Kerning scales with spacing just like OpenSCAD/HarfBuzz.
        let av10 = measure_text_2d(&TextParams {
            text: "AV",
            size: 10.0,
            font: "DejaVu Sans",
            spacing: 1.0,
            fn_val: 16.0,
            ..TextParams::default()
        })
        .unwrap();
        let av12 = measure_text_2d(&TextParams {
            text: "AV",
            size: 10.0,
            font: "DejaVu Sans",
            spacing: 1.2,
            fn_val: 16.0,
            ..TextParams::default()
        })
        .unwrap();
        // Exact 1.2x scaling of total advance (including kerning).
        assert_close(av12.advance[0], av10.advance[0] * 1.2, 1e-6);

        // Default font produces valid centered & top-right aligned geometry.
        let def_m = measure_text_2d(&TextParams {
            text: "RUST",
            size: 10.0,
            halign: "center",
            valign: "center",
            fn_val: 16.0,
            ..TextParams::default()
        })
        .unwrap();
        assert!(def_m.size[0] > 20.0 && def_m.size[1] > 8.0);
        assert!(def_m.position[0] < 0.0 && def_m.position[1] < 0.0);

        // Acute miter & chamfer offset stability (zero blowup, watertight).
        let acute = compile_scad(
            "linear_extrude(2) offset(delta=2, chamfer=true) polygon([[0,0],[4,0],[2,45]]);",
        )
        .unwrap();
        let am = analyze_mesh(&acute);
        assert!(am.is_watertight);
        assert!(am.all_vertices_finite);
        assert_close(am.volume, 585.333, 0.5);
    }

    #[test]
    fn test_110_projection_cut_nested_contours_and_dxf_r12_svg_laser_export() {
        // Hollow outer box containing a concentric hollow standoff at Z=0:
        // outer 40x30 minus cavity 30x20, plus inner r=5 boss minus r=2 bore.
        let scad = r#"
            $fn = 24;
            projection(cut = true)
                difference() {
                    union() {
                        difference() {
                            cube([40, 30, 12], center = true);
                            cube([30, 20, 14], center = true);
                        }
                        cylinder(h = 12, r = 5, center = true);
                    }
                    cylinder(h = 16, r = 2, center = true);
                }
        "#;
        let out = compile_scad_full(scad, &CompileOptions::default()).unwrap();
        let m2d = analyze_geometry_2d(&out.geometry_2d);
        assert!(m2d.all_points_finite);
        assert!(m2d.orientation_valid);
        assert_eq!(m2d.outer_contours, 2);
        assert_eq!(m2d.hole_contours, 2);
        assert_close(m2d.width_mm, 40.0, 1e-3);
        assert_close(m2d.height_mm, 30.0, 1e-3);
        // Area = (40*30 - 30*20) + 24*0.5*(25 - 4)*sin(2*pi/24)
        let ring_area = 24.0 * 0.5 * (25.0 - 4.0) * (2.0 * PI / 24.0).sin();
        assert_close(m2d.area_mm2, 600.0 + ring_area, 0.5);

        // DXF R12 default LWPOLYLINE export + round-trip
        let dxf = export_dxf(&out.geometry_2d);
        assert!(dxf.contains("$ACADVER\n  1\nAC1009"));
        assert!(dxf.contains("$INSUNITS\n 70\n4"));
        assert!(dxf.contains("$EXTMIN"));
        assert!(dxf.contains("$EXTMAX"));
        assert!(dxf.contains("LWPOLYLINE"));
        let rt_dxf = import_dxf(dxf.as_bytes(), None, 24.0, 12.0, 2.0).unwrap();
        assert_close(rt_dxf.total_area(), m2d.area_mm2, 0.05);

        // DXF R12 laser-cut preset emits HOLES before OUTER
        let dxf_laser = export_dxf_r12(&out.geometry_2d, &DxfExportOptions::laser_cut());
        let holes_pos = dxf_laser.find("\nHOLES\n").unwrap();
        let outer_pos = dxf_laser.find("\nOUTER\n").unwrap();
        assert!(holes_pos < outer_pos);

        // DXF R12 LINE-mode round-trip
        let dxf_lines = export_dxf_lines(&out.geometry_2d);
        assert!(dxf_lines.contains("\nLINE\n"));
        let rt_lines = import_dxf(dxf_lines.as_bytes(), None, 24.0, 12.0, 2.0).unwrap();
        assert_close(rt_lines.total_area(), m2d.area_mm2, 0.05);

        // SVG default + laser-cut hairline export + native round-trip
        let svg = export_svg(&out.geometry_2d);
        assert!(svg.contains("width=\"40.000000mm\""));
        assert!(svg.contains("height=\"30.000000mm\""));
        assert!(svg.contains("fill-rule=\"evenodd\""));
        let rt_svg = parse_openscad_svg_2d(svg.as_bytes()).unwrap();
        assert_close(rt_svg.total_area(), m2d.area_mm2, 0.05);

        let svg_laser = export_svg_with_options(&out.geometry_2d, &SvgExportOptions::laser_cut());
        assert!(svg_laser.contains("fill=\"none\""));
        assert!(svg_laser.contains("stroke-width=\"0.1\""));
        assert!(svg_laser.find("id=\"holes\"").unwrap() < svg_laser.find("id=\"outer\"").unwrap());
    }

    #[test]
    fn test_111_projection_shadow_multipart_assembly_and_coplanar_z0() {
        // Multi-part assembly across 3 Z elevations projected via projection(cut=false).
        let scad = r#"
            projection(cut = false) {
                cube([20, 10, 4]);
                translate([10, 5, 12]) cube([20, 10, 4]);
                translate([40, 0, 25]) cube([10, 10, 4]);
            }
        "#;
        let out = compile_scad_full(scad, &CompileOptions::default()).unwrap();
        let m2d = analyze_geometry_2d(&out.geometry_2d);
        // 20x10 + 20x10 - 10x5 overlap + 10x10 disjoint = 200 + 200 - 50 + 100 = 450
        assert_close(m2d.area_mm2, 450.0, 1e-3);
        assert_eq!(m2d.outer_contours, 2);
        assert_eq!(m2d.hole_contours, 0);
        assert_close(m2d.bbox_min[0], 0.0, 1e-4);
        assert_close(m2d.bbox_min[1], 0.0, 1e-4);
        assert_close(m2d.bbox_max[0], 50.0, 1e-4);
        assert_close(m2d.bbox_max[1], 15.0, 1e-4);

        // Coplanar Z=0 faces resting from above and below match OpenSCAD CGAL union semantics.
        let coplanar = r#"
            projection(cut = true) {
                translate([0, 0, -5]) cube([12, 12, 5]);
                translate([6, 0, 0]) cube([12, 12, 5]);
            }
        "#;
        let out_c = compile_scad_full(coplanar, &CompileOptions::default()).unwrap();
        assert_close(out_c.geometry_2d.total_area(), 18.0 * 12.0, 1e-2);
    }

    #[test]
    fn test_112_import_stl_binary_ascii_solid_header_and_csg() {
        // Create a Binary STL whose 80-byte header intentionally starts with "solid ".
        let box_mesh = make_box(20.0, 16.0, 10.0, false);
        let mut bin_stl = export_stl_binary(&box_mesh);
        let tricky = b"solid tricky_binary_header";
        bin_stl[..tricky.len()].copy_from_slice(tricky);

        // Also build an uppercase-VERTEX ASCII STL.
        let ascii_upper =
            export_stl_ascii(&make_box(8.0, 8.0, 6.0, false), "BOSS").replace("vertex", "VERTEX");

        let mut vfiles = BTreeMap::new();
        vfiles.insert("part_bin.stl".to_string(), bin_stl);
        vfiles.insert("boss_upper.stl".to_string(), ascii_upper.into_bytes());

        let scad = r#"
            $fn = 24;
            difference() {
                union() {
                    import("part_bin.stl");
                    translate([6, 4, 10]) import("boss_upper.stl");
                }
                translate([10, 8, -1]) cylinder(h = 20, r = 3);
            }
        "#;
        let opts = CompileOptions {
            virtual_files: vfiles,
            ..CompileOptions::default()
        };
        let out = compile_scad_full(scad, &opts).unwrap();
        let m = analyze_mesh(&out.mesh);
        assert!(m.is_watertight);
        assert_eq!(m.euler_characteristic, 0);
        let cyl_area = 24.0 * 0.5 * 9.0 * (2.0 * PI / 24.0).sin();
        let expected_vol = 20.0 * 16.0 * 10.0 + 8.0 * 8.0 * 6.0 - cyl_area * 16.0;
        assert_close(m.volume, expected_vol, 1.0);
    }

    #[test]
    fn test_113_import_dxf_origin_scale_bulge_ellipse_and_svg_packed_arcs_defs() {
        // DXF with LWPOLYLINE bulge=1.0 stadium, ELLIPSE hole, and multi-layer filtering.
        let dxf = "\
  0\nSECTION\n  2\nENTITIES\n\
  0\nLWPOLYLINE\n  8\nCUT\n 90\n4\n 70\n1\n\
 10\n10.0\n 20\n5.0\n\
 10\n30.0\n 20\n5.0\n 42\n1.0\n\
 10\n30.0\n 20\n15.0\n\
 10\n10.0\n 20\n15.0\n 42\n1.0\n\
  0\nELLIPSE\n  8\nCUT\n 10\n20.0\n 20\n10.0\n 11\n4.0\n 21\n0.0\n 40\n0.5\n 41\n0.0\n 42\n6.2831853\n\
  0\nLWPOLYLINE\n  8\nIGNORE\n 90\n4\n 70\n1\n\
 10\n0\n 20\n0\n 10\n200\n 20\n0\n 10\n200\n 20\n200\n 10\n0\n 20\n200\n\
  0\nENDSEC\n  0\nEOF\n";

        // SVG with <defs> (must be skipped!), display="none" (must be skipped!), and packed arc flags "01"
        let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="30mm" height="20mm" viewBox="0 0 30 20">
            <defs><rect x="0" y="0" width="30" height="20"/></defs>
            <g display="none"><circle cx="15" cy="10" r="9"/></g>
            <path d="M 10,0 L 20,0 A 10,10 0 0120,20 L 10,20 A 10,10 0 0110,0 Z"/>
        </svg>"#;

        let mut vfiles = BTreeMap::new();
        vfiles.insert("cam.dxf".to_string(), dxf.as_bytes().to_vec());
        vfiles.insert("packed_arc.svg".to_string(), svg.as_bytes().to_vec());
        let opts = CompileOptions {
            virtual_files: vfiles,
            ..CompileOptions::default()
        };

        // DXF origin=[20, 10], scale=2 -> stadium of len 40, r=10 (area=40*20 + pi*100) minus ellipse rx=8, ry=4 (area=pi*32)
        let dxf_out = compile_scad_full(
            "linear_extrude(height=2) import(\"cam.dxf\", layer=\"CUT\", origin=[20, 10], scale=2, $fn=32);",
            &opts,
        )
        .unwrap();
        let dm = analyze_mesh(&dxf_out.mesh);
        assert!(dm.is_watertight);
        assert_eq!(dm.euler_characteristic, 0);
        let expected_dxf_vol = (40.0 * 20.0 + PI * 100.0 - PI * 32.0) * 2.0;
        assert_close(dm.volume, expected_dxf_vol, 20.0);
        assert_close(dm.bbox_min[0], -30.0, 0.1);
        assert_close(dm.bbox_max[0], 30.0, 0.1);

        // SVG packed arc flags "01" produce exact stadium (10x20 + pi*10^2) and ignore <defs>/display=none
        let svg_out = compile_scad_full(
            "linear_extrude(height=3) import(\"packed_arc.svg\", $fn=32);",
            &opts,
        )
        .unwrap();
        let sm = analyze_mesh(&svg_out.mesh);
        assert!(sm.is_watertight);
        assert_eq!(sm.euler_characteristic, 2);
        let expected_svg_vol = (10.0 * 20.0 + PI * 100.0) * 3.0;
        assert_close(sm.volume, expected_svg_vol, 15.0);

        // Strict path sandbox rejections for import()
        for bad in [
            "import(\"../secret.stl\");",
            "import(\"sub/../../secret.dxf\");",
            "import(\"/etc/passwd\");",
            "import(\"C:\\\\secret.svg\");",
        ] {
            let err = compile_scad_full(bad, &opts).unwrap_err();
            assert!(
                matches!(err, ScadError::PathViolation(_)),
                "expected PathViolation for {bad}, got {err:?}"
            );
        }
    }

    proptest! {
        #[test]
        fn prop_projection_dxf_r12_svg_roundtrip_exact(
            w in 12.0f64..32.0,
            d in 12.0f64..28.0,
            hole_r in 1.5f64..4.0,
            cut in any::<bool>(),
        ) {
            let scad = format!(
                "$fn = 20; projection(cut = {cut}) difference() {{ cube([{w:.2}, {d:.2}, 10], center = true); cylinder(h = 14, r = {hole_r:.2}, center = true); }}"
            );
            let out = compile_scad_full(&scad, &CompileOptions::default()).unwrap();
            let m2d = analyze_geometry_2d(&out.geometry_2d);
            prop_assert!(m2d.all_points_finite);
            prop_assert!(m2d.orientation_valid);
            prop_assert_eq!(m2d.outer_contours, 1);
            prop_assert_eq!(m2d.hole_contours, 1);

            let dxf = export_dxf(&out.geometry_2d);
            prop_assert!(dxf.contains("AC1009") && dxf.contains("LWPOLYLINE"));
            let rt_dxf = import_dxf(dxf.as_bytes(), None, 20.0, 12.0, 2.0).unwrap();
            prop_assert!((rt_dxf.total_area() - m2d.area_mm2).abs() < 0.1);

            let svg = export_svg(&out.geometry_2d);
            let rt_svg = parse_openscad_svg_2d(svg.as_bytes()).unwrap();
            prop_assert!((rt_svg.total_area() - m2d.area_mm2).abs() < 0.1);
        }

        #[test]
        fn prop_import_stl_binary_and_dxf_origin_scale_invariants(
            w in 10.0f64..26.0,
            d in 10.0f64..24.0,
            h in 4.0f64..14.0,
            ox in -5.0f64..5.0,
            oy in -5.0f64..5.0,
            sc in 0.5f64..2.0,
        ) {
            // Binary STL with "solid " prefix round-trips cleanly into CSG.
            let mut stl_bytes = export_stl_binary(&make_box(w, d, h, false));
            let prefix = b"solid bin_fuzz";
            stl_bytes[..prefix.len()].copy_from_slice(prefix);

            // DXF R12 rectangle shifted by (ox, oy) and scaled by sc.
            let dxf_str = format!(
                "  0\nSECTION\n  2\nENTITIES\n  0\nLWPOLYLINE\n  8\n0\n 90\n4\n 70\n1\n 10\n0\n 20\n0\n 10\n{w:.8}\n 20\n0\n 10\n{w:.8}\n 20\n{d:.8}\n 10\n0\n 20\n{d:.8}\n  0\nENDSEC\n  0\nEOF\n"
            );
            let mut vfiles = BTreeMap::new();
            vfiles.insert("b.stl".to_string(), stl_bytes);
            vfiles.insert("r.dxf".to_string(), dxf_str.into_bytes());
            let opts = CompileOptions {
                virtual_files: vfiles,
                ..CompileOptions::default()
            };

            let stl_out = compile_scad_full("import(\"b.stl\");", &opts).unwrap();
            let sm = analyze_mesh(&stl_out.mesh);
            prop_assert!(sm.is_watertight);
            prop_assert!((sm.volume - w * d * h).abs() < 0.1);

            let dxf_scad = format!(
                "linear_extrude(height = {h:.8}) import(\"r.dxf\", origin = [{ox:.8}, {oy:.8}], scale = {sc:.8});"
            );
            let dxf_out = compile_scad_full(&dxf_scad, &opts).unwrap();
            let dm = analyze_mesh(&dxf_out.mesh);
            prop_assert!(dm.is_watertight);
            prop_assert!((dm.volume - (w * sc) * (d * sc) * h).abs() < 0.05);
            prop_assert!((dm.bbox_min[0] - (-ox * sc)).abs() < 1e-3);
            prop_assert!((dm.bbox_min[1] - (-oy * sc)).abs() < 1e-3);
        }

        #[test]
        fn prop_parse_openscad_svg_2d_never_panics(raw in ".{0,256}") {
            let _ = parse_openscad_svg_2d(raw.as_bytes());
        }
    }

    #[test]
    fn test_124_qem_simplify_sphere_cylinder_torus_extrude_watertight_and_volume() {
        // 1. High-$fn sphere (genus 0, chi = 2) reduced by 60%
        let sphere = compile_scad("sphere(r = 15, $fn = 48);").unwrap();
        let s_orig = analyze_mesh(&sphere);
        let s_res = simplify_mesh(
            &sphere,
            &SimplifyOptions {
                target_ratio: 0.4,
                ..SimplifyOptions::default()
            },
        )
        .unwrap();
        let s_simp = analyze_mesh(&s_res.mesh);
        assert!(s_simp.is_watertight, "simplified sphere must be watertight");
        assert!(s_simp.is_manifold, "simplified sphere must be 2-manifold");
        assert_eq!(s_simp.boundary_edges, 0);
        assert_eq!(s_simp.non_manifold_edges, 0);
        assert_eq!(s_simp.euler_characteristic, s_orig.euler_characteristic);
        assert!(
            s_res.report.reduction_pct >= 55.0,
            "expected >=55% reduction on sphere, got {:.1}%",
            s_res.report.reduction_pct
        );
        assert!(
            s_res.report.volume_error_pct < 1.5,
            "sphere volume error {:.3}% exceeds 1.5%",
            s_res.report.volume_error_pct
        );

        // 2. High-$fn cylinder (genus 0, chi = 2) reduced by 55%
        let cyl = compile_scad("cylinder(h = 25, r = 10, $fn = 96);").unwrap();
        let c_orig = analyze_mesh(&cyl);
        let c_res = simplify_mesh(
            &cyl,
            &SimplifyOptions {
                target_ratio: 0.45,
                ..SimplifyOptions::default()
            },
        )
        .unwrap();
        let c_simp = analyze_mesh(&c_res.mesh);
        assert!(c_simp.is_watertight);
        assert!(c_simp.is_manifold);
        assert_eq!(c_simp.boundary_edges, 0);
        assert_eq!(c_simp.euler_characteristic, c_orig.euler_characteristic);
        assert!(
            c_res.report.reduction_pct >= 50.0,
            "expected >=50% reduction on cylinder, got {:.1}%",
            c_res.report.reduction_pct
        );
        assert!(
            c_res.report.volume_error_pct < 1.5,
            "cylinder volume error {:.3}% exceeds 1.5%",
            c_res.report.volume_error_pct
        );

        // 3. High-$fn torus (genus 1, chi = 0) reduced by 70%
        let torus =
            compile_scad("rotate_extrude($fn = 48) translate([18, 0, 0]) circle(r = 5, $fn = 32);")
                .unwrap();
        let t_orig = analyze_mesh(&torus);
        assert_eq!(t_orig.euler_characteristic, 0);
        assert_eq!(t_orig.genus, Some(1));
        let t_res = simplify_mesh(
            &torus,
            &SimplifyOptions {
                target_ratio: 0.30,
                ..SimplifyOptions::default()
            },
        )
        .unwrap();
        let t_simp = analyze_mesh(&t_res.mesh);
        assert!(t_simp.is_watertight);
        assert!(t_simp.is_manifold);
        assert_eq!(t_simp.boundary_edges, 0);
        assert_eq!(t_simp.non_manifold_edges, 0);
        assert_eq!(t_simp.euler_characteristic, 0);
        assert_eq!(t_simp.genus, Some(1));
        assert!(
            t_res.report.reduction_pct >= 65.0,
            "expected >=65% reduction on torus, got {:.1}%",
            t_res.report.reduction_pct
        );
        assert!(
            t_res.report.volume_error_pct < 1.5,
            "torus volume error {:.3}% exceeds 1.5%",
            t_res.report.volume_error_pct
        );

        // 4. Twisted extruded star (genus 0, chi = 2) reduced by 50%
        let extr = compile_scad(
            "linear_extrude(height = 30, twist = 120, slices = 36) circle(r = 10, $fn = 36);",
        )
        .unwrap();
        let e_orig = analyze_mesh(&extr);
        let e_res = simplify_mesh(
            &extr,
            &SimplifyOptions {
                target_ratio: 0.50,
                ..SimplifyOptions::default()
            },
        )
        .unwrap();
        let e_simp = analyze_mesh(&e_res.mesh);
        assert!(e_simp.is_watertight);
        assert!(e_simp.is_manifold);
        assert_eq!(e_simp.euler_characteristic, e_orig.euler_characteristic);
        assert!(
            e_res.report.reduction_pct >= 45.0,
            "expected >=45% reduction on extrude, got {:.1}%",
            e_res.report.reduction_pct
        );
        assert!(
            e_res.report.volume_error_pct < 1.5,
            "extrude volume error {:.3}% exceeds 1.5%",
            e_res.report.volume_error_pct
        );

        // 5. Strict determinism: two runs produce byte-identical STL output
        let t_res_2 = simplify_mesh(
            &torus,
            &SimplifyOptions {
                target_ratio: 0.30,
                ..SimplifyOptions::default()
            },
        )
        .unwrap();
        assert_eq!(
            export_stl_binary(&t_res.mesh),
            export_stl_binary(&t_res_2.mesh)
        );
    }

    #[test]
    fn test_125_qem_simplify_preserves_colors_multi_genus_and_rejects_bad_opts() {
        // Multi-hole CSG part (genus >= 2) with explicit RGBA color preserved across simplification
        let part = compile_scad(
            "color(\"steelblue\") difference() { cylinder(r = 20, h = 8, $fn = 48); for (a = [0:120:240]) rotate([0, 0, a]) translate([10, 0, -1]) cylinder(r = 3.5, h = 10, $fn = 28); }",
        )
        .unwrap();
        let orig = analyze_mesh(&part);
        assert!(orig.is_watertight);
        assert!(orig.is_manifold);
        assert_eq!(orig.genus, Some(3));
        assert!(part.has_colors());

        let res = simplify_mesh(
            &part,
            &SimplifyOptions {
                target_ratio: 0.5,
                ..SimplifyOptions::default()
            },
        )
        .unwrap();
        let simp = analyze_mesh(&res.mesh);
        assert!(simp.is_watertight);
        assert!(simp.is_manifold);
        assert_eq!(simp.euler_characteristic, orig.euler_characteristic);
        assert_eq!(simp.genus, Some(3));
        assert!(res.mesh.has_colors());
        assert!(res.report.volume_error_pct < 1.5);

        // Open boundary mesh with preserve_boundary=true never alters boundary edges
        let open_quad = TriangleMesh {
            vertices: vec![
                Vec3(0.0, 0.0, 0.0),
                Vec3(10.0, 0.0, 0.0),
                Vec3(10.0, 10.0, 0.0),
                Vec3(0.0, 10.0, 0.0),
                Vec3(5.0, 5.0, 0.5),
            ],
            triangles: vec![[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]],
            triangle_colors: Vec::new(),
        };
        let open_res = simplify_mesh(&open_quad, &SimplifyOptions::default()).unwrap();
        assert_eq!(open_res.mesh.triangles.len(), 4);

        // Empty mesh & invalid options
        let empty_res = simplify_mesh(&TriangleMesh::empty(), &SimplifyOptions::default()).unwrap();
        assert!(empty_res.mesh.is_empty());
        assert!(simplify_mesh(
            &part,
            &SimplifyOptions {
                target_ratio: 0.0,
                ..SimplifyOptions::default()
            }
        )
        .is_err());
        assert!(simplify_mesh(
            &part,
            &SimplifyOptions {
                target_ratio: 1.5,
                ..SimplifyOptions::default()
            }
        )
        .is_err());
        assert!(simplify_mesh(
            &part,
            &SimplifyOptions {
                min_normal_dot: 2.0,
                ..SimplifyOptions::default()
            }
        )
        .is_err());
    }

    #[test]
    fn test_126_advanced_language_idioms_and_surface_png() {
        // 1. Parenthesized list comprehension generators & nested let/if/each
        let lc = eval_scad_expr("", "[for (i=[0:4]) (let(x=i*2) if (x>2) each [x, x+1])]").unwrap();
        assert_eq!(
            lc,
            Value::Vector(
                [4, 5, 6, 7, 8, 9]
                    .into_iter()
                    .map(|n| Value::Number(f64::from(n)))
                    .collect()
            )
        );
        let lc_head = eval_scad_expr("", "[(for (i=[0:2]) i*10), 99]").unwrap();
        assert_eq!(
            lc_head,
            Value::Vector(
                [0, 10, 20, 99]
                    .into_iter()
                    .map(|n| Value::Number(f64::from(n)))
                    .collect()
            )
        );

        // 2. Self-recursive and mutually-recursive closures escaping let(...)
        let esc = eval_scad_expr(
            r#"
            fact_fn = let(f = function(n) n <= 1 ? 1 : n * f(n - 1)) f;
            even_fn = let(
                e = function(n) n == 0 ? true : o(n - 1),
                o = function(n) n == 0 ? false : e(n - 1)
            ) e;
            "#,
            "[fact_fn(6), even_fn(8), even_fn(7)]",
        )
        .unwrap();
        assert_eq!(
            esc,
            Value::Vector(vec![
                Value::Number(720.0),
                Value::Bool(true),
                Value::Bool(false),
            ])
        );

        // 3. Exact cross() length validation & search() column validation
        assert_eq!(
            eval_scad_expr("", "cross([1, 2], [3, 4])").unwrap(),
            Value::Number(-2.0)
        );
        assert_eq!(
            eval_scad_expr("", "cross([1, 2], [1, 2, 3])").unwrap(),
            Value::Undef
        );
        assert_eq!(
            eval_scad_expr("", "cross([1, 2, 3, 4], [1, 2, 3, 4])").unwrap(),
            Value::Undef
        );
        assert_eq!(
            eval_scad_expr("", "search(\"b\", [\"abc\", \"def\"], 0, 1)").unwrap(),
            Value::Vector(Vec::new())
        );

        // 4. $children block flattening, `*` disable exclusion, and `$` dynamic var scoping
        let child_out = compile_scad_full(
            r#"
            $r = 1;
            module Counter() { echo("cnt", $children, $r); children(); }
            Counter() { $r = 3; { cube(1); cube(2); } *sphere(9); }
            "#,
            &CompileOptions::default(),
        )
        .unwrap();
        assert_eq!(child_out.echoes, vec!["ECHO: \"cnt\", 2, 3".to_string()]);
        assert!(analyze_mesh(&child_out.mesh).is_watertight);

        // 5. Pure-Rust PNG heightmap surface() (both normal & invert=true)
        let rgb = vec![
            0u8, 0, 0, 128, 128, 128, 255, 255, 255, // top row (y=1)
            255, 0, 0, 0, 255, 0, 0, 0, 255, // bottom row (y=0)
        ];
        let png = encode_png_rgb(3, 2, &rgb).unwrap();
        let m_norm = make_surface_from_png(&png, false, false).unwrap();
        let mn = analyze_mesh(&m_norm);
        assert!(mn.is_watertight && mn.is_manifold);
        assert_close(mn.bbox_min[2], -1.0, 1e-6);
        assert_close(mn.bbox_max[2], 100.0, 1e-4);

        let m_inv = make_surface_from_png(&png, true, true).unwrap();
        let mi = analyze_mesh(&m_inv);
        assert!(mi.is_watertight && mi.is_manifold);
        assert_close(mi.bbox_max[2], 100.0 / 255.0, 1e-4);
        assert_close(mi.bbox_min[2], -100.607843, 1e-3);
    }

    proptest! {
        #[test]
        fn prop_qem_simplify_preserves_watertight_manifold_euler_and_volume(
            r in 6.0f64..20.0,
            h in 8.0f64..28.0,
            fn_val in 16u32..32,
            ratio in 0.35f64..0.75,
        ) {
            let cyl = make_cylinder(r, h, fn_val as usize);
            let orig = analyze_mesh(&cyl);
            let res = simplify_mesh(
                &cyl,
                &SimplifyOptions {
                    target_ratio: ratio,
                    ..SimplifyOptions::default()
                },
            )
            .unwrap();
            let simp = analyze_mesh(&res.mesh);
            prop_assert!(simp.all_vertices_finite);
            prop_assert!(simp.is_watertight);
            prop_assert!(simp.is_manifold);
            prop_assert_eq!(simp.boundary_edges, 0);
            prop_assert_eq!(simp.non_manifold_edges, 0);
            prop_assert_eq!(simp.euler_characteristic, orig.euler_characteristic);
            prop_assert!(simp.triangle_count <= orig.triangle_count);
            prop_assert!(
                res.report.volume_error_pct < 1.5,
                "volume error {:.3}% >= 1.5%",
                res.report.volume_error_pct
            );
        }

        #[test]
        fn prop_qem_simplify_never_panics_on_adversarial_meshes(
            coords in proptest::collection::vec(-100.0f64..100.0, 12..36),
            ratio in 0.1f64..1.0,
        ) {
            let mut vertices = Vec::new();
            for &[x, y, z] in coords.as_chunks::<3>().0 {
                vertices.push(Vec3(x, y, z));
            }
            let n = vertices.len();
            let mut triangles = Vec::new();
            for i in 0..n.saturating_sub(2) {
                triangles.push([i, i + 1, i + 2]);
            }
            let mesh = TriangleMesh {
                vertices,
                triangles,
                triangle_colors: Vec::new(),
            };
            let res = simplify_mesh(
                &mesh,
                &SimplifyOptions {
                    target_ratio: ratio,
                    ..SimplifyOptions::default()
                },
            );
            prop_assert!(res.is_ok());
            if let Ok(sr) = res {
                prop_assert!(analyze_mesh(&sr.mesh).all_vertices_finite);
            }
        }
    }

    #[test]
    fn test_127_threemf_multi_material_assembly_export_and_roundtrip() {
        // 1. 3-material PCB enclosure + elastomeric gasket + translucent light-pipe
        let scad = r##"
            $fn = 24;
            color("#264653") difference() {
                cube([50, 34, 12]);
                translate([3, 3, 2]) cube([44, 28, 11]);
                translate([10, 10, -1]) cylinder(r = 2.5, h = 4);
            }
            color("#E76F51") translate([3, 3, 12]) difference() {
                cube([44, 28, 2]);
                translate([2, 2, -1]) cube([40, 24, 4]);
            }
            color("#90E0EF", 0.7) translate([10, 10, 0]) cylinder(r = 2.5, h = 14);
        "##;
        let compiled = compile_scad_full(scad, &CompileOptions::default()).unwrap();
        assert_eq!(compiled.color_groups.len(), 3);
        let asm = compiled.to_3mf_assembly(Some("pcb_kit"));
        assert_eq!(asm.materials.len(), 3);
        assert_eq!(asm.objects.len(), 3);
        assert!(asm.all_watertight());
        assert_eq!(asm.materials[0].display_color, "#264653FF");
        assert_eq!(asm.materials[1].display_color, "#E76F51FF");
        assert_eq!(asm.materials[2].display_color, "#90E0EFB3");

        let bytes_a = export_3mf_assembly(&asm);
        let bytes_b = asm.to_3mf_bytes();
        assert_eq!(bytes_a, bytes_b, "3MF export must be byte-deterministic");

        let entries = inspect_3mf_zip(&bytes_a).unwrap();
        assert!(entries.contains_key("[Content_Types].xml"));
        assert!(entries.contains_key("_rels/.rels"));
        let xml = entries.get("3D/3dmodel.model").unwrap();
        assert!(xml.contains("<basematerials id=\"1\">"));
        assert!(xml.contains("displaycolor=\"#264653FF\""));
        assert!(xml.contains("displaycolor=\"#E76F51FF\""));
        assert!(xml.contains("displaycolor=\"#90E0EFB3\""));
        assert_eq!(xml.matches("<object ").count(), 3);
        assert_eq!(xml.matches("<item ").count(), 3);

        // Full multi-object round-trip parsing
        let rt_asm = import_3mf_assembly(&bytes_a).unwrap();
        assert_eq!(rt_asm.materials.len(), 3);
        assert_eq!(rt_asm.objects.len(), 3);
        assert!(rt_asm.all_watertight());
        assert_eq!(rt_asm.total_triangles, asm.total_triangles);
        for (orig, rt) in asm.objects.iter().zip(rt_asm.objects.iter()) {
            assert_eq!(orig.triangle_count, rt.triangle_count);
            assert_eq!(orig.color_hex, rt.color_hex);
            assert_eq!(orig.material_index, rt.material_index);
            assert_close(orig.volume_mm3, rt.volume_mm3, 1e-2);
            assert_eq!(orig.euler_characteristic, rt.euler_characteristic);
        }

        // Unified mesh parity + flat import_3mf parity
        let unified_m = analyze_mesh(&compiled.mesh);
        assert_close(rt_asm.total_volume_mm3, unified_m.volume, 1e-1);
        let rt_flat = import_3mf(&bytes_a).unwrap();
        assert_close(analyze_mesh(&rt_flat).volume, unified_m.volume, 1e-1);

        // 2. Touching inlaid 2-color keycap: BOTH objects individually watertight + exact volume sum
        let keycap = r##"
            color("#2B2D42") difference() {
                cube([18, 18, 8]);
                translate([5, 5, 6]) cube([8, 8, 3]);
            }
            color("#EDF2F4") translate([5, 5, 6]) cube([8, 8, 2]);
        "##;
        let kc = compile_scad_full(keycap, &CompileOptions::default()).unwrap();
        let kc_asm = kc.to_3mf_assembly(Some("keycap"));
        assert_eq!(kc_asm.objects.len(), 2);
        assert!(kc_asm.all_watertight());
        let kc_rt = import_3mf_assembly(&export_3mf_assembly(&kc_asm)).unwrap();
        assert_eq!(kc_rt.objects.len(), 2);
        assert!(kc_rt.all_watertight());
        // Total volume = 18*18*8 = 2592 exactly (inlay fills the 8*8*2 = 128 pocket)
        assert_close(kc_rt.objects[0].volume_mm3, 2464.0, 1e-2);
        assert_close(kc_rt.objects[1].volume_mm3, 128.0, 1e-2);
        assert_close(kc_rt.total_volume_mm3, 2592.0, 1e-2);
        assert_close(analyze_mesh(&kc.mesh).volume, 2592.0, 1e-2);

        // 3. Flat mesh export_3mf_multi + security guards on import_3mf_assembly
        let flat_multi = export_3mf_multi(&kc.mesh);
        let flat_rt = import_3mf_assembly(&flat_multi).unwrap();
        assert_eq!(flat_rt.objects.len(), 2);
        assert_eq!(flat_rt.materials.len(), 2);
        assert!(import_3mf_assembly(&[]).is_err());
        let mut tampered = bytes_a.clone();
        if let Some(last_data) = tampered.get_mut(80) {
            *last_data ^= 0xFF;
        }
        assert!(import_3mf_assembly(&tampered).is_err());
    }

    #[test]
    fn test_128_csg_opt_transform_folding_empty_and_disjoint_aabb_pruning() {
        // 1. Transform folding across nested translate/rotate/scale/mirror/color + identity cancel
        let chain_scad = r#"
            translate([10, 0, 0])
                translate([-10, 0, 0])
                    translate([5, 3, 2])
                        rotate([0, 0, 90])
                            color("steelblue")
                                scale([2, 1, 0.5])
                                    mirror([1, 0, 0])
                                        mirror([1, 0, 0])
                                            cube([4, 6, 8]);
        "#;
        let raw_chain = compile_scad_raw_csg(chain_scad, &CompileOptions::default()).unwrap();
        let (opt_chain, stats_chain) = optimize_csg_tree(&raw_chain);
        assert!(
            stats_chain.transforms_folded >= 5,
            "expected >=5 folded transforms, got {}",
            stats_chain.transforms_folded
        );
        let u_chain = analyze_mesh(&eval_csg_tree_unoptimized(&raw_chain));
        let o_chain = analyze_mesh(&eval_csg_tree(&opt_chain));
        assert_close(o_chain.volume, u_chain.volume, 1e-6);
        assert!(o_chain.is_watertight);
        assert_eq!(o_chain.euler_characteristic, u_chain.euler_characteristic);

        // 2. Disjoint AABB subtractor pruning (100 cutouts: 91 off-plate, 9 intersecting)
        let plate_scad = r#"
            $fn = 20;
            difference() {
                cube([60, 60, 6]);
                for (ix = [0 : 9], iy = [0 : 9])
                    translate([ix * 20 + 10, iy * 20 + 10, -1])
                        cylinder(r = 3, h = 8);
            }
        "#;
        let raw_plate = compile_scad_raw_csg(plate_scad, &CompileOptions::default()).unwrap();
        let (opt_plate, stats_plate) = optimize_csg_tree(&raw_plate);
        assert_eq!(stats_plate.difference_subtractors_pruned, 91);
        let u_plate = analyze_mesh(&eval_csg_tree_unoptimized(&raw_plate));
        let o_plate = analyze_mesh(&eval_csg_tree(&opt_plate));
        assert_close(o_plate.volume, u_plate.volume, 1e-5);
        assert!(o_plate.is_watertight);
        assert_eq!(o_plate.euler_characteristic, u_plate.euler_characteristic);

        // 3. Disjoint intersection short-circuits immediately (2-way, 3-way triple-empty, union branch)
        let inter_scad = r#"
            union() {
                cube([10, 10, 10]);
                // 2-way disjoint intersection with heavy $fn=128 spheres (pruned before tessellation!)
                intersection() {
                    sphere(r = 5, $fn = 128);
                    translate([40, 0, 0]) sphere(r = 5, $fn = 128);
                }
                // 3-way pairwise-overlapping but empty triple intersection
                intersection() {
                    cube([10, 10, 10]);
                    translate([5, 0, 0]) cube([10, 10, 10]);
                    translate([12, 0, 0]) cube([10, 10, 10]);
                }
                // Union inside intersection whose overall AABB overlaps, but every limb misses
                intersection() {
                    cube([10, 10, 10]);
                    union() {
                        translate([50, 0, 0]) sphere(r = 4, $fn = 64);
                        translate([0, 50, 0]) sphere(r = 4, $fn = 64);
                    }
                }
                // Zero-scale degenerate subtree eliminated
                scale([0, 1, 1]) sphere(r = 20, $fn = 64);
            }
        "#;
        let raw_inter = compile_scad_raw_csg(inter_scad, &CompileOptions::default()).unwrap();
        let (opt_inter, stats_inter) = optimize_csg_tree(&raw_inter);
        assert!(
            stats_inter.intersections_short_circuited >= 3,
            "expected >=3 short-circuited intersections, got {}",
            stats_inter.intersections_short_circuited
        );
        assert!(stats_inter.empty_subtrees_eliminated >= 4);
        assert!(stats_inter.intersection_union_branches_pruned >= 2);
        let o_inter = analyze_mesh(&eval_csg_tree(&opt_inter));
        assert_close(o_inter.volume, 1000.0, 1e-6);
        assert!(o_inter.is_watertight);
        assert_eq!(o_inter.euler_characteristic, 2);

        // 4. L-shaped union base prunes subtractor in empty inner quadrant
        let l_scad = r#"
            difference() {
                union() {
                    cube([40, 10, 6]);
                    cube([10, 40, 6]);
                }
                translate([25, 25, -1]) cylinder(r = 4, h = 8, $fn = 32);
            }
        "#;
        let raw_l = compile_scad_raw_csg(l_scad, &CompileOptions::default()).unwrap();
        let (opt_l, stats_l) = optimize_csg_tree(&raw_l);
        assert_eq!(stats_l.difference_subtractors_pruned, 1);
        let u_l = analyze_mesh(&eval_csg_tree_unoptimized(&raw_l));
        let o_l = analyze_mesh(&eval_csg_tree(&opt_l));
        assert_close(o_l.volume, u_l.volume, 1e-5);
        assert_close(o_l.volume, 4200.0, 1e-4);
    }

    proptest! {
        #[test]
        fn prop_csg_opt_zero_volume_diff_and_exact_bbox(
            w in 12.0f64..30.0,
            d in 12.0f64..30.0,
            h in 4.0f64..12.0,
            dx in -20.0f64..20.0,
            dy in -20.0f64..20.0,
            rot_deg in 0.0f64..360.0,
            off_count in 2usize..8,
        ) {
            let mut sub_lines = String::new();
            // One real centered hole + `off_count` strictly disjoint off-plate cutters
            sub_lines.push_str("translate([0, 0, -1]) cylinder(r = 2.0, h = 20, $fn = 12);\n");
            for k in 0..off_count {
                let ox = w + 15.0 + (k as f64) * 12.0;
                sub_lines.push_str(&format!(
                    "translate([{ox:.3}, 0, -1]) rotate([0, 0, {rot_deg:.2}]) cube([4, 4, 20]);\n"
                ));
            }
            let scad = format!(
                "translate([{dx:.3}, {dy:.3}, 0]) rotate([0, 0, {rot_deg:.2}]) \
                 translate([0, 0, 0]) difference() {{ \
                     cube([{w:.3}, {d:.3}, {h:.3}], center = true); \
                     {sub_lines} \
                 }} \
                 intersection() {{ \
                     cube([5, 5, 5]); \
                     translate([50, 50, 0]) cube([5, 5, 5]); \
                 }}"
            );
            let raw = compile_scad_raw_csg(&scad, &CompileOptions::default()).unwrap();
            let (opt, stats) = optimize_csg_tree(&raw);
            let unopt_m = analyze_mesh(&eval_csg_tree_unoptimized(&raw));
            let opt_m = analyze_mesh(&eval_csg_tree(&opt));
            prop_assert!(stats.difference_subtractors_pruned >= off_count);
            prop_assert!(stats.intersections_short_circuited >= 1);
            prop_assert!(stats.transforms_folded >= 1);
            prop_assert!((opt_m.volume - unopt_m.volume).abs() <= 1e-3);
            prop_assert_eq!(opt_m.is_watertight, unopt_m.is_watertight);
            prop_assert_eq!(opt_m.euler_characteristic, unopt_m.euler_characteristic);
            for k in 0..3 {
                prop_assert!((opt_m.bbox_min[k] - unopt_m.bbox_min[k]).abs() <= 1e-3);
                prop_assert!((opt_m.bbox_max[k] - unopt_m.bbox_max[k]).abs() <= 1e-3);
            }
        }

        #[test]
        fn prop_threemf_multi_roundtrip_preserves_objects_colors_and_volumes(
            w1 in 4.0f64..15.0,
            w2 in 4.0f64..15.0,
            w3 in 4.0f64..15.0,
            r1 in 0u8..=255,
            g1 in 0u8..=255,
            b1 in 0u8..=255,
            a3 in 64u8..=255,
        ) {
            // Ensure 3 distinct RGBA colors deterministically
            let c1 = [r1, g1, b1, 255];
            let c2 = [r1.wrapping_add(85), g1.wrapping_add(40), b1, 255];
            let c3 = [r1.wrapping_add(170), g1, b1.wrapping_add(90), a3];
            let m1 = make_box(w1, 8.0, 6.0, false);
            let m2 = translate_mesh(make_box(w2, 8.0, 6.0, false), w1 + 5.0, 0.0, 0.0);
            let m3 = translate_mesh(make_box(w3, 8.0, 6.0, false), w1 + w2 + 10.0, 0.0, 0.0);
            let groups = vec![(Some(c1), m1), (Some(c2), m2), (Some(c3), m3)];
            let asm = build_3mf_assembly_from_groups(&groups, Some("prop_kit"));
            let bytes = export_3mf_assembly(&asm);
            let rt = import_3mf_assembly(&bytes).unwrap();
            prop_assert_eq!(rt.objects.len(), 3);
            prop_assert_eq!(rt.materials.len(), 3);
            prop_assert!(rt.all_watertight());
            prop_assert_eq!(rt.total_triangles, 36);
            for (orig, rec) in asm.objects.iter().zip(rt.objects.iter()) {
                prop_assert_eq!(orig.triangle_count, rec.triangle_count);
                prop_assert_eq!(&orig.color_hex, &rec.color_hex);
                prop_assert!((orig.volume_mm3 - rec.volume_mm3).abs() <= 1e-2);
            }
            let expected_vol = (w1 + w2 + w3) * 48.0;
            prop_assert!((rt.total_volume_mm3 - expected_vol).abs() <= 2e-2);
        }

        #[test]
        fn prop_import_3mf_assembly_never_panics_on_arbitrary_bytes(
            bytes in proptest::collection::vec(any::<u8>(), 0..512),
        ) {
            let _ = import_3mf_assembly(&bytes);
        }
    }
}
