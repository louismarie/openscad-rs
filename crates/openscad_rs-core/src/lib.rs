#![forbid(unsafe_code)]

pub mod ast;
pub mod csg;
pub mod error;
pub mod eval;
pub mod export;
pub mod extrude;
pub mod lexer;
pub mod math;
pub mod mesh;
pub mod parser;
pub mod primitives;

pub use csg::{
    csg_difference, csg_difference_many, csg_intersection, csg_intersection_many, csg_union,
    csg_union_many,
};
pub use error::{ScadError, ScadResult};
pub use eval::{compile_scad, compile_scad_with_defines, eval_scad_expr, Value};
pub use export::{export_obj, export_stl_ascii, export_stl_binary, import_stl};
pub use extrude::{linear_extrude, triangulate_polygon_2d};
pub use math::{Aabb, Mat4, Vec2, Vec3};
pub use mesh::{
    analyze_mesh, compact_mesh, fix_t_junctions, merge_many_meshes, merge_meshes, weld_mesh,
    MeshMetrics, TriangleMesh,
};
pub use primitives::{
    fragments_for_radius, make_box, make_circle, make_cylinder, make_cylinder_full, make_polygon,
    make_polyhedron, make_sphere, make_square, Geometry2D, Polygon2D,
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
        // Frustum volume = h/3 * A * (1 + s + s^2) = 12/3 * 100 * (1 + 0.5 + 0.25) = 700
        assert_close(m.volume, 700.0, 5.0);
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
    }
}
