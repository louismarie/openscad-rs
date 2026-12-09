use crate::ast::{Arg, BinOp, Expr, Modifier, Param, Stmt, UnaryOp};
use crate::csg::{csg_difference_many, csg_intersection_many, csg_union_many};
use crate::error::{ScadError, ScadResult};
use crate::extrude::linear_extrude;
use crate::math::{deg_to_rad, rad_to_deg, Mat4, Vec2, Vec3};
use crate::mesh::TriangleMesh;
use crate::parser::{parse_expression, parse_program};
use crate::primitives::{
    fragments_for_radius, make_box, make_circle, make_cylinder_full, make_polygon, make_polyhedron,
    make_sphere, make_square, Geometry2D,
};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

const MAX_CALL_DEPTH: usize = 96;
const MAX_LOOP_ITERS: usize = 50_000;
const MAX_STEPS: usize = 500_000;

/// Runtime value produced by OpenSCAD expression evaluation.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Number(f64),
    Bool(bool),
    String(String),
    Vector(Vec<Value>),
    Range { start: f64, step: f64, end: f64 },
    Undef,
}

impl Value {
    pub fn is_truthy(&self) -> bool {
        match self {
            Self::Bool(b) => *b,
            Self::Number(n) => *n != 0.0 && !n.is_nan(),
            Self::String(s) => !s.is_empty(),
            Self::Vector(v) => !v.is_empty(),
            Self::Range { .. } => true,
            Self::Undef => false,
        }
    }

    pub fn as_num(&self) -> Option<f64> {
        match self {
            Self::Number(n) if n.is_finite() => Some(*n),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub fn as_vec(&self) -> Option<&[Value]> {
        match self {
            Self::Vector(v) => Some(v.as_slice()),
            _ => None,
        }
    }

    pub fn to_display_string(&self) -> String {
        match self {
            Self::Number(n) => format!("{n}"),
            Self::Bool(b) => format!("{b}"),
            Self::String(s) => s.clone(),
            Self::Undef => "undef".to_string(),
            Self::Range { start, step, end } => format!("[{start} : {step} : {end}]"),
            Self::Vector(v) => {
                let parts: Vec<String> = v.iter().map(Self::to_display_string).collect();
                format!("[{}]", parts.join(", "))
            }
        }
    }
}

#[derive(Debug, Clone)]
struct UserFunction {
    params: Vec<Param>,
    body: Expr,
}

#[derive(Debug, Clone)]
struct UserModule {
    params: Vec<Param>,
    body: Stmt,
}

#[derive(Debug, Clone)]
struct ScopeFrame {
    vars: BTreeMap<String, Value>,
    funcs: BTreeMap<String, UserFunction>,
    modules: BTreeMap<String, UserModule>,
}

impl ScopeFrame {
    fn new() -> Self {
        Self {
            vars: BTreeMap::new(),
            funcs: BTreeMap::new(),
            modules: BTreeMap::new(),
        }
    }
}

#[derive(Debug, Clone)]
enum GeomNode {
    Solid(TriangleMesh),
    Shape2D(Geometry2D),
}

impl GeomNode {
    fn transform(&mut self, mat: &Mat4) {
        match self {
            Self::Solid(m) => m.transform(mat),
            Self::Shape2D(g) => g.transform(mat),
        }
    }
}

#[derive(Debug, Clone)]
struct ChildrenContext {
    stmts: Vec<Stmt>,
    /// Snapshot of caller scope frames so `children()` sees caller variables.
    caller_scopes: Vec<ScopeFrame>,
}

struct Evaluator {
    scopes: Vec<ScopeFrame>,
    children_stack: Vec<ChildrenContext>,
    root_overrides: BTreeSet<String>,
    call_depth: usize,
    steps: usize,
}

impl Evaluator {
    fn new(defines: &BTreeMap<String, String>) -> ScadResult<Self> {
        let mut root = ScopeFrame::new();
        root.vars.insert("PI".to_string(), Value::Number(PI));
        root.vars.insert("$fn".to_string(), Value::Number(0.0));
        root.vars.insert("$fa".to_string(), Value::Number(12.0));
        root.vars.insert("$fs".to_string(), Value::Number(2.0));
        root.vars.insert("$t".to_string(), Value::Number(0.0));
        root.vars
            .insert("$children".to_string(), Value::Number(0.0));

        let mut eval = Self {
            scopes: vec![root],
            children_stack: Vec::new(),
            root_overrides: BTreeSet::new(),
            call_depth: 0,
            steps: 0,
        };

        for (k, v_src) in defines {
            let expr = parse_expression(v_src)?;
            let val = eval.eval_expr(&expr)?;
            if let Some(frame) = eval.scopes.first_mut() {
                frame.vars.insert(k.clone(), val);
            }
            eval.root_overrides.insert(k.clone());
        }

        Ok(eval)
    }

    fn tick(&mut self) -> ScadResult<()> {
        self.steps += 1;
        if self.steps > MAX_STEPS {
            return Err(ScadError::LimitExceeded(
                "evaluation step limit exceeded".to_string(),
            ));
        }
        Ok(())
    }

    fn enter_call(&mut self) -> ScadResult<()> {
        self.call_depth += 1;
        if self.call_depth > MAX_CALL_DEPTH {
            return Err(ScadError::LimitExceeded(
                "maximum call recursion depth exceeded".to_string(),
            ));
        }
        Ok(())
    }

    fn leave_call(&mut self) {
        self.call_depth = self.call_depth.saturating_sub(1);
    }

    fn get_var(&self, name: &str) -> Value {
        for frame in self.scopes.iter().rev() {
            if let Some(val) = frame.vars.get(name) {
                return val.clone();
            }
        }
        Value::Undef
    }

    fn set_var(&mut self, name: String, value: Value, is_root_scope: bool) {
        if is_root_scope && self.root_overrides.contains(&name) {
            return;
        }
        if let Some(frame) = self.scopes.last_mut() {
            frame.vars.insert(name, value);
        }
    }

    fn get_func(&self, name: &str) -> Option<UserFunction> {
        for frame in self.scopes.iter().rev() {
            if let Some(f) = frame.funcs.get(name) {
                return Some(f.clone());
            }
        }
        None
    }

    fn get_module(&self, name: &str) -> Option<UserModule> {
        for frame in self.scopes.iter().rev() {
            if let Some(m) = frame.modules.get(name) {
                return Some(m.clone());
            }
        }
        None
    }

    fn special_fn_fa_fs(&self, named: &BTreeMap<String, Value>) -> (f64, f64, f64) {
        let fn_val = named
            .get("$fn")
            .and_then(Value::as_num)
            .or_else(|| self.get_var("$fn").as_num())
            .unwrap_or(0.0);
        let fa = named
            .get("$fa")
            .and_then(Value::as_num)
            .or_else(|| self.get_var("$fa").as_num())
            .unwrap_or(12.0);
        let fs = named
            .get("$fs")
            .and_then(Value::as_num)
            .or_else(|| self.get_var("$fs").as_num())
            .unwrap_or(2.0);
        (fn_val, fa, fs)
    }

    /// Evaluate a list of statements with OpenSCAD hoisting:
    /// 1) register function/module definitions, 2) evaluate variable assignments, 3) run geometry.
    fn eval_stmt_list(&mut self, stmts: &[Stmt], is_root: bool) -> ScadResult<Vec<GeomNode>> {
        // Pass 1: hoist functions and modules
        for stmt in stmts {
            match stmt {
                Stmt::FunctionDef { name, params, body } => {
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.funcs.insert(
                            name.clone(),
                            UserFunction {
                                params: params.clone(),
                                body: body.clone(),
                            },
                        );
                    }
                }
                Stmt::ModuleDef { name, params, body } => {
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.modules.insert(
                            name.clone(),
                            UserModule {
                                params: params.clone(),
                                body: (**body).clone(),
                            },
                        );
                    }
                }
                _ => {}
            }
        }

        // Pass 2: evaluate assignments in order
        for stmt in stmts {
            if let Stmt::Assign { name, value } = stmt {
                let val = self.eval_expr(value)?;
                self.set_var(name.clone(), val, is_root);
            }
        }

        // Pass 3: execute geometry / control-flow statements
        let mut nodes = Vec::new();
        for stmt in stmts {
            match stmt {
                Stmt::Assign { .. }
                | Stmt::FunctionDef { .. }
                | Stmt::ModuleDef { .. }
                | Stmt::Empty => {}
                other => {
                    nodes.extend(self.eval_stmt(other)?);
                }
            }
        }
        Ok(nodes)
    }

    fn eval_stmt(&mut self, stmt: &Stmt) -> ScadResult<Vec<GeomNode>> {
        self.tick()?;
        match stmt {
            Stmt::Empty
            | Stmt::Assign { .. }
            | Stmt::FunctionDef { .. }
            | Stmt::ModuleDef { .. } => Ok(Vec::new()),
            Stmt::Block(stmts) => {
                self.scopes.push(ScopeFrame::new());
                let res = self.eval_stmt_list(stmts, false);
                self.scopes.pop();
                res
            }
            Stmt::If {
                cond,
                then_branch,
                else_branch,
            } => {
                let c = self.eval_expr(cond)?;
                if c.is_truthy() {
                    self.eval_stmt(then_branch)
                } else if let Some(eb) = else_branch {
                    self.eval_stmt(eb)
                } else {
                    Ok(Vec::new())
                }
            }
            Stmt::Let { bindings, body } => {
                self.scopes.push(ScopeFrame::new());
                for (name, expr) in bindings {
                    let val = self.eval_expr(expr)?;
                    self.set_var(name.clone(), val, false);
                }
                let res = self.eval_stmt(body);
                self.scopes.pop();
                res
            }
            Stmt::For { bindings, body } => {
                let mut out = Vec::new();
                self.eval_for_bindings(bindings, 0, body, &mut out)?;
                Ok(out)
            }
            Stmt::ModuleCall {
                modifiers,
                name,
                args,
                children,
            } => {
                if modifiers.contains(&Modifier::Disable) {
                    return Ok(Vec::new());
                }
                self.eval_module_call(name, args, children)
            }
        }
    }

    fn eval_for_bindings(
        &mut self,
        bindings: &[(String, Expr)],
        idx: usize,
        body: &Stmt,
        out: &mut Vec<GeomNode>,
    ) -> ScadResult<()> {
        let Some((var_name, iter_expr)) = bindings.get(idx) else {
            out.extend(self.eval_stmt(body)?);
            return Ok(());
        };
        let iter_val = self.eval_expr(iter_expr)?;
        let items = expand_iterable(&iter_val)?;

        for item in items {
            self.tick()?;
            self.scopes.push(ScopeFrame::new());
            self.set_var(var_name.clone(), item, false);
            let res = self.eval_for_bindings(bindings, idx + 1, body, out);
            self.scopes.pop();
            res?;
        }
        Ok(())
    }

    fn eval_args(&mut self, args: &[Arg]) -> ScadResult<(Vec<Value>, BTreeMap<String, Value>)> {
        let mut positional = Vec::new();
        let mut named = BTreeMap::new();
        for arg in args {
            let val = self.eval_expr(&arg.value)?;
            match &arg.name {
                Some(k) => {
                    named.insert(k.clone(), val);
                }
                None => positional.push(val),
            }
        }
        Ok((positional, named))
    }

    /// Evaluate a module's children list as separate grouped child items (important for `difference` / `intersection`).
    fn eval_children_grouped(&mut self, children: &[Stmt]) -> ScadResult<Vec<GeomNode>> {
        self.scopes.push(ScopeFrame::new());
        // Hoist local defs & assignments inside `{ ... }` block
        for stmt in children {
            match stmt {
                Stmt::FunctionDef { name, params, body } => {
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.funcs.insert(
                            name.clone(),
                            UserFunction {
                                params: params.clone(),
                                body: body.clone(),
                            },
                        );
                    }
                }
                Stmt::ModuleDef { name, params, body } => {
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.modules.insert(
                            name.clone(),
                            UserModule {
                                params: params.clone(),
                                body: (**body).clone(),
                            },
                        );
                    }
                }
                _ => {}
            }
        }
        for stmt in children {
            if let Stmt::Assign { name, value } = stmt {
                let val = self.eval_expr(value)?;
                self.set_var(name.clone(), val, false);
            }
        }

        let mut grouped = Vec::new();
        for stmt in children {
            match stmt {
                Stmt::Assign { .. }
                | Stmt::FunctionDef { .. }
                | Stmt::ModuleDef { .. }
                | Stmt::Empty => {}
                other => {
                    let sub_nodes = self.eval_stmt(other)?;
                    if sub_nodes.is_empty() {
                        continue;
                    }
                    // Group each child statement (e.g., `for` loop inside `difference`) as one logical child.
                    let mut solids = Vec::new();
                    let mut shapes2d = Geometry2D::empty();
                    for node in sub_nodes {
                        match node {
                            GeomNode::Solid(m) => {
                                if !m.is_empty() {
                                    solids.push(m);
                                }
                            }
                            GeomNode::Shape2D(g) => shapes2d.extend(g),
                        }
                    }
                    if !solids.is_empty() {
                        grouped.push(GeomNode::Solid(csg_union_many(solids)));
                    }
                    if !shapes2d.is_empty() {
                        grouped.push(GeomNode::Shape2D(shapes2d));
                    }
                }
            }
        }

        self.scopes.pop();
        Ok(grouped)
    }

    fn eval_module_call(
        &mut self,
        name: &str,
        args: &[Arg],
        children: &[Stmt],
    ) -> ScadResult<Vec<GeomNode>> {
        self.enter_call()?;
        let res = self.eval_module_call_inner(name, args, children);
        self.leave_call();
        res
    }

    fn eval_module_call_inner(
        &mut self,
        name: &str,
        args: &[Arg],
        children: &[Stmt],
    ) -> ScadResult<Vec<GeomNode>> {
        let (pos, named) = self.eval_args(args)?;

        // Check user-defined modules first (OpenSCAD allows shadowing builtins).
        if let Some(user_mod) = self.get_module(name) {
            return self.call_user_module(&user_mod, &pos, &named, children);
        }

        match name {
            "echo" | "assert" => Ok(Vec::new()),

            "children" => self.eval_children_builtin(&pos),

            "cube" => {
                let size_val = named.get("size").or_else(|| pos.first());
                let (sx, sy, sz) = match size_val {
                    None => (1.0, 1.0, 1.0),
                    Some(Value::Number(s)) => (*s, *s, *s),
                    Some(Value::Vector(v)) => {
                        let x = v.first().and_then(Value::as_num).unwrap_or(1.0);
                        let y = v.get(1).and_then(Value::as_num).unwrap_or(x);
                        let z = v.get(2).and_then(Value::as_num).unwrap_or(1.0);
                        (x, y, z)
                    }
                    _ => (1.0, 1.0, 1.0),
                };
                let center = named
                    .get("center")
                    .or_else(|| pos.get(1))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                Ok(vec![GeomNode::Solid(make_box(sx, sy, sz, center))])
            }

            "sphere" => {
                let (fn_val, fa, fs) = self.special_fn_fa_fs(&named);
                let r = if let Some(d) = named.get("d").and_then(Value::as_num) {
                    d / 2.0
                } else if let Some(r) = named.get("r").and_then(Value::as_num) {
                    r
                } else {
                    pos.first().and_then(Value::as_num).unwrap_or(1.0)
                };
                let seg = fragments_for_radius(r, fn_val, fa, fs);
                Ok(vec![GeomNode::Solid(make_sphere(r, seg))])
            }

            "cylinder" => {
                let (fn_val, fa, fs) = self.special_fn_fa_fs(&named);
                let h = named
                    .get("h")
                    .and_then(Value::as_num)
                    .or_else(|| pos.first().and_then(Value::as_num))
                    .unwrap_or(1.0);

                let (r1, r2) = if named.contains_key("d1") || named.contains_key("d2") {
                    let r1 = named.get("d1").and_then(Value::as_num).unwrap_or(2.0) / 2.0;
                    let r2 = named.get("d2").and_then(Value::as_num).unwrap_or(2.0) / 2.0;
                    (r1, r2)
                } else if named.contains_key("r1") || named.contains_key("r2") {
                    let r1 = named.get("r1").and_then(Value::as_num).unwrap_or(1.0);
                    let r2 = named.get("r2").and_then(Value::as_num).unwrap_or(1.0);
                    (r1, r2)
                } else if let Some(d) = named.get("d").and_then(Value::as_num) {
                    (d / 2.0, d / 2.0)
                } else if let Some(r) = named.get("r").and_then(Value::as_num) {
                    (r, r)
                } else if let (Some(r1), Some(r2)) = (
                    pos.get(1).and_then(Value::as_num),
                    pos.get(2).and_then(Value::as_num),
                ) {
                    (r1, r2)
                } else if let Some(r) = pos.get(1).and_then(Value::as_num) {
                    (r, r)
                } else {
                    (1.0, 1.0)
                };

                let center = named
                    .get("center")
                    .or_else(|| pos.get(3))
                    .or_else(|| pos.get(2).filter(|v| v.as_bool().is_some()))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);

                let seg = fragments_for_radius(r1.max(r2), fn_val, fa, fs);
                Ok(vec![GeomNode::Solid(make_cylinder_full(
                    h, r1, r2, center, seg,
                ))])
            }

            "polyhedron" => {
                let pts_val = named.get("points").or_else(|| pos.first());
                let faces_val = named
                    .get("faces")
                    .or_else(|| named.get("triangles"))
                    .or_else(|| pos.get(1));

                let mut points = Vec::new();
                if let Some(Value::Vector(list)) = pts_val {
                    for p in list {
                        if let Some(v) = value_to_vec3(p) {
                            points.push(v);
                        }
                    }
                }
                let mut faces = Vec::new();
                if let Some(Value::Vector(list)) = faces_val {
                    for f in list {
                        if let Value::Vector(idxs) = f {
                            let mut face = Vec::with_capacity(idxs.len());
                            for iv in idxs {
                                if let Some(n) = iv.as_num() {
                                    if n >= 0.0 {
                                        face.push(n.round() as usize);
                                    }
                                }
                            }
                            faces.push(face);
                        }
                    }
                }
                let mesh = make_polyhedron(points, &faces)?;
                Ok(vec![GeomNode::Solid(mesh)])
            }

            "square" => {
                let size_val = named.get("size").or_else(|| pos.first());
                let (sx, sy) = match size_val {
                    None => (1.0, 1.0),
                    Some(Value::Number(s)) => (*s, *s),
                    Some(Value::Vector(v)) => {
                        let x = v.first().and_then(Value::as_num).unwrap_or(1.0);
                        let y = v.get(1).and_then(Value::as_num).unwrap_or(x);
                        (x, y)
                    }
                    _ => (1.0, 1.0),
                };
                let center = named
                    .get("center")
                    .or_else(|| pos.get(1))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                Ok(vec![GeomNode::Shape2D(make_square(sx, sy, center))])
            }

            "circle" => {
                let (fn_val, fa, fs) = self.special_fn_fa_fs(&named);
                let r = if let Some(d) = named.get("d").and_then(Value::as_num) {
                    d / 2.0
                } else if let Some(r) = named.get("r").and_then(Value::as_num) {
                    r
                } else {
                    pos.first().and_then(Value::as_num).unwrap_or(1.0)
                };
                let seg = fragments_for_radius(r, fn_val, fa, fs);
                Ok(vec![GeomNode::Shape2D(make_circle(r, seg))])
            }

            "polygon" => {
                let pts_val = named.get("points").or_else(|| pos.first());
                let paths_val = named.get("paths").or_else(|| pos.get(1));

                let mut points = Vec::new();
                if let Some(Value::Vector(list)) = pts_val {
                    for p in list {
                        if let Some(v) = value_to_vec2(p) {
                            points.push(v);
                        }
                    }
                }
                let paths = match paths_val {
                    Some(Value::Vector(list)) => {
                        let mut out = Vec::new();
                        for p in list {
                            if let Value::Vector(idxs) = p {
                                let mut ring = Vec::new();
                                for iv in idxs {
                                    if let Some(n) = iv.as_num() {
                                        if n >= 0.0 {
                                            ring.push(n.round() as usize);
                                        }
                                    }
                                }
                                out.push(ring);
                            }
                        }
                        Some(out)
                    }
                    _ => None,
                };
                let g2d = make_polygon(&points, paths.as_deref())?;
                Ok(vec![GeomNode::Shape2D(g2d)])
            }

            "linear_extrude" => {
                let (fn_val, fa, _) = self.special_fn_fa_fs(&named);
                let height = named
                    .get("height")
                    .and_then(Value::as_num)
                    .or_else(|| pos.first().and_then(Value::as_num))
                    .unwrap_or(100.0);
                let center = named
                    .get("center")
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                let twist = named.get("twist").and_then(Value::as_num).unwrap_or(0.0);
                let scale = match named.get("scale") {
                    None => [1.0, 1.0],
                    Some(Value::Number(s)) => [*s, *s],
                    Some(Value::Vector(v)) => [
                        v.first().and_then(Value::as_num).unwrap_or(1.0),
                        v.get(1).and_then(Value::as_num).unwrap_or(1.0),
                    ],
                    _ => [1.0, 1.0],
                };
                let slices = if let Some(s) = named.get("slices").and_then(Value::as_num) {
                    (s.round().max(1.0)) as usize
                } else if twist.abs() > 1e-9 {
                    if fn_val > 0.0 {
                        ((twist.abs() * fn_val / 360.0).ceil().max(1.0)) as usize
                    } else {
                        ((twist.abs() / fa.max(1.0)).ceil().max(1.0)) as usize
                    }
                } else {
                    1
                };

                let child_nodes = self.eval_children_grouped(children)?;
                let mut combined_2d = Geometry2D::empty();
                for node in child_nodes {
                    if let GeomNode::Shape2D(g) = node {
                        combined_2d.extend(g);
                    }
                }
                let mesh = linear_extrude(&combined_2d, height, center, twist, scale, slices);
                Ok(vec![GeomNode::Solid(mesh)])
            }

            "translate" => {
                let v = named
                    .get("v")
                    .or_else(|| pos.first())
                    .and_then(value_to_vec3_lenient)
                    .unwrap_or(Vec3::ZERO);
                let mat = Mat4::translate(v.0, v.1, v.2);
                self.eval_transform_children(&mat, children)
            }

            "rotate" => {
                let a_val = named.get("a").or_else(|| pos.first());
                let v_val = named.get("v").or_else(|| pos.get(1));
                let mat = match a_val {
                    Some(Value::Vector(angles)) => {
                        let ax = angles.first().and_then(Value::as_num).unwrap_or(0.0);
                        let ay = angles.get(1).and_then(Value::as_num).unwrap_or(0.0);
                        let az = angles.get(2).and_then(Value::as_num).unwrap_or(0.0);
                        Mat4::rotate_euler_deg(ax, ay, az)
                    }
                    Some(Value::Number(deg)) => {
                        if let Some(axis) = v_val.and_then(value_to_vec3_lenient) {
                            Mat4::rotate_axis_deg(*deg, axis)
                        } else {
                            Mat4::rotate_z_deg(*deg)
                        }
                    }
                    _ => Mat4::identity(),
                };
                self.eval_transform_children(&mat, children)
            }

            "scale" => {
                let v_val = named.get("v").or_else(|| pos.first());
                let (sx, sy, sz) = match v_val {
                    Some(Value::Number(s)) => (*s, *s, *s),
                    Some(Value::Vector(v)) => {
                        let x = v.first().and_then(Value::as_num).unwrap_or(1.0);
                        let y = v.get(1).and_then(Value::as_num).unwrap_or(1.0);
                        let z = v.get(2).and_then(Value::as_num).unwrap_or(1.0);
                        (x, y, z)
                    }
                    _ => (1.0, 1.0, 1.0),
                };
                let mat = Mat4::scale(sx, sy, sz);
                self.eval_transform_children(&mat, children)
            }

            "mirror" => {
                let v = named
                    .get("v")
                    .or_else(|| pos.first())
                    .and_then(value_to_vec3_lenient)
                    .unwrap_or(Vec3(1.0, 0.0, 0.0));
                let mat = Mat4::mirror(v);
                self.eval_transform_children(&mat, children)
            }

            "multmatrix" => {
                let m_val = named.get("m").or_else(|| pos.first());
                let mat = m_val.and_then(value_to_mat4).unwrap_or_else(Mat4::identity);
                self.eval_transform_children(&mat, children)
            }

            "color" | "render" | "group" => self.eval_children_grouped(children),

            "union" => {
                let child_nodes = self.eval_children_grouped(children)?;
                let mut solids = Vec::new();
                let mut shapes2d = Geometry2D::empty();
                for n in child_nodes {
                    match n {
                        GeomNode::Solid(m) => solids.push(m),
                        GeomNode::Shape2D(g) => shapes2d.extend(g),
                    }
                }
                let mut out = Vec::new();
                if !solids.is_empty() {
                    out.push(GeomNode::Solid(csg_union_many(solids)));
                }
                if !shapes2d.is_empty() {
                    out.push(GeomNode::Shape2D(shapes2d));
                }
                Ok(out)
            }

            "difference" => {
                let child_nodes = self.eval_children_grouped(children)?;
                let solids: Vec<TriangleMesh> = child_nodes
                    .into_iter()
                    .filter_map(|n| match n {
                        GeomNode::Solid(m) => Some(m),
                        GeomNode::Shape2D(_) => None,
                    })
                    .collect();
                let res = csg_difference_many(solids);
                if res.is_empty() {
                    Ok(Vec::new())
                } else {
                    Ok(vec![GeomNode::Solid(res)])
                }
            }

            "intersection" => {
                let child_nodes = self.eval_children_grouped(children)?;
                let solids: Vec<TriangleMesh> = child_nodes
                    .into_iter()
                    .filter_map(|n| match n {
                        GeomNode::Solid(m) => Some(m),
                        GeomNode::Shape2D(_) => None,
                    })
                    .collect();
                let res = csg_intersection_many(solids);
                if res.is_empty() {
                    Ok(Vec::new())
                } else {
                    Ok(vec![GeomNode::Solid(res)])
                }
            }

            unknown => Err(ScadError::EvalError(format!("unknown module '{unknown}'"))),
        }
    }

    fn eval_transform_children(
        &mut self,
        mat: &Mat4,
        children: &[Stmt],
    ) -> ScadResult<Vec<GeomNode>> {
        let mut nodes = self.eval_children_grouped(children)?;
        for node in &mut nodes {
            node.transform(mat);
        }
        Ok(nodes)
    }

    fn call_user_module(
        &mut self,
        user_mod: &UserModule,
        pos: &[Value],
        named: &BTreeMap<String, Value>,
        children: &[Stmt],
    ) -> ScadResult<Vec<GeomNode>> {
        let caller_scopes = self.scopes.clone();
        let child_stmts: Vec<Stmt> = children
            .iter()
            .filter(|s| {
                !matches!(
                    s,
                    Stmt::Empty
                        | Stmt::Assign { .. }
                        | Stmt::FunctionDef { .. }
                        | Stmt::ModuleDef { .. }
                )
            })
            .cloned()
            .collect();

        let mut frame = ScopeFrame::new();
        frame.vars.insert(
            "$children".to_string(),
            Value::Number(child_stmts.len() as f64),
        );

        // Propagate any special `$`-prefixed named arguments dynamically.
        for (k, v) in named {
            if k.starts_with('$') {
                frame.vars.insert(k.clone(), v.clone());
            }
        }

        // Bind module parameters (named overrides positional overrides default).
        self.scopes.push(frame);
        for (i, param) in user_mod.params.iter().enumerate() {
            let val = if let Some(v) = named.get(&param.name) {
                v.clone()
            } else if let Some(v) = pos.get(i) {
                v.clone()
            } else if let Some(ref def_expr) = param.default {
                self.eval_expr(def_expr)?
            } else {
                Value::Undef
            };
            self.set_var(param.name.clone(), val, false);
        }

        self.children_stack.push(ChildrenContext {
            stmts: child_stmts,
            caller_scopes,
        });

        let res = self.eval_stmt(&user_mod.body);

        self.children_stack.pop();
        self.scopes.pop();
        res
    }

    fn eval_children_builtin(&mut self, pos: &[Value]) -> ScadResult<Vec<GeomNode>> {
        let Some(ctx) = self.children_stack.last().cloned() else {
            return Ok(Vec::new());
        };

        let indices: Vec<usize> = match pos.first() {
            None => (0..ctx.stmts.len()).collect(),
            Some(Value::Number(n)) => {
                let i = n.round() as isize;
                if i >= 0 && (i as usize) < ctx.stmts.len() {
                    vec![i as usize]
                } else {
                    Vec::new()
                }
            }
            Some(Value::Vector(list)) => list
                .iter()
                .filter_map(Value::as_num)
                .filter_map(|n| {
                    let i = n.round() as isize;
                    if i >= 0 && (i as usize) < ctx.stmts.len() {
                        Some(i as usize)
                    } else {
                        None
                    }
                })
                .collect(),
            Some(Value::Range { start, step, end }) => {
                let items = expand_iterable(&Value::Range {
                    start: *start,
                    step: *step,
                    end: *end,
                })?;
                items
                    .iter()
                    .filter_map(Value::as_num)
                    .filter_map(|n| {
                        let i = n.round() as isize;
                        if i >= 0 && (i as usize) < ctx.stmts.len() {
                            Some(i as usize)
                        } else {
                            None
                        }
                    })
                    .collect()
            }
            _ => Vec::new(),
        };

        // Temporarily restore caller scope (preserving dynamic `$` vars) to evaluate children.
        let saved_scopes = std::mem::replace(&mut self.scopes, ctx.caller_scopes);
        let saved_ctx = self.children_stack.pop();

        let mut out = Vec::new();
        let mut err = None;
        for idx in indices {
            if let Some(stmt) = ctx.stmts.get(idx) {
                match self.eval_stmt(stmt) {
                    Ok(nodes) => out.extend(nodes),
                    Err(e) => {
                        err = Some(e);
                        break;
                    }
                }
            }
        }

        if let Some(c) = saved_ctx {
            self.children_stack.push(c);
        }
        self.scopes = saved_scopes;

        if let Some(e) = err {
            Err(e)
        } else {
            Ok(out)
        }
    }

    fn eval_expr(&mut self, expr: &Expr) -> ScadResult<Value> {
        self.tick()?;
        match expr {
            Expr::Number(n) => Ok(Value::Number(*n)),
            Expr::Bool(b) => Ok(Value::Bool(*b)),
            Expr::String(s) => Ok(Value::String(s.clone())),
            Expr::Undef => Ok(Value::Undef),
            Expr::Var(name) => Ok(self.get_var(name)),
            Expr::Vector(elems) => {
                let mut out = Vec::with_capacity(elems.len());
                for e in elems {
                    out.push(self.eval_expr(e)?);
                }
                Ok(Value::Vector(out))
            }
            Expr::Range { start, step, end } => {
                let s = self.eval_expr(start)?.as_num().unwrap_or(0.0);
                let e = self.eval_expr(end)?.as_num().unwrap_or(0.0);
                let st = match step {
                    Some(st_expr) => self.eval_expr(st_expr)?.as_num().unwrap_or(1.0),
                    None => 1.0,
                };
                Ok(Value::Range {
                    start: s,
                    step: st,
                    end: e,
                })
            }
            Expr::ListComp {
                bindings,
                cond,
                body,
            } => {
                let mut out = Vec::new();
                self.eval_list_comp(bindings, 0, cond.as_deref(), body, &mut out)?;
                Ok(Value::Vector(out))
            }
            Expr::Unary { op, expr } => {
                let v = self.eval_expr(expr)?;
                eval_unary(*op, v)
            }
            Expr::Binary { op, lhs, rhs } => {
                // Short-circuit logical operators
                if *op == BinOp::And {
                    let lv = self.eval_expr(lhs)?;
                    if !lv.is_truthy() {
                        return Ok(Value::Bool(false));
                    }
                    let rv = self.eval_expr(rhs)?;
                    return Ok(Value::Bool(rv.is_truthy()));
                }
                if *op == BinOp::Or {
                    let lv = self.eval_expr(lhs)?;
                    if lv.is_truthy() {
                        return Ok(Value::Bool(true));
                    }
                    let rv = self.eval_expr(rhs)?;
                    return Ok(Value::Bool(rv.is_truthy()));
                }
                let lv = self.eval_expr(lhs)?;
                let rv = self.eval_expr(rhs)?;
                eval_binary(*op, lv, rv)
            }
            Expr::Ternary {
                cond,
                then_expr,
                else_expr,
            } => {
                let c = self.eval_expr(cond)?;
                if c.is_truthy() {
                    self.eval_expr(then_expr)
                } else {
                    self.eval_expr(else_expr)
                }
            }
            Expr::Index { target, index } => {
                let tv = self.eval_expr(target)?;
                let iv = self.eval_expr(index)?;
                let Some(idx_f) = iv.as_num() else {
                    return Ok(Value::Undef);
                };
                if idx_f < 0.0 {
                    return Ok(Value::Undef);
                }
                let idx = idx_f.floor() as usize;
                match tv {
                    Value::Vector(v) => Ok(v.get(idx).cloned().unwrap_or(Value::Undef)),
                    Value::String(s) => Ok(s
                        .chars()
                        .nth(idx)
                        .map(|c| Value::String(c.to_string()))
                        .unwrap_or(Value::Undef)),
                    Value::Range { start, step, end } => {
                        let items = expand_iterable(&Value::Range { start, step, end })?;
                        Ok(items.get(idx).cloned().unwrap_or(Value::Undef))
                    }
                    _ => Ok(Value::Undef),
                }
            }
            Expr::Member { target, field } => {
                let tv = self.eval_expr(target)?;
                let idx = match field.as_str() {
                    "x" => Some(0usize),
                    "y" => Some(1usize),
                    "z" => Some(2usize),
                    _ => None,
                };
                match (tv, idx) {
                    (Value::Vector(v), Some(i)) => Ok(v.get(i).cloned().unwrap_or(Value::Undef)),
                    _ => Ok(Value::Undef),
                }
            }
            Expr::Let { bindings, body } => {
                self.scopes.push(ScopeFrame::new());
                for (name, val_expr) in bindings {
                    let val = self.eval_expr(val_expr)?;
                    self.set_var(name.clone(), val, false);
                }
                let res = self.eval_expr(body);
                self.scopes.pop();
                res
            }
            Expr::Call { name, args } => self.eval_func_call(name, args),
        }
    }

    fn eval_list_comp(
        &mut self,
        bindings: &[(String, Expr)],
        idx: usize,
        cond: Option<&Expr>,
        body: &Expr,
        out: &mut Vec<Value>,
    ) -> ScadResult<()> {
        let Some((var_name, iter_expr)) = bindings.get(idx) else {
            if let Some(c_expr) = cond {
                if !self.eval_expr(c_expr)?.is_truthy() {
                    return Ok(());
                }
            }
            out.push(self.eval_expr(body)?);
            return Ok(());
        };
        let iter_val = self.eval_expr(iter_expr)?;
        let items = expand_iterable(&iter_val)?;
        for item in items {
            self.tick()?;
            self.scopes.push(ScopeFrame::new());
            self.set_var(var_name.clone(), item, false);
            let res = self.eval_list_comp(bindings, idx + 1, cond, body, out);
            self.scopes.pop();
            res?;
        }
        Ok(())
    }

    fn eval_func_call(&mut self, name: &str, args: &[Arg]) -> ScadResult<Value> {
        self.enter_call()?;
        let res = self.eval_func_call_inner(name, args);
        self.leave_call();
        res
    }

    fn eval_func_call_inner(&mut self, name: &str, args: &[Arg]) -> ScadResult<Value> {
        let (pos, named) = self.eval_args(args)?;

        // Check user-defined functions first
        if let Some(func) = self.get_func(name) {
            self.scopes.push(ScopeFrame::new());
            for (i, param) in func.params.iter().enumerate() {
                let val = if let Some(v) = named.get(&param.name) {
                    v.clone()
                } else if let Some(v) = pos.get(i) {
                    v.clone()
                } else if let Some(ref def_expr) = param.default {
                    self.eval_expr(def_expr)?
                } else {
                    Value::Undef
                };
                self.set_var(param.name.clone(), val, false);
            }
            let res = self.eval_expr(&func.body);
            self.scopes.pop();
            return res;
        }

        // OpenSCAD built-in functions (angles in DEGREES!)
        let arg0 = pos.first();
        let arg1 = pos.get(1);

        let val = match name {
            "sin" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(deg_to_rad(x).sin())),
            "cos" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(deg_to_rad(x).cos())),
            "tan" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(deg_to_rad(x).tan())),
            "asin" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(rad_to_deg(x.asin()))),
            "acos" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(rad_to_deg(x.acos()))),
            "atan" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(rad_to_deg(x.atan()))),
            "atan2" => match (arg0.and_then(Value::as_num), arg1.and_then(Value::as_num)) {
                (Some(y), Some(x)) => Value::Number(rad_to_deg(y.atan2(x))),
                _ => Value::Undef,
            },
            "sqrt" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(x.sqrt())),
            "abs" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(x.abs())),
            "sign" => arg0.and_then(Value::as_num).map_or(Value::Undef, |x| {
                if x > 0.0 {
                    Value::Number(1.0)
                } else if x < 0.0 {
                    Value::Number(-1.0)
                } else {
                    Value::Number(0.0)
                }
            }),
            "floor" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(x.floor())),
            "ceil" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(x.ceil())),
            "round" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(x.round())),
            "exp" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(x.exp())),
            "ln" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(x.ln())),
            "log" => arg0
                .and_then(Value::as_num)
                .map_or(Value::Undef, |x| Value::Number(x.log10())),
            "pow" => match (arg0.and_then(Value::as_num), arg1.and_then(Value::as_num)) {
                (Some(b), Some(e)) => Value::Number(b.powf(e)),
                _ => Value::Undef,
            },
            "min" => {
                let nums = collect_minmax_numbers(&pos);
                nums.into_iter()
                    .reduce(f64::min)
                    .map_or(Value::Undef, Value::Number)
            }
            "max" => {
                let nums = collect_minmax_numbers(&pos);
                nums.into_iter()
                    .reduce(f64::max)
                    .map_or(Value::Undef, Value::Number)
            }
            "len" => match arg0 {
                Some(Value::Vector(v)) => Value::Number(v.len() as f64),
                Some(Value::String(s)) => Value::Number(s.chars().count() as f64),
                _ => Value::Undef,
            },
            "norm" => match arg0 {
                Some(Value::Vector(v)) => {
                    let mut sum = 0.0;
                    for e in v {
                        if let Some(n) = e.as_num() {
                            sum += n * n;
                        } else {
                            return Ok(Value::Undef);
                        }
                    }
                    Value::Number(sum.sqrt())
                }
                _ => Value::Undef,
            },
            "cross" => match (arg0.and_then(value_to_vec3), arg1.and_then(value_to_vec3)) {
                (Some(a), Some(b)) => {
                    let c = a.cross(b);
                    Value::Vector(vec![
                        Value::Number(c.0),
                        Value::Number(c.1),
                        Value::Number(c.2),
                    ])
                }
                _ => Value::Undef,
            },
            "concat" => {
                let mut out = Vec::new();
                for v in pos {
                    match v {
                        Value::Vector(elems) => out.extend(elems),
                        other => out.push(other),
                    }
                }
                Value::Vector(out)
            }
            "str" => {
                let mut s = String::new();
                for v in &pos {
                    s.push_str(&v.to_display_string());
                }
                Value::String(s)
            }
            "is_undef" => Value::Bool(matches!(arg0, Some(Value::Undef) | None)),
            "is_bool" => Value::Bool(matches!(arg0, Some(Value::Bool(_)))),
            "is_num" => Value::Bool(matches!(arg0, Some(Value::Number(_)))),
            "is_string" => Value::Bool(matches!(arg0, Some(Value::String(_)))),
            "is_list" => Value::Bool(matches!(arg0, Some(Value::Vector(_)))),
            _ => Value::Undef,
        };
        Ok(val)
    }
}

fn collect_minmax_numbers(pos: &[Value]) -> Vec<f64> {
    if pos.len() == 1 {
        if let Some(Value::Vector(v)) = pos.first() {
            return v.iter().filter_map(Value::as_num).collect();
        }
    }
    pos.iter().filter_map(Value::as_num).collect()
}

fn expand_iterable(val: &Value) -> ScadResult<Vec<Value>> {
    match val {
        Value::Vector(v) => {
            if v.len() > MAX_LOOP_ITERS {
                return Err(ScadError::LimitExceeded(
                    "for-loop vector exceeds iteration limit".to_string(),
                ));
            }
            Ok(v.clone())
        }
        Value::String(s) => Ok(s.chars().map(|c| Value::String(c.to_string())).collect()),
        Value::Range { start, step, end } => {
            if !start.is_finite() || !step.is_finite() || !end.is_finite() || *step == 0.0 {
                return Ok(Vec::new());
            }
            let mut out = Vec::new();
            let eps = step.abs() * 1e-7 + 1e-12;
            let mut k = 0usize;
            loop {
                if k >= MAX_LOOP_ITERS {
                    return Err(ScadError::LimitExceeded(
                        "for-loop range exceeds iteration limit".to_string(),
                    ));
                }
                let cur = *start + (k as f64) * *step;
                if (*step > 0.0 && cur > *end + eps) || (*step < 0.0 && cur < *end - eps) {
                    break;
                }
                out.push(Value::Number(cur));
                k += 1;
            }
            Ok(out)
        }
        Value::Undef => Ok(Vec::new()),
        other => Ok(vec![other.clone()]),
    }
}

fn eval_unary(op: UnaryOp, v: Value) -> ScadResult<Value> {
    match op {
        UnaryOp::Not => Ok(Value::Bool(!v.is_truthy())),
        UnaryOp::Pos => Ok(v),
        UnaryOp::Neg => match v {
            Value::Number(n) => Ok(Value::Number(-n)),
            Value::Vector(elems) => {
                let mut out = Vec::with_capacity(elems.len());
                for e in elems {
                    out.push(eval_unary(UnaryOp::Neg, e)?);
                }
                Ok(Value::Vector(out))
            }
            _ => Ok(Value::Undef),
        },
    }
}

fn eval_binary(op: BinOp, lhs: Value, rhs: Value) -> ScadResult<Value> {
    match op {
        BinOp::Eq => Ok(Value::Bool(values_equal(&lhs, &rhs))),
        BinOp::Ne => Ok(Value::Bool(!values_equal(&lhs, &rhs))),
        BinOp::Lt => Ok(Value::Bool(match (lhs.as_num(), rhs.as_num()) {
            (Some(a), Some(b)) => a < b,
            _ => false,
        })),
        BinOp::Le => Ok(Value::Bool(match (lhs.as_num(), rhs.as_num()) {
            (Some(a), Some(b)) => a <= b,
            _ => false,
        })),
        BinOp::Gt => Ok(Value::Bool(match (lhs.as_num(), rhs.as_num()) {
            (Some(a), Some(b)) => a > b,
            _ => false,
        })),
        BinOp::Ge => Ok(Value::Bool(match (lhs.as_num(), rhs.as_num()) {
            (Some(a), Some(b)) => a >= b,
            _ => false,
        })),
        BinOp::Add => match (lhs, rhs) {
            (Value::Number(a), Value::Number(b)) => Ok(Value::Number(a + b)),
            (Value::Vector(a), Value::Vector(b)) => {
                let n = a.len().min(b.len());
                let mut out = Vec::with_capacity(n);
                for (ea, eb) in a.into_iter().zip(b) {
                    out.push(eval_binary(BinOp::Add, ea, eb)?);
                }
                Ok(Value::Vector(out))
            }
            _ => Ok(Value::Undef),
        },
        BinOp::Sub => match (lhs, rhs) {
            (Value::Number(a), Value::Number(b)) => Ok(Value::Number(a - b)),
            (Value::Vector(a), Value::Vector(b)) => {
                let n = a.len().min(b.len());
                let mut out = Vec::with_capacity(n);
                for (ea, eb) in a.into_iter().zip(b) {
                    out.push(eval_binary(BinOp::Sub, ea, eb)?);
                }
                Ok(Value::Vector(out))
            }
            _ => Ok(Value::Undef),
        },
        BinOp::Mul => match (lhs, rhs) {
            (Value::Number(a), Value::Number(b)) => Ok(Value::Number(a * b)),
            (Value::Vector(v), Value::Number(s)) | (Value::Number(s), Value::Vector(v)) => {
                let mut out = Vec::with_capacity(v.len());
                for e in v {
                    out.push(eval_binary(BinOp::Mul, e, Value::Number(s))?);
                }
                Ok(Value::Vector(out))
            }
            (Value::Vector(a), Value::Vector(b)) => {
                // Dot product of numeric vectors
                if a.len() == b.len() && a.iter().all(|x| x.as_num().is_some()) {
                    let mut sum = 0.0;
                    for (ea, eb) in a.iter().zip(b.iter()) {
                        if let (Some(x), Some(y)) = (ea.as_num(), eb.as_num()) {
                            sum += x * y;
                        } else {
                            return Ok(Value::Undef);
                        }
                    }
                    Ok(Value::Number(sum))
                } else {
                    Ok(Value::Undef)
                }
            }
            _ => Ok(Value::Undef),
        },
        BinOp::Div => match (lhs, rhs) {
            (Value::Number(a), Value::Number(b)) => Ok(Value::Number(a / b)),
            (Value::Vector(v), Value::Number(s)) => {
                let mut out = Vec::with_capacity(v.len());
                for e in v {
                    out.push(eval_binary(BinOp::Div, e, Value::Number(s))?);
                }
                Ok(Value::Vector(out))
            }
            _ => Ok(Value::Undef),
        },
        BinOp::Mod => match (lhs, rhs) {
            (Value::Number(a), Value::Number(b)) => Ok(Value::Number(a % b)),
            _ => Ok(Value::Undef),
        },
        BinOp::Pow => match (lhs, rhs) {
            (Value::Number(a), Value::Number(b)) => Ok(Value::Number(a.powf(b))),
            _ => Ok(Value::Undef),
        },
        BinOp::And | BinOp::Or => Ok(Value::Undef),
    }
}

fn values_equal(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(x), Value::Number(y)) => (x - y).abs() <= 1e-12,
        (Value::Bool(x), Value::Bool(y)) => x == y,
        (Value::String(x), Value::String(y)) => x == y,
        (Value::Undef, Value::Undef) => true,
        (Value::Vector(x), Value::Vector(y)) => {
            x.len() == y.len() && x.iter().zip(y.iter()).all(|(u, v)| values_equal(u, v))
        }
        _ => false,
    }
}

fn value_to_vec2(val: &Value) -> Option<Vec2> {
    let v = val.as_vec()?;
    let x = v.first()?.as_num()?;
    let y = v.get(1)?.as_num()?;
    Some(Vec2(x, y))
}

fn value_to_vec3(val: &Value) -> Option<Vec3> {
    let v = val.as_vec()?;
    let x = v.first()?.as_num()?;
    let y = v.get(1)?.as_num()?;
    let z = v.get(2)?.as_num()?;
    Some(Vec3(x, y, z))
}

fn value_to_vec3_lenient(val: &Value) -> Option<Vec3> {
    let v = val.as_vec()?;
    let x = v.first().and_then(Value::as_num).unwrap_or(0.0);
    let y = v.get(1).and_then(Value::as_num).unwrap_or(0.0);
    let z = v.get(2).and_then(Value::as_num).unwrap_or(0.0);
    Some(Vec3(x, y, z))
}

fn value_to_mat4(val: &Value) -> Option<Mat4> {
    let rows = val.as_vec()?;
    let mut m = Mat4::identity().m;
    for (r, row_val) in rows.iter().take(4).enumerate() {
        let cols = row_val.as_vec()?;
        if let Some(target_row) = m.get_mut(r) {
            for (c, cell_val) in cols.iter().take(4).enumerate() {
                if let (Some(slot), Some(num)) = (target_row.get_mut(c), cell_val.as_num()) {
                    *slot = num;
                }
            }
        }
    }
    Some(Mat4 { m })
}

/// Compile an OpenSCAD `.scad` script into a 3D [`TriangleMesh`].
pub fn compile_scad(src: &str) -> ScadResult<TriangleMesh> {
    compile_scad_with_defines(src, &BTreeMap::new())
}

/// Compile an OpenSCAD `.scad` script with CLI `-D var=val` variable overrides.
pub fn compile_scad_with_defines(
    src: &str,
    defines: &BTreeMap<String, String>,
) -> ScadResult<TriangleMesh> {
    let stmts = parse_program(src)?;
    let mut eval = Evaluator::new(defines)?;
    let nodes = eval.eval_stmt_list(&stmts, true)?;
    let solids: Vec<TriangleMesh> = nodes
        .into_iter()
        .filter_map(|n| match n {
            GeomNode::Solid(m) => Some(m),
            GeomNode::Shape2D(_) => None,
        })
        .collect();
    Ok(csg_union_many(solids))
}

/// Evaluate a single `.scad` expression after executing the setup statements in `scad_prelude`.
pub fn eval_scad_expr(scad_prelude: &str, expr_src: &str) -> ScadResult<Value> {
    let stmts = parse_program(scad_prelude)?;
    let expr = parse_expression(expr_src)?;
    let mut eval = Evaluator::new(&BTreeMap::new())?;
    let _ = eval.eval_stmt_list(&stmts, true)?;
    eval.eval_expr(&expr)
}
