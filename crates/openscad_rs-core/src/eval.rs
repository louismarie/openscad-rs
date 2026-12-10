use crate::ast::{Arg, BinOp, Expr, ListElem, Modifier, Param, Stmt, UnaryOp};
use crate::csg_opt::{
    eval_csg_tree_with_color_groups_owned, optimize_and_eval_csg_tree_owned,
    optimize_csg_tree_owned, CsgNode, CsgOptStats,
};
use crate::error::{ScadError, ScadResult};
use crate::export::{import_obj, import_off, import_stl};
use crate::extrude::{linear_extrude, rotate_extrude};
use crate::geom2d::{
    difference_2d_polygons, intersection_2d_polygons, offset_2d, union_2d_if_overlapping,
};
use crate::hull::{convex_hull_2d, convex_hull_3d};
use crate::import2d::{center_geometry_2d, import_dxf, import_svg, transform_geometry_2d};
use crate::import3mf::import_3mf;
use crate::math::{deg_to_rad, rad_to_deg, Aabb, Mat4, Vec2, Vec3};
use crate::mesh::TriangleMesh;
use crate::minkowski::{decompose_convex_2d, minkowski_2d, minkowski_3d};
use crate::parser::{parse_expression, parse_program};
use crate::primitives::{
    fragments_for_radius, make_circle, make_polygon, make_polyhedron, make_square, Geometry2D,
};
use crate::projection::project_solids_to_2d;
use crate::roof::{roof_extrude, RoofMethod};
use crate::surface::{make_surface_from_dat, make_surface_from_png};
use crate::text::{make_text_2d, measure_text_2d, TextParams};
use crate::threemf_multi::{
    build_3mf_assembly_from_groups, build_3mf_assembly_from_mesh, ThreeMfAssembly,
};
use rayon::prelude::*;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

const MAX_CALL_DEPTH: usize = 96;
const MAX_INCLUDE_DEPTH: usize = 32;
const MAX_LOOP_ITERS: usize = 50_000;
const MAX_STEPS: usize = 2_000_000;
const PARALLEL_FOR_THRESHOLD: usize = 16;
const PARALLEL_NESTED_FOR_THRESHOLD: usize = 4;
const PARALLEL_CHILDREN_THRESHOLD: usize = 4;

/// Compilation options: `-D` variable overrides, base directory for `include`/`use`/`import`,
/// and optional in-memory virtual files.
#[derive(Debug, Clone, Default)]
pub struct CompileOptions {
    pub defines: BTreeMap<String, String>,
    /// Ordered CLI `-D var=expr` overrides evaluated in exact insertion order after `defines`.
    pub ordered_defines: Vec<(String, String)>,
    pub base_dir: Option<PathBuf>,
    pub virtual_files: BTreeMap<String, Vec<u8>>,
}

/// Parse a single OpenSCAD CLI `-D` argument (`VAR=EXPR`, optional trailing `;`) into `(name, expr)`.
pub fn parse_define_arg(entry: &str) -> ScadResult<(String, String)> {
    let trimmed = entry.trim().trim_end_matches(';').trim();
    let Some((raw_k, raw_v)) = trimmed.split_once('=') else {
        return Err(ScadError::ParseError {
            line: 1,
            col: 1,
            message: format!("invalid -D definition '{entry}': expected VAR=EXPR"),
        });
    };
    let key = raw_k.trim();
    let val = raw_v.trim().trim_end_matches(';').trim();
    if key.is_empty() || val.is_empty() {
        return Err(ScadError::ParseError {
            line: 1,
            col: 1,
            message: format!(
                "invalid -D definition '{entry}': variable name and value must be non-empty"
            ),
        });
    }
    let mut chars = key.chars();
    let first_ok = chars
        .next()
        .is_some_and(|c| c.is_ascii_alphabetic() || c == '_' || c == '$');
    let rest_ok = chars.all(|c| c.is_ascii_alphanumeric() || c == '_');
    if !first_ok || !rest_ok || key == "$" {
        return Err(ScadError::ParseError {
            line: 1,
            col: 1,
            message: format!("invalid -D variable identifier '{key}'"),
        });
    }
    // Validate expression syntax upfront so malformed -D flags fail deterministically.
    let _ = parse_expression(val)?;
    Ok((key.to_string(), val.to_string()))
}

/// Complete compilation output containing 3D mesh, 2D geometry, captured `echo()` messages,
/// canonical disk paths of resolved `include`/`use`/`import`/`surface` dependencies, preserved
/// per-color watertight solid groups for multi-material 3MF, and CSG scene-graph optimizer stats.
#[derive(Debug, Clone, Default)]
pub struct CompileOutput {
    pub mesh: TriangleMesh,
    pub geometry_2d: Geometry2D,
    pub echoes: Vec<String>,
    pub dependencies: BTreeSet<PathBuf>,
    /// Preserved per-color watertight solid groups prior to cross-color union (populated when a
    /// scene contains multiple distinct `color(...)` branches).
    pub color_groups: Vec<(Option<[u8; 4]>, TriangleMesh)>,
    /// Scene-graph optimization diagnostics emitted during compilation.
    pub csg_opt_stats: CsgOptStats,
}

impl CompileOutput {
    /// Build a multi-material / multi-color [`ThreeMfAssembly`] ready for AMS/MMU slicers.
    ///
    /// Uses the preserved per-color watertight scene groups when available, or partitions
    /// `self.mesh` by triangle color otherwise.
    pub fn to_3mf_assembly(&self, title: Option<&str>) -> ThreeMfAssembly {
        if !self.color_groups.is_empty() {
            build_3mf_assembly_from_groups(&self.color_groups, title)
        } else {
            build_3mf_assembly_from_mesh(&self.mesh, title)
        }
    }
}

/// Captured OpenSCAD function literal (`function(x) x * 2`).
#[derive(Debug, Clone)]
pub struct FunctionLiteralVal {
    params: Vec<Param>,
    body: Expr,
    captured_scopes: Vec<ScopeFrame>,
    sibling_closures: BTreeMap<String, (Vec<Param>, Expr)>,
    sibling_scope_id: u64,
}

impl PartialEq for FunctionLiteralVal {
    fn eq(&self, other: &Self) -> bool {
        self.params == other.params && self.body == other.body
    }
}

/// Runtime value produced by OpenSCAD expression evaluation.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Number(f64),
    Bool(bool),
    String(String),
    Vector(Vec<Value>),
    Range { start: f64, step: f64, end: f64 },
    Function(Arc<FunctionLiteralVal>),
    Object(BTreeMap<String, Value>),
    Undef,
}

impl Value {
    pub fn is_truthy(&self) -> bool {
        match self {
            Self::Bool(b) => *b,
            Self::Number(n) => *n != 0.0 && !n.is_nan(),
            Self::String(s) => !s.is_empty(),
            Self::Vector(v) => !v.is_empty(),
            Self::Range { .. } | Self::Function(_) => true,
            Self::Object(map) => !map.is_empty(),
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

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::String(s) => Some(s.as_str()),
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
            Self::Number(n) => format_scad_number(*n),
            Self::Bool(b) => format!("{b}"),
            Self::String(s) => s.clone(),
            Self::Undef => "undef".to_string(),
            Self::Range { start, step, end } => {
                format!(
                    "[{} : {} : {}]",
                    format_scad_number(*start),
                    format_scad_number(*step),
                    format_scad_number(*end)
                )
            }
            Self::Vector(v) => {
                let parts: Vec<String> = v.iter().map(Self::to_echo_string).collect();
                format!("[{}]", parts.join(", "))
            }
            Self::Function(f) => {
                let pnames: Vec<&str> = f.params.iter().map(|p| p.name.as_str()).collect();
                format!("function({})", pnames.join(", "))
            }
            Self::Object(map) => {
                let parts: Vec<String> = map
                    .iter()
                    .map(|(k, v)| format!("{k} = {};", v.to_echo_string()))
                    .collect();
                format!("{{ {} }}", parts.join(" "))
            }
        }
    }

    pub fn to_echo_string(&self) -> String {
        match self {
            Self::String(s) => format!("\"{s}\""),
            other => other.to_display_string(),
        }
    }
}

fn format_scad_number(n: f64) -> String {
    if n.is_nan() {
        "nan".to_string()
    } else if n.is_infinite() {
        if n.is_sign_positive() {
            "inf".to_string()
        } else {
            "-inf".to_string()
        }
    } else if n == 0.0 {
        "0".to_string()
    } else if n.fract().abs() < 1e-12 && n.abs() < 1e15 {
        format!("{}", n.round() as i64)
    } else {
        format!("{n}")
    }
}

#[derive(Debug, Clone)]
struct UserFunction {
    params: Vec<Param>,
    body: Expr,
    /// Optional lexical environment captured from a `use <file.scad>` library.
    lib_env: Option<Arc<ScopeFrame>>,
}

#[derive(Debug, Clone)]
struct UserModule {
    params: Vec<Param>,
    body: Stmt,
    /// Optional lexical environment captured from a `use <file.scad>` library.
    lib_env: Option<Arc<ScopeFrame>>,
    /// Base directory of the file where this module was defined (for relative `import()`).
    def_dir: Option<PathBuf>,
}

#[derive(Debug, Clone)]
struct ScopeFrame {
    id: u64,
    vars: BTreeMap<String, Value>,
    funcs: BTreeMap<String, UserFunction>,
    modules: BTreeMap<String, UserModule>,
}

impl ScopeFrame {
    fn new(id: u64) -> Self {
        Self {
            id,
            vars: BTreeMap::new(),
            funcs: BTreeMap::new(),
            modules: BTreeMap::new(),
        }
    }

    /// Clone frame without dynamically scoped `$`-prefixed special variables.
    fn without_special_vars(&self) -> Self {
        Self {
            id: self.id,
            vars: self
                .vars
                .iter()
                .filter(|(k, _)| !k.starts_with('$'))
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect(),
            funcs: self.funcs.clone(),
            modules: self.modules.clone(),
        }
    }
}

#[derive(Debug, Clone)]
enum GeomNode {
    Solid(CsgNode),
    Shape2D(Geometry2D),
}

impl GeomNode {
    fn transform(&mut self, mat: &Mat4) {
        match self {
            Self::Solid(node) => {
                let inner = std::mem::replace(node, CsgNode::Empty);
                *node = inner.with_transform(*mat);
            }
            Self::Shape2D(g) => g.transform(mat),
        }
    }
}

#[derive(Debug, Clone)]
struct ChildrenContext {
    stmts: Vec<Stmt>,
    caller_scopes: Vec<ScopeFrame>,
}

#[derive(Debug, Clone)]
struct Evaluator {
    scopes: Vec<ScopeFrame>,
    next_scope_id: u64,
    module_stack: Vec<String>,
    children_stack: Vec<ChildrenContext>,
    root_overrides: BTreeSet<String>,
    base_dir: Option<PathBuf>,
    dir_stack: Vec<PathBuf>,
    virtual_files: Arc<BTreeMap<String, Vec<u8>>>,
    active_files: BTreeSet<String>,
    dependencies: Arc<Mutex<BTreeSet<PathBuf>>>,
    echoes: Vec<String>,
    opt_stats: CsgOptStats,
    call_depth: usize,
    steps: usize,
    in_parallel_worker: bool,
}

impl Evaluator {
    fn materialize_csg(&mut self, node: CsgNode) -> TriangleMesh {
        let (mesh, stats) = optimize_and_eval_csg_tree_owned(node);
        self.opt_stats.merge(&stats);
        mesh
    }

    fn new(opts: &CompileOptions) -> ScadResult<Self> {
        let mut root = ScopeFrame::new(1);
        root.vars.insert("PI".to_string(), Value::Number(PI));
        root.vars.insert("$fn".to_string(), Value::Number(0.0));
        root.vars.insert("$fa".to_string(), Value::Number(12.0));
        root.vars.insert("$fs".to_string(), Value::Number(2.0));
        root.vars.insert("$t".to_string(), Value::Number(0.0));
        root.vars.insert("$preview".to_string(), Value::Bool(false));
        root.vars
            .insert("$children".to_string(), Value::Number(0.0));

        let mut eval = Self {
            scopes: vec![root],
            next_scope_id: 2,
            module_stack: Vec::new(),
            children_stack: Vec::new(),
            root_overrides: BTreeSet::new(),
            base_dir: opts.base_dir.clone(),
            dir_stack: Vec::new(),
            virtual_files: Arc::new(opts.virtual_files.clone()),
            active_files: BTreeSet::new(),
            dependencies: Arc::new(Mutex::new(BTreeSet::new())),
            echoes: Vec::new(),
            opt_stats: CsgOptStats::default(),
            call_depth: 0,
            steps: 0,
            in_parallel_worker: false,
        };

        for (k, v_src) in &opts.defines {
            let expr = parse_expression(v_src)?;
            let val = eval.eval_expr(&expr)?;
            if let Some(frame) = eval.scopes.first_mut() {
                frame.vars.insert(k.clone(), val);
            }
            eval.root_overrides.insert(k.clone());
        }

        for (k, v_src) in &opts.ordered_defines {
            let expr = parse_expression(v_src)?;
            let val = eval.eval_expr(&expr)?;
            if let Some(frame) = eval.scopes.first_mut() {
                frame.vars.insert(k.clone(), val);
            }
            eval.root_overrides.insert(k.clone());
        }

        Ok(eval)
    }

    fn alloc_scope(&mut self) -> ScopeFrame {
        let id = self.next_scope_id;
        self.next_scope_id = self.next_scope_id.saturating_add(1);
        ScopeFrame::new(id)
    }

    fn push_scope(&mut self) {
        let frame = self.alloc_scope();
        self.scopes.push(frame);
    }

    fn current_dir(&self) -> Option<PathBuf> {
        self.dir_stack.last().cloned()
    }

    /// Resolve a file path for `include`, `use`, `import`, or `surface` with strict path confinement.
    ///
    /// Rejects absolute paths, NUL bytes, Windows drive prefixes, `../` escapes above the project
    /// root, and filesystem symlinks resolving outside `base_dir` with [`ScadError::PathViolation`].
    fn resolve_file_bytes(&self, raw_rel: &str) -> ScadResult<(String, Option<PathBuf>, Vec<u8>)> {
        let rel = raw_rel.trim();
        if rel.is_empty() || rel.contains('\0') {
            return Err(ScadError::PathViolation(format!(
                "invalid empty or NUL file path '{raw_rel}'"
            )));
        }
        let rel_bytes = rel.as_bytes();
        let has_win_drive = rel_bytes.len() >= 2
            && rel_bytes.first().is_some_and(u8::is_ascii_alphabetic)
            && rel_bytes.get(1) == Some(&b':');
        if rel.starts_with('/')
            || rel.starts_with('\\')
            || has_win_drive
            || Path::new(rel).is_absolute()
        {
            return Err(ScadError::PathViolation(format!(
                "absolute path '{raw_rel}' is not permitted outside project root"
            )));
        }

        let cur_sub = self.current_dir().unwrap_or_default();
        let confined_from_cur = confine_relative_path(&cur_sub, rel).ok_or_else(|| {
            ScadError::PathViolation(format!("path '{raw_rel}' escapes project root"))
        })?;
        let confined_from_root = confine_relative_path(Path::new(""), rel);

        // 1. Check virtual files relative to current virtual subdir, then project virtual root.
        let cur_key = confined_from_cur.to_string_lossy().replace('\\', "/");
        if let Some(bytes) = self.virtual_files.get(&cur_key) {
            let parent = confined_from_cur
                .parent()
                .filter(|p| !p.as_os_str().is_empty())
                .map(Path::to_path_buf);
            return Ok((cur_key, parent, bytes.clone()));
        }
        if let Some(ref root_rel) = confined_from_root {
            let root_key = root_rel.to_string_lossy().replace('\\', "/");
            if let Some(bytes) = self.virtual_files.get(&root_key) {
                let parent = root_rel
                    .parent()
                    .filter(|p| !p.as_os_str().is_empty())
                    .map(Path::to_path_buf);
                return Ok((root_key, parent, bytes.clone()));
            }
        }

        // 2. Check filesystem ONLY within `base_dir` (never read host CWD when `base_dir` is None).
        if let Some(ref base) = self.base_dir {
            let canon_root = std::fs::canonicalize(base).map_err(|e| {
                ScadError::PathViolation(format!(
                    "cannot canonicalize project root '{}': {e}",
                    base.display()
                ))
            })?;

            let mut rel_candidates = vec![confined_from_cur.clone()];
            if let Some(root_rel) = confined_from_root {
                if root_rel != confined_from_cur {
                    rel_candidates.push(root_rel);
                }
            }

            for rel_cand in rel_candidates {
                let full_cand = canon_root.join(&rel_cand);
                if full_cand.exists() {
                    let canonical = std::fs::canonicalize(&full_cand).map_err(|e| {
                        ScadError::ExportError(format!(
                            "failed to resolve '{}': {e}",
                            full_cand.display()
                        ))
                    })?;
                    if !canonical.starts_with(&canon_root) {
                        return Err(ScadError::PathViolation(format!(
                            "resolved path for '{raw_rel}' escapes project root"
                        )));
                    }
                    if canonical.is_file() {
                        if let Ok(mut deps) = self.dependencies.lock() {
                            deps.insert(canonical.clone());
                        }
                        let bytes = std::fs::read(&canonical).map_err(|e| {
                            ScadError::ExportError(format!(
                                "failed to read '{}': {e}",
                                canonical.display()
                            ))
                        })?;
                        let parent_sub = canonical
                            .parent()
                            .and_then(|p| p.strip_prefix(&canon_root).ok())
                            .filter(|p| !p.as_os_str().is_empty())
                            .map(Path::to_path_buf);
                        return Ok((canonical.to_string_lossy().into_owned(), parent_sub, bytes));
                    }
                }
            }
        }

        Err(ScadError::EvalError(format!(
            "cannot resolve file '{raw_rel}'"
        )))
    }

    fn resolve_file_text(&self, raw_rel: &str) -> ScadResult<(String, Option<PathBuf>, String)> {
        let (key, parent, bytes) = self.resolve_file_bytes(raw_rel)?;
        let text = String::from_utf8(bytes)
            .map_err(|_| ScadError::EvalError(format!("file '{raw_rel}' is not valid UTF-8")))?;
        Ok((key, parent, text))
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

    /// Process `use <file.scad>`: import ONLY functions and modules (with their library env),
    /// without executing top-level geometry or leaking library variables into caller scope.
    fn eval_use_directive(&mut self, raw_path: &str) -> ScadResult<()> {
        if self.active_files.len() >= MAX_INCLUDE_DEPTH {
            return Err(ScadError::LimitExceeded(
                "maximum include/use nesting depth exceeded".to_string(),
            ));
        }
        let (key, parent_dir, text) = self.resolve_file_text(raw_path)?;
        if !self.active_files.insert(key.clone()) {
            return Err(ScadError::EvalError(format!(
                "circular include/use detected: '{raw_path}'"
            )));
        }

        let res = (|| -> ScadResult<()> {
            let stmts = parse_program(&text)?;
            // Evaluate the used file's definitions & assignments in an isolated child evaluator
            // so its top-level geometry is discarded and its variables stay private to its functions/modules.
            let lib_opts = CompileOptions {
                base_dir: self.base_dir.clone(),
                ..Default::default()
            };
            let mut lib_eval = Evaluator::new(&lib_opts)?;
            lib_eval.virtual_files = Arc::clone(&self.virtual_files);
            lib_eval.dependencies = Arc::clone(&self.dependencies);
            lib_eval.active_files = self.active_files.clone();
            if let Some(ref pd) = parent_dir {
                lib_eval.dir_stack.push(pd.clone());
            }

            lib_eval.eval_defs_and_assigns_only(&stmts)?;

            let lib_frame = lib_eval
                .scopes
                .first()
                .cloned()
                .unwrap_or_else(|| ScopeFrame::new(0));
            let captured = Arc::new(lib_frame.without_special_vars());

            if let Some(cur) = self.scopes.last_mut() {
                for (name, mut func) in lib_frame.funcs {
                    if func.lib_env.is_none() {
                        func.lib_env = Some(Arc::clone(&captured));
                    }
                    cur.funcs.insert(name, func);
                }
                for (name, mut m) in lib_frame.modules {
                    if m.lib_env.is_none() {
                        m.lib_env = Some(Arc::clone(&captured));
                    }
                    if m.def_dir.is_none() {
                        m.def_dir = parent_dir.clone();
                    }
                    cur.modules.insert(name, m);
                }
            }
            Ok(())
        })();

        self.active_files.remove(&key);
        res
    }

    /// Evaluate only functions, modules, `use`/`include` definitions, and variable assignments
    /// (used internally when loading a `use <file.scad>` library).
    fn eval_defs_and_assigns_only(&mut self, stmts: &[Stmt]) -> ScadResult<()> {
        let mut included_lists: Vec<(String, Option<PathBuf>, Vec<Stmt>)> = Vec::new();
        for stmt in stmts {
            match stmt {
                Stmt::Use(path) => self.eval_use_directive(path)?,
                Stmt::Include(path) => {
                    let (key, parent_dir, text) = self.resolve_file_text(path)?;
                    if !self.active_files.insert(key.clone()) {
                        return Err(ScadError::EvalError(format!(
                            "circular include/use detected: '{path}'"
                        )));
                    }
                    let sub_stmts = parse_program(&text)?;
                    if let Some(ref pd) = parent_dir {
                        self.dir_stack.push(pd.clone());
                    }
                    let res = self.eval_defs_and_assigns_only(&sub_stmts);
                    if parent_dir.is_some() {
                        self.dir_stack.pop();
                    }
                    self.active_files.remove(&key);
                    res?;
                    included_lists.push((key, parent_dir, sub_stmts));
                }
                Stmt::FunctionDef { name, params, body } => {
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.funcs.insert(
                            name.clone(),
                            UserFunction {
                                params: params.clone(),
                                body: body.clone(),
                                lib_env: None,
                            },
                        );
                    }
                }
                Stmt::ModuleDef { name, params, body } => {
                    let def_dir = self.current_dir();
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.modules.insert(
                            name.clone(),
                            UserModule {
                                params: params.clone(),
                                body: (**body).clone(),
                                lib_env: None,
                                def_dir,
                            },
                        );
                    }
                }
                _ => {}
            }
        }
        let _ = included_lists;
        for stmt in stmts {
            if let Stmt::Assign { name, value } = stmt {
                let val = self.eval_expr(value)?;
                self.set_var(name.clone(), val, false);
            }
        }
        Ok(())
    }

    /// Evaluate a list of statements with OpenSCAD hoisting and `include`/`use` semantics:
    /// 1) process `use`/`include` & hoist functions/modules,
    /// 2) evaluate variable assignments in order (including from `include`d files),
    /// 3) run geometry / control-flow statements (including from `include`d files).
    fn eval_stmt_list(&mut self, stmts: &[Stmt], is_root: bool) -> ScadResult<Vec<GeomNode>> {
        // Pre-parse any direct `include` directives once while guarding cycles.
        type ParsedInclude = (String, Option<PathBuf>, Vec<Stmt>);
        let mut expanded_includes: Vec<Option<ParsedInclude>> = vec![None; stmts.len()];

        // Pass 1: hoist `use`, `include` definitions, functions, and modules.
        for (idx, stmt) in stmts.iter().enumerate() {
            match stmt {
                Stmt::Use(path) => {
                    self.eval_use_directive(path)?;
                }
                Stmt::Include(path) => {
                    if self.active_files.len() >= MAX_INCLUDE_DEPTH {
                        return Err(ScadError::LimitExceeded(
                            "maximum include/use nesting depth exceeded".to_string(),
                        ));
                    }
                    let (key, parent_dir, text) = self.resolve_file_text(path)?;
                    if self.active_files.contains(&key) {
                        return Err(ScadError::EvalError(format!(
                            "circular include/use detected: '{path}'"
                        )));
                    }
                    let sub_stmts = parse_program(&text)?;
                    if let Some(slot) = expanded_includes.get_mut(idx) {
                        *slot = Some((key, parent_dir, sub_stmts));
                    }
                }
                Stmt::FunctionDef { name, params, body } => {
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.funcs.insert(
                            name.clone(),
                            UserFunction {
                                params: params.clone(),
                                body: body.clone(),
                                lib_env: None,
                            },
                        );
                    }
                }
                Stmt::ModuleDef { name, params, body } => {
                    let def_dir = self.current_dir();
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.modules.insert(
                            name.clone(),
                            UserModule {
                                params: params.clone(),
                                body: (**body).clone(),
                                lib_env: None,
                                def_dir,
                            },
                        );
                    }
                }
                _ => {}
            }
        }

        // Also hoist functions & modules from included files before evaluating assignments.
        for inc in expanded_includes.iter().flatten() {
            let (key, parent_dir, sub_stmts) = inc;
            self.active_files.insert(key.clone());
            if let Some(ref pd) = parent_dir {
                self.dir_stack.push(pd.clone());
            }
            let res = self.hoist_only(sub_stmts);
            if parent_dir.is_some() {
                self.dir_stack.pop();
            }
            self.active_files.remove(key);
            res?;
        }

        // Pass 2: evaluate assignments in order (included file assignments run at the include point).
        for (idx, stmt) in stmts.iter().enumerate() {
            match stmt {
                Stmt::Assign { name, value } => {
                    let val = self.eval_expr(value)?;
                    self.set_var(name.clone(), val, is_root);
                }
                Stmt::Include(_) => {
                    if let Some(Some((key, parent_dir, sub_stmts))) = expanded_includes.get(idx) {
                        self.active_files.insert(key.clone());
                        if let Some(ref pd) = parent_dir {
                            self.dir_stack.push(pd.clone());
                        }
                        let res = self.eval_assigns_recursive(sub_stmts, is_root);
                        if parent_dir.is_some() {
                            self.dir_stack.pop();
                        }
                        self.active_files.remove(key);
                        res?;
                    }
                }
                _ => {}
            }
        }

        // Pass 3: execute geometry / control-flow statements (including included top-level geometry).
        let has_includes = expanded_includes.iter().any(Option::is_some);
        if !has_includes && !self.in_parallel_worker {
            let exec_stmts: Vec<&Stmt> = stmts
                .iter()
                .filter(|s| {
                    !matches!(
                        s,
                        Stmt::Assign { .. }
                            | Stmt::FunctionDef { .. }
                            | Stmt::ModuleDef { .. }
                            | Stmt::Use(_)
                            | Stmt::Empty
                    )
                })
                .collect();
            let heavy_cnt = exec_stmts
                .iter()
                .filter(|s| stmt_is_heavy_parallel_candidate(s))
                .count();
            if exec_stmts.len() >= PARALLEL_CHILDREN_THRESHOLD && heavy_cnt >= 2 {
                let mut template = self.clone();
                template.in_parallel_worker = true;
                template.echoes.clear();
                template.opt_stats = CsgOptStats::default();
                let start_steps = template.steps;

                type ParStmtOutput = (Vec<GeomNode>, Vec<String>, CsgOptStats, usize);
                let par_results: Vec<ScadResult<ParStmtOutput>> = exec_stmts
                    .par_iter()
                    .map(|stmt| {
                        let mut worker = template.clone();
                        let local_nodes = worker.eval_stmt(stmt)?;
                        let delta_steps = worker.steps.saturating_sub(start_steps);
                        Ok((local_nodes, worker.echoes, worker.opt_stats, delta_steps))
                    })
                    .collect();

                let mut nodes = Vec::new();
                for res in par_results {
                    let (local_nodes, local_echoes, local_opt, delta_steps) = res?;
                    self.steps = self.steps.saturating_add(delta_steps);
                    if self.steps > MAX_STEPS {
                        return Err(ScadError::LimitExceeded(
                            "evaluation step limit exceeded".to_string(),
                        ));
                    }
                    nodes.extend(local_nodes);
                    self.echoes.extend(local_echoes);
                    self.opt_stats.merge(&local_opt);
                }
                return Ok(nodes);
            }
        }

        let mut nodes = Vec::new();
        for (idx, stmt) in stmts.iter().enumerate() {
            match stmt {
                Stmt::Assign { .. }
                | Stmt::FunctionDef { .. }
                | Stmt::ModuleDef { .. }
                | Stmt::Use(_)
                | Stmt::Empty => {}
                Stmt::Include(_) => {
                    if let Some(Some((key, parent_dir, sub_stmts))) = expanded_includes.get(idx) {
                        self.active_files.insert(key.clone());
                        if let Some(ref pd) = parent_dir {
                            self.dir_stack.push(pd.clone());
                        }
                        let res = self.eval_geometry_only(sub_stmts);
                        if parent_dir.is_some() {
                            self.dir_stack.pop();
                        }
                        self.active_files.remove(key);
                        nodes.extend(res?);
                    }
                }
                other => {
                    nodes.extend(self.eval_stmt(other)?);
                }
            }
        }
        Ok(nodes)
    }

    fn hoist_only(&mut self, stmts: &[Stmt]) -> ScadResult<()> {
        for stmt in stmts {
            match stmt {
                Stmt::Use(path) => self.eval_use_directive(path)?,
                Stmt::Include(path) => {
                    let (key, parent_dir, text) = self.resolve_file_text(path)?;
                    if !self.active_files.insert(key.clone()) {
                        return Err(ScadError::EvalError(format!(
                            "circular include/use detected: '{path}'"
                        )));
                    }
                    let sub_stmts = parse_program(&text)?;
                    if let Some(ref pd) = parent_dir {
                        self.dir_stack.push(pd.clone());
                    }
                    let res = self.hoist_only(&sub_stmts);
                    if parent_dir.is_some() {
                        self.dir_stack.pop();
                    }
                    self.active_files.remove(&key);
                    res?;
                }
                Stmt::FunctionDef { name, params, body } => {
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.funcs.insert(
                            name.clone(),
                            UserFunction {
                                params: params.clone(),
                                body: body.clone(),
                                lib_env: None,
                            },
                        );
                    }
                }
                Stmt::ModuleDef { name, params, body } => {
                    let def_dir = self.current_dir();
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.modules.insert(
                            name.clone(),
                            UserModule {
                                params: params.clone(),
                                body: (**body).clone(),
                                lib_env: None,
                                def_dir,
                            },
                        );
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }

    fn eval_assigns_recursive(&mut self, stmts: &[Stmt], is_root: bool) -> ScadResult<()> {
        for stmt in stmts {
            match stmt {
                Stmt::Assign { name, value } => {
                    let val = self.eval_expr(value)?;
                    self.set_var(name.clone(), val, is_root);
                }
                Stmt::Include(path) => {
                    let (key, parent_dir, text) = self.resolve_file_text(path)?;
                    if !self.active_files.insert(key.clone()) {
                        return Err(ScadError::EvalError(format!(
                            "circular include/use detected: '{path}'"
                        )));
                    }
                    let sub_stmts = parse_program(&text)?;
                    if let Some(ref pd) = parent_dir {
                        self.dir_stack.push(pd.clone());
                    }
                    let res = self.eval_assigns_recursive(&sub_stmts, is_root);
                    if parent_dir.is_some() {
                        self.dir_stack.pop();
                    }
                    self.active_files.remove(&key);
                    res?;
                }
                _ => {}
            }
        }
        Ok(())
    }

    fn eval_geometry_only(&mut self, stmts: &[Stmt]) -> ScadResult<Vec<GeomNode>> {
        let mut nodes = Vec::new();
        for stmt in stmts {
            match stmt {
                Stmt::Assign { .. }
                | Stmt::FunctionDef { .. }
                | Stmt::ModuleDef { .. }
                | Stmt::Use(_)
                | Stmt::Empty => {}
                Stmt::Include(path) => {
                    let (key, parent_dir, text) = self.resolve_file_text(path)?;
                    if !self.active_files.insert(key.clone()) {
                        return Err(ScadError::EvalError(format!(
                            "circular include/use detected: '{path}'"
                        )));
                    }
                    let sub_stmts = parse_program(&text)?;
                    if let Some(ref pd) = parent_dir {
                        self.dir_stack.push(pd.clone());
                    }
                    let res = self.eval_geometry_only(&sub_stmts);
                    if parent_dir.is_some() {
                        self.dir_stack.pop();
                    }
                    self.active_files.remove(&key);
                    nodes.extend(res?);
                }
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
            | Stmt::ModuleDef { .. }
            | Stmt::Use(_) => Ok(Vec::new()),
            Stmt::Include(path) => {
                let (key, parent_dir, text) = self.resolve_file_text(path)?;
                if !self.active_files.insert(key.clone()) {
                    return Err(ScadError::EvalError(format!(
                        "circular include/use detected: '{path}'"
                    )));
                }
                let sub_stmts = parse_program(&text)?;
                if let Some(ref pd) = parent_dir {
                    self.dir_stack.push(pd.clone());
                }
                let res = self.eval_stmt_list(&sub_stmts, false);
                if parent_dir.is_some() {
                    self.dir_stack.pop();
                }
                self.active_files.remove(&key);
                res
            }
            Stmt::Block(stmts) => {
                self.push_scope();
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
                self.push_scope();
                let res = (|| -> ScadResult<Vec<GeomNode>> {
                    for (name, expr) in bindings {
                        let val = self.eval_expr(expr)?;
                        self.set_var(name.clone(), val, false);
                    }
                    self.finalize_top_scope_closures();
                    self.eval_stmt(body)
                })();
                self.scopes.pop();
                res
            }
            Stmt::For { bindings, body } => {
                let mut out = Vec::new();
                self.eval_for_bindings(bindings, 0, body, &mut out)?;
                Ok(out)
            }
            Stmt::IntersectionFor { bindings, body } => {
                let mut iter_groups: Vec<CsgNode> = Vec::new();
                self.eval_intersection_for_bindings(bindings, 0, body, &mut iter_groups)?;
                if iter_groups.is_empty() {
                    Ok(Vec::new())
                } else if iter_groups.len() == 1 {
                    Ok(iter_groups.into_iter().map(GeomNode::Solid).collect())
                } else {
                    Ok(vec![GeomNode::Solid(CsgNode::Intersection(iter_groups))])
                }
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

        // Parallelize outermost heavy `for` loops deterministically via Rayon.
        // Handles both flat loops (>= 16 iterations) and nested/multi-binding grid loops
        // (e.g. 10x10x10 = 1,000-cell lattices where outer dimension is 10).
        let is_nested_grid = bindings.len() > 1 || stmt_has_nested_loop(body);
        let min_outer = if is_nested_grid {
            PARALLEL_NESTED_FOR_THRESHOLD
        } else {
            PARALLEL_FOR_THRESHOLD
        };
        let num_threads = rayon::current_num_threads().max(1);
        if idx == 0 && !self.in_parallel_worker && items.len() >= min_outer && num_threads > 1 {
            let chunk_size = items.len().div_ceil(num_threads).max(1);
            let mut template = self.clone();
            template.in_parallel_worker = true;
            template.echoes.clear();
            template.opt_stats = CsgOptStats::default();
            let start_steps = template.steps;

            type ChunkOutput = (Vec<GeomNode>, Vec<String>, CsgOptStats, usize);
            let chunk_results: Vec<ScadResult<ChunkOutput>> = items
                .par_chunks(chunk_size)
                .map(|chunk| -> ScadResult<ChunkOutput> {
                    let mut worker = template.clone();
                    let mut local_out = Vec::new();
                    for item in chunk {
                        worker.tick()?;
                        worker.push_scope();
                        worker.set_var(var_name.clone(), item.clone(), false);
                        let r = worker.eval_for_bindings(bindings, idx + 1, body, &mut local_out);
                        worker.scopes.pop();
                        r?;
                    }
                    let delta_steps = worker.steps.saturating_sub(start_steps);
                    Ok((local_out, worker.echoes, worker.opt_stats, delta_steps))
                })
                .collect();

            for res in chunk_results {
                let (nodes, echoes, local_opt, delta_steps) = res?;
                self.steps = self.steps.saturating_add(delta_steps);
                if self.steps > MAX_STEPS {
                    return Err(ScadError::LimitExceeded(
                        "evaluation step limit exceeded".to_string(),
                    ));
                }
                out.extend(nodes);
                self.echoes.extend(echoes);
                self.opt_stats.merge(&local_opt);
            }
            return Ok(());
        }

        for item in items {
            self.tick()?;
            self.push_scope();
            self.set_var(var_name.clone(), item, false);
            let res = self.eval_for_bindings(bindings, idx + 1, body, out);
            self.scopes.pop();
            res?;
        }
        Ok(())
    }

    fn eval_intersection_for_bindings(
        &mut self,
        bindings: &[(String, Expr)],
        idx: usize,
        body: &Stmt,
        out: &mut Vec<CsgNode>,
    ) -> ScadResult<()> {
        let Some((var_name, iter_expr)) = bindings.get(idx) else {
            let nodes = self.eval_stmt(body)?;
            let solids: Vec<CsgNode> = nodes
                .into_iter()
                .filter_map(|n| match n {
                    GeomNode::Solid(m) if !m.is_empty() => Some(m),
                    _ => None,
                })
                .collect();
            let group = match solids.len() {
                0 => CsgNode::Empty,
                1 => solids.into_iter().next().unwrap_or(CsgNode::Empty),
                _ => CsgNode::Union(solids),
            };
            out.push(group);
            return Ok(());
        };
        let iter_val = self.eval_expr(iter_expr)?;
        let items = expand_iterable(&iter_val)?;
        for item in items {
            self.tick()?;
            self.push_scope();
            self.set_var(var_name.clone(), item, false);
            let res = self.eval_intersection_for_bindings(bindings, idx + 1, body, out);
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

    fn eval_echo_args(&mut self, args: &[Arg]) -> ScadResult<()> {
        let mut parts = Vec::with_capacity(args.len());
        for arg in args {
            let val = self.eval_expr(&arg.value)?;
            match &arg.name {
                Some(k) => parts.push(format!("{k} = {}", val.to_echo_string())),
                None => parts.push(val.to_echo_string()),
            }
        }
        self.echoes.push(format!("ECHO: {}", parts.join(", ")));
        Ok(())
    }

    fn check_assert_args(&mut self, args: &[Arg]) -> ScadResult<()> {
        let (pos, named) = self.eval_args(args)?;
        let cond = named
            .get("condition")
            .or_else(|| pos.first())
            .cloned()
            .unwrap_or(Value::Bool(false));
        if !cond.is_truthy() {
            let msg = named
                .get("message")
                .or_else(|| pos.get(1))
                .map(Value::to_display_string)
                .unwrap_or_else(|| "condition evaluated to false".to_string());
            return Err(ScadError::EvalError(format!("Assertion failed: {msg}")));
        }
        Ok(())
    }

    /// Evaluate a module's children list as separate grouped child items.
    fn eval_children_grouped(&mut self, children: &[Stmt]) -> ScadResult<Vec<GeomNode>> {
        self.push_scope();
        for stmt in children {
            match stmt {
                Stmt::FunctionDef { name, params, body } => {
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.funcs.insert(
                            name.clone(),
                            UserFunction {
                                params: params.clone(),
                                body: body.clone(),
                                lib_env: None,
                            },
                        );
                    }
                }
                Stmt::ModuleDef { name, params, body } => {
                    let def_dir = self.current_dir();
                    if let Some(frame) = self.scopes.last_mut() {
                        frame.modules.insert(
                            name.clone(),
                            UserModule {
                                params: params.clone(),
                                body: (**body).clone(),
                                lib_env: None,
                                def_dir,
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

        let exec_stmts: Vec<&Stmt> = children
            .iter()
            .filter(|s| {
                !matches!(
                    s,
                    Stmt::Assign { .. }
                        | Stmt::FunctionDef { .. }
                        | Stmt::ModuleDef { .. }
                        | Stmt::Use(_)
                        | Stmt::Empty
                )
            })
            .collect();

        let heavy_cnt = exec_stmts
            .iter()
            .filter(|s| stmt_is_heavy_parallel_candidate(s))
            .count();

        let mut grouped = Vec::new();
        if !self.in_parallel_worker
            && exec_stmts.len() >= PARALLEL_CHILDREN_THRESHOLD
            && heavy_cnt >= 2
        {
            let mut template = self.clone();
            template.in_parallel_worker = true;
            template.echoes.clear();
            template.opt_stats = CsgOptStats::default();
            let start_steps = template.steps;

            type ParChildOutput = (Vec<GeomNode>, Vec<String>, CsgOptStats, usize);
            let par_results: Vec<ScadResult<ParChildOutput>> = exec_stmts
                .par_iter()
                .map(|stmt| {
                    let mut worker = template.clone();
                    let sub_nodes = worker.eval_stmt(stmt)?;
                    let mut local_grouped = Vec::new();
                    if !sub_nodes.is_empty() {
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
                        if solids.len() == 1 {
                            if let Some(only) = solids.into_iter().next() {
                                local_grouped.push(GeomNode::Solid(only));
                            }
                        } else if !solids.is_empty() {
                            local_grouped.push(GeomNode::Solid(CsgNode::Union(solids)));
                        }
                        if !shapes2d.is_empty() {
                            local_grouped.push(GeomNode::Shape2D(shapes2d));
                        }
                    }
                    let delta_steps = worker.steps.saturating_sub(start_steps);
                    Ok((local_grouped, worker.echoes, worker.opt_stats, delta_steps))
                })
                .collect();

            for res in par_results {
                let (local_grouped, local_echoes, local_opt, delta_steps) = match res {
                    Ok(v) => v,
                    Err(e) => {
                        self.scopes.pop();
                        return Err(e);
                    }
                };
                self.steps = self.steps.saturating_add(delta_steps);
                if self.steps > MAX_STEPS {
                    self.scopes.pop();
                    return Err(ScadError::LimitExceeded(
                        "evaluation step limit exceeded".to_string(),
                    ));
                }
                grouped.extend(local_grouped);
                self.echoes.extend(local_echoes);
                self.opt_stats.merge(&local_opt);
            }
        } else {
            for stmt in exec_stmts {
                let sub_nodes = match self.eval_stmt(stmt) {
                    Ok(v) => v,
                    Err(e) => {
                        self.scopes.pop();
                        return Err(e);
                    }
                };
                if sub_nodes.is_empty() {
                    continue;
                }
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
                if solids.len() == 1 {
                    if let Some(only) = solids.into_iter().next() {
                        grouped.push(GeomNode::Solid(only));
                    }
                } else if !solids.is_empty() {
                    grouped.push(GeomNode::Solid(CsgNode::Union(solids)));
                }
                if !shapes2d.is_empty() {
                    grouped.push(GeomNode::Shape2D(shapes2d));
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
        // Handle `echo` and `assert` before generic arg evaluation to preserve arg order/names.
        if name == "echo" && self.get_module(name).is_none() {
            self.eval_echo_args(args)?;
            return if children.is_empty() {
                Ok(Vec::new())
            } else {
                self.eval_children_grouped(children)
            };
        }
        if name == "assert" && self.get_module(name).is_none() {
            self.check_assert_args(args)?;
            return if children.is_empty() {
                Ok(Vec::new())
            } else {
                self.eval_children_grouped(children)
            };
        }

        let (pos, named) = self.eval_args(args)?;

        // Check user-defined modules first (OpenSCAD allows shadowing builtins).
        if let Some(user_mod) = self.get_module(name) {
            return self.call_user_module(name, &user_mod, &pos, &named, children);
        }

        match name {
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
                Ok(vec![GeomNode::Solid(CsgNode::prim_box(sx, sy, sz, center))])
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
                Ok(vec![GeomNode::Solid(CsgNode::prim_sphere(r, seg))])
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
                Ok(vec![GeomNode::Solid(CsgNode::prim_cylinder(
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
                Ok(vec![GeomNode::Solid(CsgNode::from_mesh(mesh))])
            }

            "import" => {
                let (fn_val, fa, fs) = self.special_fn_fa_fs(&named);
                let file_path = named
                    .get("file")
                    .or_else(|| pos.first())
                    .and_then(Value::as_str)
                    .ok_or_else(|| {
                        ScadError::EvalError("import() requires a string file path".to_string())
                    })?;
                let layer = named.get("layer").and_then(Value::as_str);
                let center = named
                    .get("center")
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                let dpi = named.get("dpi").and_then(Value::as_num).unwrap_or(72.0);
                let scale = named.get("scale").and_then(Value::as_num).unwrap_or(1.0);
                let origin = named
                    .get("origin")
                    .and_then(|v| match v {
                        Value::Vector(list) => Some(Vec2(
                            list.first().and_then(Value::as_num).unwrap_or(0.0),
                            list.get(1).and_then(Value::as_num).unwrap_or(0.0),
                        )),
                        _ => None,
                    })
                    .unwrap_or(Vec2(0.0, 0.0));
                let (_, _, bytes) = self.resolve_file_bytes(file_path)?;
                let ext = Path::new(file_path)
                    .extension()
                    .and_then(|e| e.to_str())
                    .map(str::to_ascii_lowercase);
                match ext.as_deref() {
                    Some("dxf") => {
                        let mut g2d = import_dxf(&bytes, layer, fn_val, fa, fs)?;
                        if origin.0.abs() > 1e-12
                            || origin.1.abs() > 1e-12
                            || (scale - 1.0).abs() > 1e-12
                        {
                            transform_geometry_2d(&mut g2d, origin, scale);
                        }
                        if center {
                            center_geometry_2d(&mut g2d);
                        }
                        if g2d.is_empty() {
                            Ok(Vec::new())
                        } else {
                            Ok(vec![GeomNode::Shape2D(g2d)])
                        }
                    }
                    Some("svg") => {
                        let g2d = import_svg(&bytes, center, dpi, fn_val, fa, fs)?;
                        if g2d.is_empty() {
                            Ok(Vec::new())
                        } else {
                            Ok(vec![GeomNode::Shape2D(g2d)])
                        }
                    }
                    Some("off") => {
                        let mesh = import_off(&bytes)?;
                        Ok(vec![GeomNode::Solid(CsgNode::from_mesh(mesh))])
                    }
                    Some("obj") => {
                        let mesh = import_obj(&bytes)?;
                        Ok(vec![GeomNode::Solid(CsgNode::from_mesh(mesh))])
                    }
                    Some("3mf") => {
                        let mesh = import_3mf(&bytes)?;
                        Ok(vec![GeomNode::Solid(CsgNode::from_mesh(mesh))])
                    }
                    _ => {
                        let mesh = import_stl(&bytes)?;
                        Ok(vec![GeomNode::Solid(CsgNode::from_mesh(mesh))])
                    }
                }
            }

            "surface" => {
                let file_path = named
                    .get("file")
                    .or_else(|| pos.first())
                    .and_then(Value::as_str)
                    .ok_or_else(|| {
                        ScadError::EvalError("surface() requires a string file path".to_string())
                    })?;
                let center = named
                    .get("center")
                    .or_else(|| pos.get(1))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                let invert = named
                    .get("invert")
                    .or_else(|| pos.get(2))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                let (_, _, bytes) = self.resolve_file_bytes(file_path)?;
                let mesh = if bytes.starts_with(b"\x89PNG\r\n\x1a\n") {
                    make_surface_from_png(&bytes, center, invert)?
                } else {
                    make_surface_from_dat(&bytes, center, invert)?
                };
                if mesh.is_empty() {
                    Ok(Vec::new())
                } else {
                    Ok(vec![GeomNode::Solid(CsgNode::from_mesh(mesh))])
                }
            }

            "text" => {
                let (fn_val, fa, fs) = self.special_fn_fa_fs(&named);
                let text_str = named
                    .get("text")
                    .or_else(|| pos.first())
                    .map(Value::to_display_string)
                    .unwrap_or_default();
                let size = named
                    .get("size")
                    .or_else(|| pos.get(1))
                    .and_then(Value::as_num)
                    .unwrap_or(10.0);
                let font = named
                    .get("font")
                    .or_else(|| pos.get(2))
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let halign = named
                    .get("halign")
                    .or_else(|| pos.get(3))
                    .and_then(Value::as_str)
                    .unwrap_or("left");
                let valign = named
                    .get("valign")
                    .or_else(|| pos.get(4))
                    .and_then(Value::as_str)
                    .unwrap_or("baseline");
                let spacing = named
                    .get("spacing")
                    .or_else(|| pos.get(5))
                    .and_then(Value::as_num)
                    .unwrap_or(1.0);
                let direction = named
                    .get("direction")
                    .or_else(|| pos.get(6))
                    .and_then(Value::as_str)
                    .unwrap_or("ltr");

                let params = TextParams {
                    text: &text_str,
                    size,
                    font,
                    halign,
                    valign,
                    spacing,
                    direction,
                    fn_val,
                    fa,
                    fs,
                };
                let g2d = make_text_2d(&params)?;
                if g2d.is_empty() {
                    Ok(Vec::new())
                } else {
                    Ok(vec![GeomNode::Shape2D(g2d)])
                }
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

            "offset" => {
                let (fn_val, fa, fs) = self.special_fn_fa_fs(&named);
                let r = named.get("r").and_then(Value::as_num).or_else(|| {
                    if !named.contains_key("delta") {
                        pos.first().and_then(Value::as_num)
                    } else {
                        None
                    }
                });
                let delta = named.get("delta").and_then(Value::as_num);
                let chamfer = named
                    .get("chamfer")
                    .and_then(Value::as_bool)
                    .unwrap_or(false);

                let child_nodes = self.eval_children_grouped(children)?;
                let mut combined_2d = Geometry2D::empty();
                for node in child_nodes {
                    if let GeomNode::Shape2D(g) = node {
                        combined_2d.extend(g);
                    }
                }
                let shifted = offset_2d(&combined_2d, r, delta, chamfer, fn_val, fa, fs);
                Ok(vec![GeomNode::Shape2D(shifted)])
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
                let combined_2d = union_2d_if_overlapping(&combined_2d);
                let mesh = linear_extrude(&combined_2d, height, center, twist, scale, slices);
                Ok(vec![GeomNode::Solid(CsgNode::from_mesh(mesh))])
            }

            "rotate_extrude" => {
                let (fn_val, fa, fs) = self.special_fn_fa_fs(&named);
                let angle = named
                    .get("angle")
                    .and_then(Value::as_num)
                    .or_else(|| pos.first().and_then(Value::as_num))
                    .unwrap_or(360.0);

                let child_nodes = self.eval_children_grouped(children)?;
                let mut combined_2d = Geometry2D::empty();
                for node in child_nodes {
                    if let GeomNode::Shape2D(g) = node {
                        combined_2d.extend(g);
                    }
                }
                let combined_2d = union_2d_if_overlapping(&combined_2d);
                let mesh = rotate_extrude(&combined_2d, angle, fn_val, fa, fs);
                Ok(vec![GeomNode::Solid(CsgNode::from_mesh(mesh))])
            }

            "roof" => {
                let method = match named
                    .get("method")
                    .or_else(|| pos.first())
                    .and_then(Value::as_str)
                    .unwrap_or("voronoi")
                {
                    "straight" => RoofMethod::Straight,
                    "voronoi" => RoofMethod::Voronoi,
                    other => {
                        return Err(ScadError::EvalError(format!(
                            "unknown roof() method '{other}' (expected \"voronoi\" or \"straight\")"
                        )));
                    }
                };
                let child_nodes = self.eval_children_grouped(children)?;
                let mut combined_2d = Geometry2D::empty();
                for node in child_nodes {
                    if let GeomNode::Shape2D(g) = node {
                        combined_2d.extend(g);
                    }
                }
                let combined_2d = union_2d_if_overlapping(&combined_2d);
                let mesh = roof_extrude(&combined_2d, method);
                Ok(vec![GeomNode::Solid(CsgNode::from_mesh(mesh))])
            }

            "hull" => {
                let child_nodes = self.eval_children_grouped(children)?;
                let mut solids = Vec::new();
                let mut shapes2d = Vec::new();
                for n in child_nodes {
                    match n {
                        GeomNode::Solid(node) if !node.is_empty() => {
                            let m = self.materialize_csg(node);
                            if !m.is_empty() {
                                solids.push(m);
                            }
                        }
                        GeomNode::Shape2D(g) if !g.is_empty() => shapes2d.push(g),
                        _ => {}
                    }
                }
                let mut out = Vec::new();
                if !solids.is_empty() {
                    let h = convex_hull_3d(&solids);
                    if !h.is_empty() {
                        out.push(GeomNode::Solid(CsgNode::from_mesh(h)));
                    }
                }
                if !shapes2d.is_empty() {
                    let h2 = convex_hull_2d(&shapes2d);
                    if !h2.is_empty() {
                        out.push(GeomNode::Shape2D(h2));
                    }
                }
                Ok(out)
            }

            "minkowski" => {
                let (solid_ops, shape_ops) = self.eval_minkowski_children(children)?;
                let mut out = Vec::new();
                if !solid_ops.is_empty() {
                    let m = minkowski_3d(&solid_ops);
                    if !m.is_empty() {
                        out.push(GeomNode::Solid(CsgNode::from_mesh(m)));
                    }
                }
                if !shape_ops.is_empty() {
                    let g = minkowski_2d(&shape_ops);
                    if !g.is_empty() {
                        out.push(GeomNode::Shape2D(g));
                    }
                }
                Ok(out)
            }

            "projection" => {
                let cut = named
                    .get("cut")
                    .or_else(|| pos.first())
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                let child_nodes = self.eval_children_grouped(children)?;
                let mut solids = Vec::new();
                for n in child_nodes {
                    if let GeomNode::Solid(node) = n {
                        if !node.is_empty() {
                            let m = self.materialize_csg(node);
                            if !m.is_empty() {
                                solids.push(m);
                            }
                        }
                    }
                }
                let g2d = project_solids_to_2d(&solids, cut);
                if g2d.is_empty() {
                    Ok(Vec::new())
                } else {
                    Ok(vec![GeomNode::Shape2D(g2d)])
                }
            }

            "resize" => {
                let newsize_val = named.get("newsize").or_else(|| pos.first());
                let target = match newsize_val {
                    Some(Value::Vector(v)) => [
                        v.first().and_then(Value::as_num).unwrap_or(0.0),
                        v.get(1).and_then(Value::as_num).unwrap_or(0.0),
                        v.get(2).and_then(Value::as_num).unwrap_or(0.0),
                    ],
                    Some(Value::Number(s)) => [*s, *s, *s],
                    _ => [0.0, 0.0, 0.0],
                };
                let auto_val = named.get("auto").or_else(|| pos.get(1));
                let auto_flags = match auto_val {
                    Some(Value::Bool(b)) => [*b, *b, *b],
                    Some(Value::Vector(v)) => [
                        v.first().and_then(Value::as_bool).unwrap_or(false),
                        v.get(1).and_then(Value::as_bool).unwrap_or(false),
                        v.get(2).and_then(Value::as_bool).unwrap_or(false),
                    ],
                    _ => [false, false, false],
                };

                let raw_nodes = self.eval_children_grouped(children)?;
                let mut nodes = Vec::with_capacity(raw_nodes.len());
                let mut aabb = Aabb::empty();
                for n in raw_nodes {
                    match n {
                        GeomNode::Solid(node) => {
                            let m = self.materialize_csg(node);
                            if !m.is_empty() {
                                aabb.expand_aabb(&m.aabb());
                                nodes.push(GeomNode::Solid(CsgNode::from_mesh(m)));
                            }
                        }
                        GeomNode::Shape2D(g) => {
                            if let Some((min_x, min_y, max_x, max_y)) = g.bbox() {
                                aabb.expand_point(Vec3(min_x, min_y, 0.0));
                                aabb.expand_point(Vec3(max_x, max_y, 0.0));
                            }
                            nodes.push(GeomNode::Shape2D(g));
                        }
                    }
                }
                if aabb.is_empty() {
                    return Ok(nodes);
                }

                let extents = [
                    aabb.max[0] - aabb.min[0],
                    aabb.max[1] - aabb.min[1],
                    aabb.max[2] - aabb.min[2],
                ];
                let mut scales = [1.0f64; 3];
                let mut auto_scale: Option<f64> = None;
                for i in 0..3 {
                    if target[i] > 0.0 && extents[i] > 1e-12 {
                        let s = target[i] / extents[i];
                        scales[i] = s;
                        auto_scale = Some(match auto_scale {
                            Some(prev) => prev.min(s),
                            None => s,
                        });
                    }
                }
                let fallback_auto = auto_scale.unwrap_or(1.0);
                for i in 0..3 {
                    if target[i] <= 0.0 && auto_flags[i] {
                        scales[i] = fallback_auto;
                    }
                }
                let mat = Mat4::scale(scales[0], scales[1], scales[2]);
                for n in &mut nodes {
                    n.transform(&mat);
                }
                Ok(nodes)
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

            "color" => {
                let c_val = named.get("c").or_else(|| pos.first());
                let alpha_val = named
                    .get("alpha")
                    .or_else(|| pos.get(1))
                    .and_then(Value::as_num);
                let rgba = parse_scad_color(c_val, alpha_val);
                let mut nodes = self.eval_children_grouped(children)?;
                if let Some(color) = rgba {
                    for node in &mut nodes {
                        if let GeomNode::Solid(csg) = node {
                            let inner = std::mem::replace(csg, CsgNode::Empty);
                            *csg = inner.with_color(color);
                        }
                    }
                }
                Ok(nodes)
            }

            "render" | "group" => self.eval_children_grouped(children),

            "union" => {
                let child_nodes = self.eval_children_grouped(children)?;
                let mut solids = Vec::new();
                let mut shapes2d = Geometry2D::empty();
                for n in child_nodes {
                    match n {
                        GeomNode::Solid(m) => {
                            if !m.is_empty() {
                                solids.push(m);
                            }
                        }
                        GeomNode::Shape2D(g) => shapes2d.extend(g),
                    }
                }
                let mut out = Vec::new();
                if solids.len() == 1 {
                    if let Some(only) = solids.into_iter().next() {
                        out.push(GeomNode::Solid(only));
                    }
                } else if !solids.is_empty() {
                    out.push(GeomNode::Solid(CsgNode::Union(solids)));
                }
                if !shapes2d.is_empty() {
                    let merged_2d = union_2d_if_overlapping(&shapes2d);
                    out.push(GeomNode::Shape2D(merged_2d));
                }
                Ok(out)
            }

            "difference" => {
                let child_nodes = self.eval_children_grouped(children)?;
                let mut solids = Vec::new();
                let mut shapes2d = Vec::new();
                for n in child_nodes {
                    match n {
                        GeomNode::Solid(m) => {
                            if !m.is_empty() {
                                solids.push(m);
                            }
                        }
                        GeomNode::Shape2D(g) => shapes2d.push(g),
                    }
                }
                let mut out = Vec::new();
                if !solids.is_empty() {
                    let mut iter = solids.into_iter();
                    if let Some(base) = iter.next() {
                        let subtractors: Vec<CsgNode> = iter.collect();
                        if subtractors.is_empty() {
                            out.push(GeomNode::Solid(base));
                        } else {
                            out.push(GeomNode::Solid(CsgNode::Difference {
                                base: Box::new(base),
                                subtractors,
                            }));
                        }
                    }
                }
                if let Some((first, rest)) = shapes2d.split_first() {
                    let res2d = difference_2d_polygons(first, rest);
                    if !res2d.is_empty() {
                        out.push(GeomNode::Shape2D(res2d));
                    }
                }
                Ok(out)
            }

            "intersection" => {
                let child_nodes = self.eval_children_grouped(children)?;
                let mut solids = Vec::new();
                let mut shapes2d = Vec::new();
                for n in child_nodes {
                    match n {
                        GeomNode::Solid(m) => {
                            if !m.is_empty() {
                                solids.push(m);
                            }
                        }
                        GeomNode::Shape2D(g) => shapes2d.push(g),
                    }
                }
                let mut out = Vec::new();
                if solids.len() == 1 {
                    if let Some(only) = solids.into_iter().next() {
                        out.push(GeomNode::Solid(only));
                    }
                } else if !solids.is_empty() {
                    out.push(GeomNode::Solid(CsgNode::Intersection(solids)));
                }
                if !shapes2d.is_empty() {
                    let res2d = intersection_2d_polygons(&shapes2d);
                    if !res2d.is_empty() {
                        out.push(GeomNode::Shape2D(res2d));
                    }
                }
                Ok(out)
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

    fn eval_minkowski_children(
        &mut self,
        children: &[Stmt],
    ) -> ScadResult<(Vec<Vec<TriangleMesh>>, Vec<Geometry2D>)> {
        self.push_scope();
        let res = (|| -> ScadResult<(Vec<Vec<TriangleMesh>>, Vec<Geometry2D>)> {
            for stmt in children {
                match stmt {
                    Stmt::FunctionDef { name, params, body } => {
                        if let Some(frame) = self.scopes.last_mut() {
                            frame.funcs.insert(
                                name.clone(),
                                UserFunction {
                                    params: params.clone(),
                                    body: body.clone(),
                                    lib_env: None,
                                },
                            );
                        }
                    }
                    Stmt::ModuleDef { name, params, body } => {
                        let def_dir = self.current_dir();
                        if let Some(frame) = self.scopes.last_mut() {
                            frame.modules.insert(
                                name.clone(),
                                UserModule {
                                    params: params.clone(),
                                    body: (**body).clone(),
                                    lib_env: None,
                                    def_dir,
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

            let mut solid_ops: Vec<Vec<TriangleMesh>> = Vec::new();
            let mut shape_ops: Vec<Geometry2D> = Vec::new();
            for stmt in children {
                match stmt {
                    Stmt::Assign { .. }
                    | Stmt::FunctionDef { .. }
                    | Stmt::ModuleDef { .. }
                    | Stmt::Use(_)
                    | Stmt::Empty => {}
                    other => {
                        let sub_nodes = self.eval_minkowski_operand_nodes(other)?;
                        let mut solids = Vec::new();
                        let mut shapes = Geometry2D::empty();
                        for node in sub_nodes {
                            match node {
                                GeomNode::Solid(csg) if !csg.is_empty() => {
                                    let m = self.materialize_csg(csg);
                                    if !m.is_empty() {
                                        solids.push(m);
                                    }
                                }
                                GeomNode::Shape2D(g) if !g.is_empty() => shapes.extend(g),
                                _ => {}
                            }
                        }
                        if !solids.is_empty() {
                            solid_ops.push(solids);
                        }
                        if !shapes.is_empty() {
                            shape_ops.push(shapes);
                        }
                    }
                }
            }
            Ok((solid_ops, shape_ops))
        })();
        self.scopes.pop();
        res
    }

    /// Evaluate a single minkowski operand while keeping `union()` / `group()` sub-parts and
    /// concave `linear_extrude()` prisms decomposed into convex pieces so
    /// `(A ∪ B) ⊕ C = (A ⊕ C) ∪ (B ⊕ C)` stays fast and exact across transforms & non-convex shapes.
    fn eval_minkowski_operand_nodes(&mut self, stmt: &Stmt) -> ScadResult<Vec<GeomNode>> {
        if let Stmt::ModuleCall {
            modifiers,
            name,
            args,
            children,
        } = stmt
        {
            if modifiers.contains(&Modifier::Disable) {
                return Ok(Vec::new());
            }
            if self.get_module(name).is_none() {
                match name.as_str() {
                    "union" | "group" => {
                        let mut out = Vec::new();
                        for child in children {
                            out.extend(self.eval_minkowski_operand_nodes(child)?);
                        }
                        return Ok(out);
                    }
                    "translate" | "rotate" | "scale" | "mirror" | "multmatrix" => {
                        let (pos, named) = self.eval_args(args)?;
                        let mat = match name.as_str() {
                            "translate" => {
                                let v = named
                                    .get("v")
                                    .or_else(|| pos.first())
                                    .and_then(value_to_vec3_lenient)
                                    .unwrap_or(Vec3::ZERO);
                                Mat4::translate(v.0, v.1, v.2)
                            }
                            "rotate" => {
                                let a_val = named.get("a").or_else(|| pos.first());
                                let v_val = named.get("v").or_else(|| pos.get(1));
                                match a_val {
                                    Some(Value::Vector(angles)) => {
                                        let ax =
                                            angles.first().and_then(Value::as_num).unwrap_or(0.0);
                                        let ay =
                                            angles.get(1).and_then(Value::as_num).unwrap_or(0.0);
                                        let az =
                                            angles.get(2).and_then(Value::as_num).unwrap_or(0.0);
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
                                }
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
                                Mat4::scale(sx, sy, sz)
                            }
                            "mirror" => {
                                let v = named
                                    .get("v")
                                    .or_else(|| pos.first())
                                    .and_then(value_to_vec3_lenient)
                                    .unwrap_or(Vec3(1.0, 0.0, 0.0));
                                Mat4::mirror(v)
                            }
                            _ => named
                                .get("m")
                                .or_else(|| pos.first())
                                .and_then(value_to_mat4)
                                .unwrap_or_else(Mat4::identity),
                        };
                        let mut nodes = Vec::new();
                        for child in children {
                            nodes.extend(self.eval_minkowski_operand_nodes(child)?);
                        }
                        for node in &mut nodes {
                            node.transform(&mat);
                        }
                        return Ok(nodes);
                    }
                    "linear_extrude" => {
                        let (pos, named) = self.eval_args(args)?;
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
                        if twist.abs() <= 1e-9
                            && (scale[0] - 1.0).abs() <= 1e-9
                            && (scale[1] - 1.0).abs() <= 1e-9
                        {
                            let height = named
                                .get("height")
                                .and_then(Value::as_num)
                                .or_else(|| pos.first().and_then(Value::as_num))
                                .unwrap_or(100.0);
                            let center = named
                                .get("center")
                                .and_then(Value::as_bool)
                                .unwrap_or(false);
                            let child_nodes = self.eval_children_grouped(children)?;
                            let mut combined_2d = Geometry2D::empty();
                            for node in child_nodes {
                                if let GeomNode::Shape2D(g) = node {
                                    combined_2d.extend(g);
                                }
                            }
                            let combined_2d = union_2d_if_overlapping(&combined_2d);
                            let convex_pieces = decompose_convex_2d(&combined_2d);
                            if convex_pieces.len() > 1 {
                                let mut solids = Vec::with_capacity(convex_pieces.len());
                                for piece in convex_pieces {
                                    let g = Geometry2D {
                                        polygons: vec![piece],
                                    };
                                    let m = linear_extrude(&g, height, center, 0.0, [1.0, 1.0], 1);
                                    if !m.is_empty() {
                                        solids.push(GeomNode::Solid(CsgNode::from_mesh(m)));
                                    }
                                }
                                return Ok(solids);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        self.eval_stmt(stmt)
    }

    fn call_user_module(
        &mut self,
        mod_name: &str,
        user_mod: &UserModule,
        pos: &[Value],
        named: &BTreeMap<String, Value>,
        children: &[Stmt],
    ) -> ScadResult<Vec<GeomNode>> {
        // Prepare caller scope including any local assignments/defs placed inside the children block.
        let mut child_caller_scopes = self.scopes.clone();
        let has_local_defs = children.iter().any(|s| {
            matches!(
                s,
                Stmt::Assign { .. } | Stmt::FunctionDef { .. } | Stmt::ModuleDef { .. }
            )
        });
        let (caller_scopes, child_special_vars) = if has_local_defs {
            self.push_scope();
            let prep_res = (|| -> ScadResult<()> {
                for s in children {
                    match s {
                        Stmt::FunctionDef { name, params, body } => {
                            if let Some(frame) = self.scopes.last_mut() {
                                frame.funcs.insert(
                                    name.clone(),
                                    UserFunction {
                                        params: params.clone(),
                                        body: body.clone(),
                                        lib_env: None,
                                    },
                                );
                            }
                        }
                        Stmt::ModuleDef { name, params, body } => {
                            let def_dir = self.current_dir();
                            if let Some(frame) = self.scopes.last_mut() {
                                frame.modules.insert(
                                    name.clone(),
                                    UserModule {
                                        params: params.clone(),
                                        body: (**body).clone(),
                                        lib_env: None,
                                        def_dir,
                                    },
                                );
                            }
                        }
                        _ => {}
                    }
                }
                for s in children {
                    if let Stmt::Assign { name, value } = s {
                        let val = self.eval_expr(value)?;
                        self.set_var(name.clone(), val, false);
                    }
                }
                Ok(())
            })();
            let mut child_special_vars: BTreeMap<String, Value> = BTreeMap::new();
            if let Some(local_frame) = self.scopes.pop() {
                for (k, v) in &local_frame.vars {
                    if k.starts_with('$') && k != "$children" && k != "$parent_modules" {
                        child_special_vars.insert(k.clone(), v.clone());
                    }
                }
                child_caller_scopes.push(local_frame);
            }
            prep_res?;
            (child_caller_scopes, child_special_vars)
        } else {
            (child_caller_scopes, BTreeMap::new())
        };
        let mut child_stmts: Vec<Stmt> = Vec::new();
        collect_user_module_children(children, &mut child_stmts);

        let pushed_lib = if let Some(ref lib_env) = user_mod.lib_env {
            self.scopes.push((**lib_env).clone());
            true
        } else {
            false
        };
        let pushed_dir = if let Some(ref dd) = user_mod.def_dir {
            self.dir_stack.push(dd.clone());
            true
        } else {
            false
        };

        self.module_stack.push(mod_name.to_string());
        let mut frame = self.alloc_scope();
        frame.vars.insert(
            "$children".to_string(),
            Value::Number(child_stmts.len() as f64),
        );
        frame.vars.insert(
            "$parent_modules".to_string(),
            Value::Number(self.module_stack.len() as f64),
        );

        for (k, v) in child_special_vars {
            frame.vars.insert(k, v);
        }

        for (k, v) in named {
            if k.starts_with('$') {
                frame.vars.insert(k.clone(), v.clone());
            }
        }

        self.scopes.push(frame);
        let mut param_err = None;
        for (i, param) in user_mod.params.iter().enumerate() {
            let val = if let Some(v) = named.get(&param.name) {
                v.clone()
            } else if let Some(v) = pos.get(i) {
                v.clone()
            } else if let Some(ref def_expr) = param.default {
                match self.eval_expr(def_expr) {
                    Ok(v) => v,
                    Err(e) => {
                        param_err = Some(e);
                        break;
                    }
                }
            } else {
                Value::Undef
            };
            self.set_var(param.name.clone(), val, false);
        }

        let res = if let Some(e) = param_err {
            Err(e)
        } else {
            self.children_stack.push(ChildrenContext {
                stmts: child_stmts,
                caller_scopes,
            });
            let r = self.eval_stmt(&user_mod.body);
            self.children_stack.pop();
            r
        };

        self.scopes.pop();
        self.module_stack.pop();
        if pushed_dir {
            self.dir_stack.pop();
        }
        if pushed_lib {
            self.scopes.pop();
        }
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

        // Propagate dynamically scoped `$`-variables (except `$children` / `$parent_modules`, which belong to caller).
        let mut dyn_specials: BTreeMap<String, Value> = BTreeMap::new();
        for frame in &self.scopes {
            for (k, v) in &frame.vars {
                if k.starts_with('$') && k != "$children" && k != "$parent_modules" {
                    dyn_specials.insert(k.clone(), v.clone());
                }
            }
        }
        let mut eval_scopes = ctx.caller_scopes;
        if !dyn_specials.is_empty() {
            let mut overlay = ScopeFrame::new(0);
            overlay.vars = dyn_specials;
            eval_scopes.push(overlay);
        }

        let saved_scopes = std::mem::replace(&mut self.scopes, eval_scopes);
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
            Expr::ListComp(elems) => {
                let mut out = Vec::new();
                for elem in elems {
                    self.eval_list_elem(elem, &mut out)?;
                }
                Ok(Value::Vector(out))
            }
            Expr::Unary { op, expr } => {
                let v = self.eval_expr(expr)?;
                eval_unary(*op, v)
            }
            Expr::Binary { op, lhs, rhs } => {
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
                if let (Value::Object(map), Value::String(key)) = (&tv, &iv) {
                    return Ok(map.get(key).cloned().unwrap_or(Value::Undef));
                }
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
                if let Value::Object(map) = tv {
                    return Ok(map.get(field).cloned().unwrap_or(Value::Undef));
                }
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
                self.push_scope();
                let res = (|| -> ScadResult<Value> {
                    for (name, val_expr) in bindings {
                        let val = self.eval_expr(val_expr)?;
                        self.set_var(name.clone(), val, false);
                    }
                    self.finalize_top_scope_closures();
                    self.eval_expr(body)
                })();
                self.scopes.pop();
                res
            }
            Expr::Assert { args, body } => {
                self.check_assert_args(args)?;
                self.eval_expr(body)
            }
            Expr::Echo { args, body } => {
                self.eval_echo_args(args)?;
                self.eval_expr(body)
            }
            Expr::Call { name, args } => self.eval_func_call(name, args),
            Expr::CallExpr { callee, args } => {
                let fn_val = self.eval_expr(callee)?;
                let (pos, named) = self.eval_args(args)?;
                match fn_val {
                    Value::Function(lit) => self.call_function_literal(&lit, &pos, &named),
                    _ => Ok(Value::Undef),
                }
            }
            Expr::FunctionLiteral { params, body } => {
                Ok(Value::Function(Arc::new(FunctionLiteralVal {
                    params: params.clone(),
                    body: (**body).clone(),
                    captured_scopes: self.scopes.clone(),
                    sibling_closures: BTreeMap::new(),
                    sibling_scope_id: 0,
                })))
            }
        }
    }

    fn eval_list_elem(&mut self, elem: &ListElem, out: &mut Vec<Value>) -> ScadResult<()> {
        self.tick()?;
        match elem {
            ListElem::Expr(e) => {
                out.push(self.eval_expr(e)?);
                Ok(())
            }
            ListElem::Each(inner) => {
                let mut tmp = Vec::new();
                self.eval_list_elem(inner, &mut tmp)?;
                for val in tmp {
                    match val {
                        Value::Vector(v) => out.extend(v),
                        Value::Range { start, step, end } => {
                            out.extend(expand_iterable(&Value::Range { start, step, end })?);
                        }
                        Value::String(s) => {
                            out.extend(s.chars().map(|c| Value::String(c.to_string())));
                        }
                        other => out.push(other),
                    }
                }
                Ok(())
            }
            ListElem::For { bindings, body } => self.eval_list_for_bindings(bindings, 0, body, out),
            ListElem::CFor {
                init,
                cond,
                update,
                body,
            } => {
                self.push_scope();
                let res = (|| -> ScadResult<()> {
                    for (name, expr) in init {
                        let val = self.eval_expr(expr)?;
                        self.set_var(name.clone(), val, false);
                    }
                    let mut iters = 0usize;
                    while self.eval_expr(cond)?.is_truthy() {
                        iters += 1;
                        if iters > MAX_LOOP_ITERS {
                            return Err(ScadError::LimitExceeded(
                                "C-style for comprehension exceeds iteration limit".to_string(),
                            ));
                        }
                        self.tick()?;
                        self.eval_list_elem(body, out)?;

                        // OpenSCAD evaluates C-style for update clauses sequentially left-to-right.
                        // Copy loop variables into a fresh scope frame ID so closures captured in
                        // earlier iterations retain their iteration-local values.
                        let next_vars = self
                            .scopes
                            .last()
                            .map(|f| f.vars.clone())
                            .unwrap_or_default();
                        let mut next_frame = self.alloc_scope();
                        next_frame.vars = next_vars;
                        self.scopes.pop();
                        self.scopes.push(next_frame);
                        for (name, expr) in update {
                            let val = self.eval_expr(expr)?;
                            self.set_var(name.clone(), val, false);
                        }
                    }
                    Ok(())
                })();
                self.scopes.pop();
                res
            }
            ListElem::If {
                cond,
                then_elem,
                else_elem,
            } => {
                if self.eval_expr(cond)?.is_truthy() {
                    self.eval_list_elem(then_elem, out)
                } else if let Some(el) = else_elem {
                    self.eval_list_elem(el, out)
                } else {
                    Ok(())
                }
            }
            ListElem::Let { bindings, body } => {
                self.push_scope();
                let res = (|| -> ScadResult<()> {
                    for (name, expr) in bindings {
                        let val = self.eval_expr(expr)?;
                        self.set_var(name.clone(), val, false);
                    }
                    self.finalize_top_scope_closures();
                    self.eval_list_elem(body, out)
                })();
                self.scopes.pop();
                res
            }
        }
    }

    fn eval_list_for_bindings(
        &mut self,
        bindings: &[(String, Expr)],
        idx: usize,
        body: &ListElem,
        out: &mut Vec<Value>,
    ) -> ScadResult<()> {
        let Some((var_name, iter_expr)) = bindings.get(idx) else {
            return self.eval_list_elem(body, out);
        };
        let iter_val = self.eval_expr(iter_expr)?;
        let items = expand_iterable(&iter_val)?;
        for item in items {
            self.tick()?;
            self.push_scope();
            self.set_var(var_name.clone(), item, false);
            let res = self.eval_list_for_bindings(bindings, idx + 1, body, out);
            self.scopes.pop();
            res?;
        }
        Ok(())
    }

    /// Upgrade closures bound in the current top scope frame so self-recursive and
    /// mutually-recursive closures remain callable even after `let(...)` returns.
    /// Stores sibling definitions as AST `(params, body)` without `Arc` cycles.
    fn finalize_top_scope_closures(&mut self) {
        let Some(top) = self.scopes.last() else {
            return;
        };
        let scope_id = top.id;
        if scope_id == 0 {
            return;
        }
        let mut siblings: BTreeMap<String, (Vec<Param>, Expr)> = BTreeMap::new();
        for (name, val) in &top.vars {
            if let Value::Function(lit) = val {
                if lit.captured_scopes.last().is_some_and(|f| f.id == scope_id) {
                    siblings.insert(name.clone(), (lit.params.clone(), lit.body.clone()));
                }
            }
        }
        if siblings.is_empty() {
            return;
        }
        let mut non_fn_frame = ScopeFrame::new(scope_id);
        for (k, v) in &top.vars {
            if !siblings.contains_key(k) {
                non_fn_frame.vars.insert(k.clone(), v.clone());
            }
        }
        non_fn_frame.funcs = top.funcs.clone();
        non_fn_frame.modules = top.modules.clone();

        let mut updated: Vec<(String, Value)> = Vec::with_capacity(siblings.len());
        for (name, val) in &top.vars {
            if let Value::Function(lit) = val {
                if siblings.contains_key(name) {
                    let mut cap = lit.captured_scopes.clone();
                    if let Some(last_cap) = cap.last_mut() {
                        if last_cap.id == scope_id {
                            *last_cap = non_fn_frame.clone();
                        }
                    }
                    updated.push((
                        name.clone(),
                        Value::Function(Arc::new(FunctionLiteralVal {
                            params: lit.params.clone(),
                            body: lit.body.clone(),
                            captured_scopes: cap,
                            sibling_closures: siblings.clone(),
                            sibling_scope_id: scope_id,
                        })),
                    ));
                }
            }
        }
        if let Some(top_mut) = self.scopes.last_mut() {
            for (k, v) in updated {
                top_mut.vars.insert(k, v);
            }
        }
    }

    fn call_function_literal(
        &mut self,
        lit: &FunctionLiteralVal,
        pos: &[Value],
        named: &BTreeMap<String, Value>,
    ) -> ScadResult<Value> {
        self.enter_call()?;
        // Refresh any captured lexical scope frame still live on `self.scopes` (enables
        // self-recursive, mutually-recursive, and forward-referenced closures in OpenSCAD).
        let live_by_id: BTreeMap<u64, &ScopeFrame> = self
            .scopes
            .iter()
            .filter(|f| f.id != 0)
            .map(|f| (f.id, f))
            .collect();
        let mut call_scopes: Vec<ScopeFrame> = Vec::with_capacity(lit.captured_scopes.len() + 2);
        let mut sibling_hydrated = false;
        for cap in &lit.captured_scopes {
            if let Some(live) = live_by_id.get(&cap.id) {
                if cap.id == lit.sibling_scope_id {
                    sibling_hydrated = true;
                }
                call_scopes.push((*live).clone());
            } else {
                let mut cloned = cap.clone();
                if !lit.sibling_closures.is_empty() && cloned.id == lit.sibling_scope_id {
                    for (sname, (sparams, sbody)) in &lit.sibling_closures {
                        cloned.vars.insert(
                            sname.clone(),
                            Value::Function(Arc::new(FunctionLiteralVal {
                                params: sparams.clone(),
                                body: sbody.clone(),
                                captured_scopes: lit.captured_scopes.clone(),
                                sibling_closures: lit.sibling_closures.clone(),
                                sibling_scope_id: lit.sibling_scope_id,
                            })),
                        );
                    }
                    sibling_hydrated = true;
                }
                call_scopes.push(cloned);
            }
        }
        if !lit.sibling_closures.is_empty() && !sibling_hydrated {
            let mut sib_frame = ScopeFrame::new(lit.sibling_scope_id);
            for (sname, (sparams, sbody)) in &lit.sibling_closures {
                sib_frame.vars.insert(
                    sname.clone(),
                    Value::Function(Arc::new(FunctionLiteralVal {
                        params: sparams.clone(),
                        body: sbody.clone(),
                        captured_scopes: lit.captured_scopes.clone(),
                        sibling_closures: lit.sibling_closures.clone(),
                        sibling_scope_id: lit.sibling_scope_id,
                    })),
                );
            }
            call_scopes.push(sib_frame);
        }
        // Propagate dynamically scoped `$`-variables from caller context.
        let mut dyn_specials: BTreeMap<String, Value> = BTreeMap::new();
        for frame in &self.scopes {
            for (k, v) in &frame.vars {
                if k.starts_with('$') {
                    dyn_specials.insert(k.clone(), v.clone());
                }
            }
        }
        if !dyn_specials.is_empty() {
            let mut overlay = ScopeFrame::new(0);
            overlay.vars = dyn_specials;
            call_scopes.push(overlay);
        }

        let saved_scopes = std::mem::replace(&mut self.scopes, call_scopes);
        self.push_scope();
        let mut param_err = None;
        for (i, param) in lit.params.iter().enumerate() {
            let val = if let Some(v) = named.get(&param.name) {
                v.clone()
            } else if let Some(v) = pos.get(i) {
                v.clone()
            } else if let Some(ref def_expr) = param.default {
                match self.eval_expr(def_expr) {
                    Ok(v) => v,
                    Err(e) => {
                        param_err = Some(e);
                        break;
                    }
                }
            } else {
                Value::Undef
            };
            self.set_var(param.name.clone(), val, false);
        }
        let res = if let Some(e) = param_err {
            Err(e)
        } else {
            self.eval_expr(&lit.body)
        };
        self.scopes = saved_scopes;
        self.leave_call();
        res
    }

    fn eval_func_call(&mut self, name: &str, args: &[Arg]) -> ScadResult<Value> {
        self.enter_call()?;
        let res = self.eval_func_call_inner(name, args);
        self.leave_call();
        res
    }

    fn eval_func_call_inner(&mut self, name: &str, args: &[Arg]) -> ScadResult<Value> {
        let (pos, named) = self.eval_args(args)?;

        // Resolve innermost lexical binding first so local parameters/variables holding closures
        // properly shadow outer `function` definitions of the same name.
        let mut resolved_func: Option<UserFunction> = None;
        let mut resolved_lit: Option<Arc<FunctionLiteralVal>> = None;
        for frame in self.scopes.iter().rev() {
            if let Some(Value::Function(lit)) = frame.vars.get(name) {
                resolved_lit = Some(Arc::clone(lit));
                break;
            }
            if let Some(func) = frame.funcs.get(name) {
                resolved_func = Some(func.clone());
                break;
            }
        }

        if let Some(lit) = resolved_lit {
            return self.call_function_literal(&lit, &pos, &named);
        }

        if let Some(func) = resolved_func {
            let pushed_lib = if let Some(ref lib_env) = func.lib_env {
                self.scopes.push((**lib_env).clone());
                true
            } else {
                false
            };
            self.push_scope();
            let mut param_err = None;
            for (i, param) in func.params.iter().enumerate() {
                let val = if let Some(v) = named.get(&param.name) {
                    v.clone()
                } else if let Some(v) = pos.get(i) {
                    v.clone()
                } else if let Some(ref def_expr) = param.default {
                    match self.eval_expr(def_expr) {
                        Ok(v) => v,
                        Err(e) => {
                            param_err = Some(e);
                            break;
                        }
                    }
                } else {
                    Value::Undef
                };
                self.set_var(param.name.clone(), val, false);
            }
            let res = if let Some(e) = param_err {
                Err(e)
            } else {
                self.eval_expr(&func.body)
            };
            self.scopes.pop();
            if pushed_lib {
                self.scopes.pop();
            }
            return res;
        }

        // OpenSCAD built-in functions (angles in DEGREES!)
        let arg0 = pos.first();
        let arg1 = pos.get(1);
        let arg2 = pos.get(2);
        let arg3 = pos.get(3);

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
            "cross" => match (arg0, arg1) {
                (Some(Value::Vector(a)), Some(Value::Vector(b)))
                    if a.len() == 3 && b.len() == 3 =>
                {
                    if let (Some(ax), Some(ay), Some(az), Some(bx), Some(by), Some(bz)) = (
                        a.first().and_then(Value::as_num),
                        a.get(1).and_then(Value::as_num),
                        a.get(2).and_then(Value::as_num),
                        b.first().and_then(Value::as_num),
                        b.get(1).and_then(Value::as_num),
                        b.get(2).and_then(Value::as_num),
                    ) {
                        let c = Vec3(ax, ay, az).cross(Vec3(bx, by, bz));
                        Value::Vector(vec![
                            Value::Number(c.0),
                            Value::Number(c.1),
                            Value::Number(c.2),
                        ])
                    } else {
                        Value::Undef
                    }
                }
                (Some(Value::Vector(a)), Some(Value::Vector(b)))
                    if a.len() == 2 && b.len() == 2 =>
                {
                    if let (Some(ax), Some(ay), Some(bx), Some(by)) = (
                        a.first().and_then(Value::as_num),
                        a.get(1).and_then(Value::as_num),
                        b.first().and_then(Value::as_num),
                        b.get(1).and_then(Value::as_num),
                    ) {
                        Value::Number(ax * by - ay * bx)
                    } else {
                        Value::Undef
                    }
                }
                _ => Value::Undef,
            },
            "lookup" => eval_lookup(arg0, arg1),
            "search" => {
                let num_ret = named
                    .get("num_returns_per_match")
                    .or(arg2)
                    .and_then(Value::as_num)
                    .map_or(1usize, |n| n.max(0.0).round() as usize);
                let idx_col = named
                    .get("index_col_num")
                    .or(arg3)
                    .and_then(Value::as_num)
                    .map_or(0usize, |n| n.max(0.0).round() as usize);
                eval_search(arg0, arg1, num_ret, idx_col)
            }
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
            "chr" => {
                let mut out = String::new();
                for v in &pos {
                    append_chr(&mut out, v);
                }
                Value::String(out)
            }
            "ord" => match arg0 {
                Some(Value::String(s)) => s
                    .chars()
                    .next()
                    .map_or(Value::Undef, |c| Value::Number(u32::from(c) as f64)),
                _ => Value::Undef,
            },
            "is_undef" => Value::Bool(matches!(arg0, Some(Value::Undef) | None)),
            "is_bool" => Value::Bool(matches!(arg0, Some(Value::Bool(_)))),
            "is_num" => Value::Bool(matches!(arg0, Some(Value::Number(n)) if !n.is_nan())),
            "is_string" => Value::Bool(matches!(arg0, Some(Value::String(_)))),
            "is_list" => Value::Bool(matches!(arg0, Some(Value::Vector(_)))),
            "is_function" => Value::Bool(matches!(arg0, Some(Value::Function(_)))),
            "is_object" => Value::Bool(matches!(arg0, Some(Value::Object(_)))),
            "parent_module" => match arg0.and_then(Value::as_num) {
                Some(n) if n >= 0.0 => {
                    let idx = n.trunc() as usize;
                    let len = self.module_stack.len();
                    if idx < len {
                        self.module_stack
                            .get(len - 1 - idx)
                            .cloned()
                            .map_or(Value::Undef, Value::String)
                    } else {
                        Value::Undef
                    }
                }
                _ => Value::Undef,
            },
            "textmetrics" => {
                let (fn_val, fa, fs) = self.special_fn_fa_fs(&named);
                let text_str = named
                    .get("text")
                    .or(arg0)
                    .map(Value::to_display_string)
                    .unwrap_or_default();
                let size = named
                    .get("size")
                    .or(arg1)
                    .and_then(Value::as_num)
                    .unwrap_or(10.0);
                let font = named
                    .get("font")
                    .or(arg2)
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let halign = named
                    .get("halign")
                    .or(arg3)
                    .and_then(Value::as_str)
                    .unwrap_or("left");
                let valign = named
                    .get("valign")
                    .or_else(|| pos.get(4))
                    .and_then(Value::as_str)
                    .unwrap_or("baseline");
                let spacing = named
                    .get("spacing")
                    .or_else(|| pos.get(5))
                    .and_then(Value::as_num)
                    .unwrap_or(1.0);
                let direction = named
                    .get("direction")
                    .or_else(|| pos.get(6))
                    .and_then(Value::as_str)
                    .unwrap_or("ltr");

                let params = TextParams {
                    text: &text_str,
                    size,
                    font,
                    halign,
                    valign,
                    spacing,
                    direction,
                    fn_val,
                    fa,
                    fs,
                };
                let tm = measure_text_2d(&params)?;
                let mut obj = BTreeMap::new();
                obj.insert(
                    "position".to_string(),
                    Value::Vector(vec![
                        Value::Number(tm.position[0]),
                        Value::Number(tm.position[1]),
                    ]),
                );
                obj.insert(
                    "size".to_string(),
                    Value::Vector(vec![Value::Number(tm.size[0]), Value::Number(tm.size[1])]),
                );
                obj.insert("ascent".to_string(), Value::Number(tm.ascent));
                obj.insert("descent".to_string(), Value::Number(tm.descent));
                obj.insert(
                    "offset".to_string(),
                    Value::Vector(vec![
                        Value::Number(tm.offset[0]),
                        Value::Number(tm.offset[1]),
                    ]),
                );
                obj.insert(
                    "advance".to_string(),
                    Value::Vector(vec![
                        Value::Number(tm.advance[0]),
                        Value::Number(tm.advance[1]),
                    ]),
                );
                Value::Object(obj)
            }
            "version" => Value::Vector(vec![
                Value::Number(2021.0),
                Value::Number(1.0),
                Value::Number(0.0),
            ]),
            "version_num" => Value::Number(20210100.0),
            "rands" => {
                let min_v = named
                    .get("min_value")
                    .or(arg0)
                    .and_then(Value::as_num)
                    .unwrap_or(0.0);
                let max_v = named
                    .get("max_value")
                    .or(arg1)
                    .and_then(Value::as_num)
                    .unwrap_or(1.0);
                let count_f = named
                    .get("value_count")
                    .or(arg2)
                    .and_then(Value::as_num)
                    .unwrap_or(0.0);
                let seed_opt = named.get("seed_value").or(arg3).and_then(Value::as_num);
                eval_rands(min_v, max_v, count_f, seed_opt)?
            }
            _ => Value::Undef,
        };
        Ok(val)
    }
}

fn collect_user_module_children(stmts: &[Stmt], out: &mut Vec<Stmt>) {
    for s in stmts {
        match s {
            Stmt::Empty
            | Stmt::Assign { .. }
            | Stmt::FunctionDef { .. }
            | Stmt::ModuleDef { .. }
            | Stmt::Use(_) => {}
            Stmt::ModuleCall { modifiers, .. } if modifiers.contains(&Modifier::Disable) => {}
            Stmt::Block(inner) => {
                let has_inner_defs = inner.iter().any(|st| {
                    matches!(
                        st,
                        Stmt::Assign { .. } | Stmt::FunctionDef { .. } | Stmt::ModuleDef { .. }
                    )
                });
                if has_inner_defs {
                    out.push(s.clone());
                } else {
                    collect_user_module_children(inner, out);
                }
            }
            other => out.push(other.clone()),
        }
    }
}

fn eval_rands(min_v: f64, max_v: f64, count_f: f64, seed_opt: Option<f64>) -> ScadResult<Value> {
    if !min_v.is_finite() || !max_v.is_finite() || !count_f.is_finite() || count_f <= 0.0 {
        return Ok(Value::Vector(Vec::new()));
    }
    let count = count_f.floor() as usize;
    if count > MAX_LOOP_ITERS {
        return Err(ScadError::LimitExceeded(
            "rands() value_count exceeds iteration limit".to_string(),
        ));
    }
    let (lo, hi) = if min_v <= max_v {
        (min_v, max_v)
    } else {
        (max_v, min_v)
    };
    let seed: u32 = match seed_opt {
        Some(s) if s.is_finite() => (s as i64) as u32,
        _ => 0x5EED_CAFE,
    };
    let mut rng = Mt19937::new(seed);
    let mut out = Vec::with_capacity(count);
    let span = hi - lo;
    for _ in 0..count {
        if span == 0.0 {
            out.push(Value::Number(lo));
        } else {
            let u = rng.next_canonical_f64();
            out.push(Value::Number(lo + u * span));
        }
    }
    Ok(Value::Vector(out))
}

/// Pure-Rust MT19937 matching C++ `std::mt19937` + `std::uniform_real_distribution<double>`.
struct Mt19937 {
    mt: [u32; 624],
    idx: usize,
}

impl Mt19937 {
    fn new(seed: u32) -> Self {
        let mut mt = [0u32; 624];
        mt[0] = seed;
        for i in 1..624 {
            let prev = mt[i - 1];
            mt[i] = 1_812_433_253u32
                .wrapping_mul(prev ^ (prev >> 30))
                .wrapping_add(i as u32);
        }
        Self { mt, idx: 624 }
    }

    fn twist(&mut self) {
        for i in 0..624 {
            let y = (self.mt[i] & 0x8000_0000) | (self.mt[(i + 1) % 624] & 0x7FFF_FFFF);
            let mag = if (y & 1) != 0 { 0x9908_B0DF } else { 0 };
            self.mt[i] = self.mt[(i + 397) % 624] ^ (y >> 1) ^ mag;
        }
        self.idx = 0;
    }

    fn next_u32(&mut self) -> u32 {
        if self.idx >= 624 {
            self.twist();
        }
        let mut y = self.mt[self.idx];
        self.idx += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9D2C_5680;
        y ^= (y << 15) & 0xEFC6_0000;
        y ^= y >> 18;
        y
    }

    /// Matches libstdc++ `std::generate_canonical<double, 53>` (2x 32-bit draws / 2^64).
    fn next_canonical_f64(&mut self) -> f64 {
        let u0 = f64::from(self.next_u32());
        let u1 = f64::from(self.next_u32());
        ((u0 + u1 * 4_294_967_296.0) / 18_446_744_073_709_551_616.0).clamp(0.0, 1.0 - f64::EPSILON)
    }
}

fn parse_scad_color(c_val: Option<&Value>, alpha_override: Option<f64>) -> Option<[u8; 4]> {
    let clamp_byte = |f: f64| -> u8 { (f.clamp(0.0, 1.0) * 255.0).round() as u8 };
    let mut rgba = match c_val? {
        Value::Vector(v) => {
            let r = v.first().and_then(Value::as_num)?;
            let g = v.get(1).and_then(Value::as_num)?;
            let b = v.get(2).and_then(Value::as_num)?;
            let a = v.get(3).and_then(Value::as_num).unwrap_or(1.0);
            [clamp_byte(r), clamp_byte(g), clamp_byte(b), clamp_byte(a)]
        }
        Value::String(s) => parse_color_string(s)?,
        _ => return None,
    };
    if let Some(a) = alpha_override {
        rgba[3] = clamp_byte(a);
    }
    Some(rgba)
}

fn parse_color_string(raw: &str) -> Option<[u8; 4]> {
    let trimmed = raw.trim();
    if let Some(hex) = trimmed.strip_prefix('#') {
        let bytes = hex.as_bytes();
        let hex_digit = |b: u8| -> Option<u8> {
            match b {
                b'0'..=b'9' => Some(b - b'0'),
                b'a'..=b'f' => Some(b - b'a' + 10),
                b'A'..=b'F' => Some(b - b'A' + 10),
                _ => None,
            }
        };
        return match bytes.len() {
            3 => {
                let r = hex_digit(*bytes.first()?)? * 17;
                let g = hex_digit(*bytes.get(1)?)? * 17;
                let b = hex_digit(*bytes.get(2)?)? * 17;
                Some([r, g, b, 255])
            }
            4 => {
                let r = hex_digit(*bytes.first()?)? * 17;
                let g = hex_digit(*bytes.get(1)?)? * 17;
                let b = hex_digit(*bytes.get(2)?)? * 17;
                let a = hex_digit(*bytes.get(3)?)? * 17;
                Some([r, g, b, a])
            }
            6 => {
                let r = (hex_digit(*bytes.first()?)? << 4) | hex_digit(*bytes.get(1)?)?;
                let g = (hex_digit(*bytes.get(2)?)? << 4) | hex_digit(*bytes.get(3)?)?;
                let b = (hex_digit(*bytes.get(4)?)? << 4) | hex_digit(*bytes.get(5)?)?;
                Some([r, g, b, 255])
            }
            8 => {
                let r = (hex_digit(*bytes.first()?)? << 4) | hex_digit(*bytes.get(1)?)?;
                let g = (hex_digit(*bytes.get(2)?)? << 4) | hex_digit(*bytes.get(3)?)?;
                let b = (hex_digit(*bytes.get(4)?)? << 4) | hex_digit(*bytes.get(5)?)?;
                let a = (hex_digit(*bytes.get(6)?)? << 4) | hex_digit(*bytes.get(7)?)?;
                Some([r, g, b, a])
            }
            _ => None,
        };
    }

    let key = trimmed.to_ascii_lowercase();
    let rgb = match key.as_str() {
        "red" => [255, 0, 0],
        "green" => [0, 128, 0],
        "lime" => [0, 255, 0],
        "blue" => [0, 0, 255],
        "yellow" => [255, 255, 0],
        "cyan" | "aqua" => [0, 255, 255],
        "magenta" | "fuchsia" => [255, 0, 255],
        "white" => [255, 255, 255],
        "black" => [0, 0, 0],
        "gray" | "grey" => [128, 128, 128],
        "silver" => [192, 192, 192],
        "lightgray" | "lightgrey" => [211, 211, 211],
        "darkgray" | "darkgrey" => [169, 169, 169],
        "dimgray" | "dimgrey" => [105, 105, 105],
        "orange" => [255, 165, 0],
        "darkorange" => [255, 140, 0],
        "orangered" => [255, 69, 0],
        "gold" => [255, 215, 0],
        "purple" => [128, 0, 128],
        "indigo" => [75, 0, 130],
        "violet" => [238, 130, 238],
        "pink" => [255, 192, 203],
        "hotpink" => [255, 105, 180],
        "brown" => [165, 42, 42],
        "maroon" => [128, 0, 0],
        "navy" => [0, 0, 128],
        "teal" => [0, 128, 128],
        "olive" => [128, 128, 0],
        "coral" => [255, 127, 80],
        "crimson" => [220, 20, 60],
        "salmon" => [250, 128, 114],
        "tomato" => [255, 99, 71],
        "skyblue" => [135, 206, 235],
        "steelblue" => [70, 130, 180],
        "royalblue" => [65, 105, 225],
        "dodgerblue" => [30, 144, 255],
        "midnightblue" => [25, 25, 112],
        "lightblue" => [173, 216, 230],
        "darkblue" => [0, 0, 139],
        "lightgreen" => [144, 238, 144],
        "darkgreen" => [0, 100, 0],
        "forestgreen" => [34, 139, 34],
        "seagreen" => [46, 139, 87],
        "mediumseagreen" => [60, 179, 113],
        "springgreen" => [0, 255, 127],
        "darkred" => [139, 0, 0],
        "firebrick" => [178, 34, 34],
        "chocolate" => [210, 105, 30],
        "sienna" => [160, 82, 45],
        "peru" => [205, 133, 63],
        "tan" => [210, 180, 140],
        "wheat" => [245, 222, 179],
        "khaki" => [240, 230, 140],
        "goldenrod" => [218, 165, 32],
        "ivory" => [255, 255, 240],
        "lavender" => [230, 230, 250],
        "plum" => [221, 160, 221],
        "turquoise" => [64, 224, 208],
        "slategray" | "slategrey" => [112, 128, 144],
        _ => return None,
    };
    Some([rgb[0], rgb[1], rgb[2], 255])
}

fn append_chr(out: &mut String, val: &Value) {
    match val {
        Value::Number(n) if n.is_finite() && *n >= 0.0 => {
            if let Some(c) = char::from_u32(n.trunc() as u32) {
                out.push(c);
            }
        }
        Value::Vector(list) => {
            for item in list {
                append_chr(out, item);
            }
        }
        _ => {}
    }
}

fn eval_lookup(key_val: Option<&Value>, table_val: Option<&Value>) -> Value {
    let (Some(key), Some(Value::Vector(rows))) = (key_val.and_then(Value::as_num), table_val)
    else {
        return Value::Undef;
    };
    let mut pairs: Vec<(f64, f64)> = Vec::new();
    for row in rows {
        if let Some(v) = row.as_vec() {
            if let (Some(k), Some(val)) = (
                v.first().and_then(Value::as_num),
                v.get(1).and_then(Value::as_num),
            ) {
                pairs.push((k, val));
            }
        }
    }
    if pairs.is_empty() {
        return Value::Undef;
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));

    let Some(&(first_k, first_v)) = pairs.first() else {
        return Value::Undef;
    };
    if key <= first_k {
        return Value::Number(first_v);
    }
    let Some(&(last_k, last_v)) = pairs.last() else {
        return Value::Undef;
    };
    if key >= last_k {
        return Value::Number(last_v);
    }

    for w in pairs.windows(2) {
        if let (Some(&(k0, v0)), Some(&(k1, v1))) = (w.first(), w.get(1)) {
            if key >= k0 && key <= k1 {
                let span = k1 - k0;
                if span.abs() < 1e-15 {
                    return Value::Number(v0);
                }
                let t = (key - k0) / span;
                return Value::Number(v0 + (v1 - v0) * t);
            }
        }
    }
    Value::Number(last_v)
}

fn eval_search(
    match_val: Option<&Value>,
    haystack: Option<&Value>,
    num_returns: usize,
    index_col: usize,
) -> Value {
    let (Some(mv), Some(hay)) = (match_val, haystack) else {
        return Value::Vector(Vec::new());
    };

    let find_matches = |needle: &Value| -> Vec<usize> {
        let mut hits = Vec::new();
        match hay {
            Value::String(s) => {
                if let Value::String(ns) = needle {
                    if let Some(nc) = ns.chars().next() {
                        for (idx, ch) in s.chars().enumerate() {
                            if ch == nc {
                                hits.push(idx);
                                if num_returns > 0 && hits.len() >= num_returns {
                                    break;
                                }
                            }
                        }
                    }
                }
            }
            Value::Vector(list) => {
                for (idx, item) in list.iter().enumerate() {
                    let target = match item {
                        Value::Vector(sub) => {
                            let Some(col) = sub.get(index_col) else {
                                continue;
                            };
                            col
                        }
                        other => {
                            if index_col > 0 {
                                continue;
                            }
                            other
                        }
                    };
                    if values_equal(needle, target) {
                        hits.push(idx);
                        if num_returns > 0 && hits.len() >= num_returns {
                            break;
                        }
                    }
                }
            }
            _ => {}
        }
        hits
    };

    match mv {
        Value::String(s) => {
            if let Value::Vector(list) = hay {
                let valid_table = list
                    .iter()
                    .all(|item| matches!(item, Value::Vector(sub) if sub.len() > index_col));
                if !valid_table {
                    return Value::Vector(Vec::new());
                }
            }
            let mut out = Vec::new();
            for ch in s.chars() {
                let needle = Value::String(ch.to_string());
                let hits = find_matches(&needle);
                if num_returns == 1 {
                    if let Some(&first) = hits.first() {
                        out.push(Value::Number(first as f64));
                    }
                } else {
                    out.push(Value::Vector(
                        hits.into_iter().map(|i| Value::Number(i as f64)).collect(),
                    ));
                }
            }
            Value::Vector(out)
        }
        Value::Vector(needles) => {
            let mut out = Vec::new();
            for needle in needles {
                let hits = find_matches(needle);
                if num_returns == 1 {
                    if let Some(&first) = hits.first() {
                        out.push(Value::Number(first as f64));
                    } else {
                        out.push(Value::Vector(Vec::new()));
                    }
                } else {
                    out.push(Value::Vector(
                        hits.into_iter().map(|i| Value::Number(i as f64)).collect(),
                    ));
                }
            }
            Value::Vector(out)
        }
        scalar => {
            let hits = find_matches(scalar);
            Value::Vector(hits.into_iter().map(|i| Value::Number(i as f64)).collect())
        }
    }
}

/// Resolve `raw_rel` relative to `cur_sub` inside a virtual/project root without allowing
/// any `..` traversal above root. Returns `None` if the path escapes the project root.
fn confine_relative_path(cur_sub: &Path, raw_rel: &str) -> Option<PathBuf> {
    let mut stack: Vec<String> = Vec::new();
    for seg in cur_sub.to_string_lossy().split(['/', '\\']) {
        if seg.is_empty() || seg == "." {
            continue;
        }
        if seg == ".." {
            stack.pop()?;
        } else {
            stack.push(seg.to_string());
        }
    }
    for seg in raw_rel.split(['/', '\\']) {
        if seg.is_empty() || seg == "." {
            continue;
        }
        if seg == ".." {
            stack.pop()?;
        } else {
            stack.push(seg.to_string());
        }
    }
    if stack.is_empty() {
        return None;
    }
    let mut out = PathBuf::new();
    for seg in stack {
        out.push(seg);
    }
    Some(out)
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
            _ => match (lhs.as_str(), rhs.as_str()) {
                (Some(a), Some(b)) => a < b,
                _ => false,
            },
        })),
        BinOp::Le => Ok(Value::Bool(match (lhs.as_num(), rhs.as_num()) {
            (Some(a), Some(b)) => a <= b,
            _ => match (lhs.as_str(), rhs.as_str()) {
                (Some(a), Some(b)) => a <= b,
                _ => false,
            },
        })),
        BinOp::Gt => Ok(Value::Bool(match (lhs.as_num(), rhs.as_num()) {
            (Some(a), Some(b)) => a > b,
            _ => match (lhs.as_str(), rhs.as_str()) {
                (Some(a), Some(b)) => a > b,
                _ => false,
            },
        })),
        BinOp::Ge => Ok(Value::Bool(match (lhs.as_num(), rhs.as_num()) {
            (Some(a), Some(b)) => a >= b,
            _ => match (lhs.as_str(), rhs.as_str()) {
                (Some(a), Some(b)) => a >= b,
                _ => false,
            },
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
        (Value::Object(x), Value::Object(y)) => {
            x.len() == y.len()
                && x.iter()
                    .zip(y.iter())
                    .all(|((kx, vx), (ky, vy))| kx == ky && values_equal(vx, vy))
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

/// Parse and evaluate an OpenSCAD `.scad` script into its raw unoptimized [`CsgNode`] 3D
/// scene graph (before [`optimize_csg_tree`]) for optimizer equivalence proofs and benchmarks.
pub fn compile_scad_raw_csg(src: &str, opts: &CompileOptions) -> ScadResult<CsgNode> {
    let stmts = parse_program(src)?;
    let mut eval = Evaluator::new(opts)?;
    let nodes = eval.eval_stmt_list(&stmts, true)?;
    let mut solids = Vec::new();
    for n in nodes {
        if let GeomNode::Solid(node) = n {
            if !node.is_empty() {
                solids.push(node);
            }
        }
    }
    Ok(match solids.len() {
        0 => CsgNode::Empty,
        1 => solids.into_iter().next().unwrap_or(CsgNode::Empty),
        _ => CsgNode::Union(solids),
    })
}

/// Compile an OpenSCAD `.scad` script into full [`CompileOutput`] (3D mesh, 2D geometry, echoes,
/// preserved multi-material color groups, and CSG scene-graph optimization diagnostics).
pub fn compile_scad_full(src: &str, opts: &CompileOptions) -> ScadResult<CompileOutput> {
    let stmts = parse_program(src)?;
    let mut eval = Evaluator::new(opts)?;
    let nodes = eval.eval_stmt_list(&stmts, true)?;
    let mut solids = Vec::new();
    let mut geom2d = Geometry2D::empty();
    for n in nodes {
        match n {
            GeomNode::Solid(node) => {
                if !node.is_empty() {
                    solids.push(node);
                }
            }
            GeomNode::Shape2D(g) => geom2d.extend(g),
        }
    }
    let raw_root = match solids.len() {
        0 => CsgNode::Empty,
        1 => solids.into_iter().next().unwrap_or(CsgNode::Empty),
        _ => CsgNode::Union(solids),
    };
    let (opt_root, root_stats) = optimize_csg_tree_owned(raw_root);
    eval.opt_stats.merge(&root_stats);
    let (mesh, color_groups) = eval_csg_tree_with_color_groups_owned(opt_root);
    let dependencies = eval
        .dependencies
        .lock()
        .map(|g| g.clone())
        .unwrap_or_default();
    Ok(CompileOutput {
        mesh,
        geometry_2d: geom2d,
        echoes: eval.echoes,
        dependencies,
        color_groups,
        csg_opt_stats: eval.opt_stats,
    })
}

/// Compile an OpenSCAD `.scad` file from disk, resolving `include`/`use`/`import` relative to it.
pub fn compile_scad_file(
    path: &Path,
    defines: &BTreeMap<String, String>,
) -> ScadResult<CompileOutput> {
    let src = std::fs::read_to_string(path)
        .map_err(|e| ScadError::ExportError(format!("failed to read '{}': {e}", path.display())))?;
    let base_dir = match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => Some(p.to_path_buf()),
        _ => Some(PathBuf::from(".")),
    };
    let opts = CompileOptions {
        defines: defines.clone(),
        ordered_defines: Vec::new(),
        base_dir,
        virtual_files: BTreeMap::new(),
    };
    let mut out = compile_scad_full(&src, &opts)?;
    let root_dep = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    out.dependencies.insert(root_dep);
    Ok(out)
}

/// Compile an OpenSCAD `.scad` file from disk with ordered `-D` variable overrides.
pub fn compile_scad_file_ordered(
    path: &Path,
    ordered_defines: &[(String, String)],
) -> ScadResult<CompileOutput> {
    let src = std::fs::read_to_string(path)
        .map_err(|e| ScadError::ExportError(format!("failed to read '{}': {e}", path.display())))?;
    let base_dir = match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => Some(p.to_path_buf()),
        _ => Some(PathBuf::from(".")),
    };
    let opts = CompileOptions {
        defines: BTreeMap::new(),
        ordered_defines: ordered_defines.to_vec(),
        base_dir,
        virtual_files: BTreeMap::new(),
    };
    let mut out = compile_scad_full(&src, &opts)?;
    let root_dep = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    out.dependencies.insert(root_dep);
    Ok(out)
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
    let opts = CompileOptions {
        defines: defines.clone(),
        ordered_defines: Vec::new(),
        base_dir: None,
        virtual_files: BTreeMap::new(),
    };
    Ok(compile_scad_full(src, &opts)?.mesh)
}

/// Evaluate a single `.scad` expression after executing the setup statements in `scad_prelude`.
pub fn eval_scad_expr(scad_prelude: &str, expr_src: &str) -> ScadResult<Value> {
    let stmts = parse_program(scad_prelude)?;
    let expr = parse_expression(expr_src)?;
    let mut eval = Evaluator::new(&CompileOptions::default())?;
    let _ = eval.eval_stmt_list(&stmts, true)?;
    eval.eval_expr(&expr)
}

/// Return `true` if `stmt` contains an inner `for` or `intersection_for` loop (e.g. 2D/3D grid).
fn stmt_has_nested_loop(stmt: &Stmt) -> bool {
    match stmt {
        Stmt::For { .. } | Stmt::IntersectionFor { .. } => true,
        Stmt::Block(stmts) => stmts.iter().any(stmt_has_nested_loop),
        Stmt::Let { body, .. } => stmt_has_nested_loop(body),
        Stmt::If {
            then_branch,
            else_branch,
            ..
        } => {
            stmt_has_nested_loop(then_branch)
                || else_branch.as_deref().is_some_and(stmt_has_nested_loop)
        }
        Stmt::ModuleCall { children, .. } => children.iter().any(stmt_has_nested_loop),
        _ => false,
    }
}

/// Heuristic indicating a statement is likely heavy enough to benefit from parallel evaluation.
fn stmt_is_heavy_parallel_candidate(stmt: &Stmt) -> bool {
    match stmt {
        Stmt::For { .. } | Stmt::IntersectionFor { .. } => true,
        Stmt::Block(stmts) => stmts.iter().any(stmt_is_heavy_parallel_candidate),
        Stmt::Let { body, .. } => stmt_is_heavy_parallel_candidate(body),
        Stmt::If {
            then_branch,
            else_branch,
            ..
        } => {
            stmt_is_heavy_parallel_candidate(then_branch)
                || else_branch
                    .as_deref()
                    .is_some_and(stmt_is_heavy_parallel_candidate)
        }
        Stmt::ModuleCall { name, children, .. } => {
            matches!(
                name.as_str(),
                "difference"
                    | "intersection"
                    | "union"
                    | "hull"
                    | "minkowski"
                    | "linear_extrude"
                    | "rotate_extrude"
                    | "roof"
                    | "offset"
                    | "projection"
                    | "text"
                    | "surface"
                    | "import"
            ) || !matches!(
                name.as_str(),
                "cube"
                    | "sphere"
                    | "cylinder"
                    | "polyhedron"
                    | "square"
                    | "circle"
                    | "polygon"
                    | "translate"
                    | "rotate"
                    | "scale"
                    | "resize"
                    | "mirror"
                    | "multmatrix"
                    | "color"
                    | "render"
                    | "group"
                    | "echo"
                    | "assert"
                    | "children"
            ) || children.iter().any(stmt_is_heavy_parallel_candidate)
        }
        _ => false,
    }
}
