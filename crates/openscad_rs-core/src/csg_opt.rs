use crate::csg::{csg_difference_many, csg_intersection_many, csg_union_many};
use crate::math::{Aabb, Mat4, Vec3};
use crate::mesh::TriangleMesh;
use crate::primitives::{make_box, make_cylinder_full, make_sphere};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Conservative spatial safety epsilon for AABB disjointness pruning (mm).
const PRUNE_EPS: f64 = 1e-4;
/// Tolerance for eliminating no-op identity affine transforms.
const IDENTITY_EPS: f64 = 1e-12;
/// Tolerance below which `|det3(mat)|` denotes a degenerate zero-volume affine map.
const SINGULAR_DET_EPS: f64 = 1e-15;
/// Parallel evaluation threshold for large CSG union lists.
const PARALLEL_UNION_EVAL_THRESHOLD: usize = 32;

/// Lazy 3D leaf primitive inside a [`CsgNode`] scene graph.
///
/// Storing parametric descriptors for `cube`, `sphere`, and `cylinder` lets the optimizer
/// compute exact conservative AABBs and prune disjoint subtrees **before** tessellation or
/// boolean execution.
#[derive(Debug, Clone)]
pub enum CsgPrimitive {
    Box {
        size: Vec3,
        center: bool,
    },
    Sphere {
        radius: f64,
        fragments: usize,
    },
    Cylinder {
        h: f64,
        r1: f64,
        r2: f64,
        center: bool,
        fragments: usize,
    },
    /// Already-materialized mesh (from `linear_extrude`, `rotate_extrude`, `polyhedron`,
    /// `hull`, `minkowski`, `roof`, `surface`, `import`, etc.) paired with its cached AABB.
    Mesh {
        mesh: TriangleMesh,
        aabb: Aabb,
    },
}

impl CsgPrimitive {
    /// Wrap a pre-built [`TriangleMesh`] as a lazy primitive leaf with a cached AABB.
    pub fn from_mesh(mesh: TriangleMesh) -> Self {
        let aabb = mesh.aabb();
        Self::Mesh { mesh, aabb }
    }

    /// Return `true` when this primitive is empty or geometrically degenerate (zero volume).
    pub fn is_empty(&self) -> bool {
        match self {
            Self::Box { size, .. } => {
                !size.is_finite() || size.0 <= 0.0 || size.1 <= 0.0 || size.2 <= 0.0
            }
            Self::Sphere { radius, .. } => !radius.is_finite() || *radius <= 0.0,
            Self::Cylinder { h, r1, r2, .. } => {
                !h.is_finite()
                    || !r1.is_finite()
                    || !r2.is_finite()
                    || *h <= 0.0
                    || *r1 < 0.0
                    || *r2 < 0.0
                    || (*r1 <= 1e-12 && *r2 <= 1e-12)
            }
            Self::Mesh { mesh, .. } => mesh.is_empty(),
        }
    }

    /// Compute a conservative local-space [`Aabb`] without tessellating parametric primitives.
    pub fn aabb(&self) -> Aabb {
        if self.is_empty() {
            return Aabb::empty();
        }
        match self {
            Self::Box { size, center } => {
                if *center {
                    let hx = size.0 * 0.5;
                    let hy = size.1 * 0.5;
                    let hz = size.2 * 0.5;
                    Aabb {
                        min: [-hx, -hy, -hz],
                        max: [hx, hy, hz],
                    }
                } else {
                    Aabb {
                        min: [0.0, 0.0, 0.0],
                        max: [size.0, size.1, size.2],
                    }
                }
            }
            Self::Sphere { radius, .. } => Aabb {
                min: [-*radius, -*radius, -*radius],
                max: [*radius, *radius, *radius],
            },
            Self::Cylinder {
                h, r1, r2, center, ..
            } => {
                let r_max = r1.max(*r2).max(0.0);
                let z0 = if *center { -*h * 0.5 } else { 0.0 };
                let z1 = z0 + *h;
                Aabb {
                    min: [-r_max, -r_max, z0],
                    max: [r_max, r_max, z1],
                }
            }
            Self::Mesh { aabb, .. } => *aabb,
        }
    }

    /// Consume this primitive and return its concrete [`TriangleMesh`] with zero cloning for `Mesh`.
    pub fn into_mesh(self) -> TriangleMesh {
        if self.is_empty() {
            return TriangleMesh::empty();
        }
        match self {
            Self::Box { size, center } => make_box(size.0, size.1, size.2, center),
            Self::Sphere { radius, fragments } => make_sphere(radius, fragments),
            Self::Cylinder {
                h,
                r1,
                r2,
                center,
                fragments,
            } => make_cylinder_full(h, r1, r2, center, fragments),
            Self::Mesh { mesh, .. } => mesh,
        }
    }

    /// Tessellate or clone this primitive into a concrete [`TriangleMesh`].
    pub fn materialize(&self) -> TriangleMesh {
        if self.is_empty() {
            return TriangleMesh::empty();
        }
        match self {
            Self::Box { size, center } => make_box(size.0, size.1, size.2, *center),
            Self::Sphere { radius, fragments } => make_sphere(*radius, *fragments),
            Self::Cylinder {
                h,
                r1,
                r2,
                center,
                fragments,
            } => make_cylinder_full(*h, *r1, *r2, *center, *fragments),
            Self::Mesh { mesh, .. } => mesh.clone(),
        }
    }
}

/// Declarative 3D CSG scene-graph node built before optimization and mesh boolean evaluation.
#[derive(Debug, Clone)]
pub enum CsgNode {
    Empty,
    Primitive(CsgPrimitive),
    Transform {
        mat: Mat4,
        child: Box<CsgNode>,
    },
    Color {
        rgba: [u8; 4],
        child: Box<CsgNode>,
    },
    Union(Vec<CsgNode>),
    Difference {
        base: Box<CsgNode>,
        subtractors: Vec<CsgNode>,
    },
    Intersection(Vec<CsgNode>),
}

impl CsgNode {
    /// Construct a leaf node from a pre-built [`TriangleMesh`] (returns `Empty` if empty).
    pub fn from_mesh(mesh: TriangleMesh) -> Self {
        if mesh.is_empty() {
            Self::Empty
        } else {
            Self::Primitive(CsgPrimitive::from_mesh(mesh))
        }
    }

    /// Construct a box primitive leaf.
    pub fn prim_box(sx: f64, sy: f64, sz: f64, center: bool) -> Self {
        let p = CsgPrimitive::Box {
            size: Vec3(sx, sy, sz),
            center,
        };
        if p.is_empty() {
            Self::Empty
        } else {
            Self::Primitive(p)
        }
    }

    /// Construct a sphere primitive leaf.
    pub fn prim_sphere(radius: f64, fragments: usize) -> Self {
        let p = CsgPrimitive::Sphere { radius, fragments };
        if p.is_empty() {
            Self::Empty
        } else {
            Self::Primitive(p)
        }
    }

    /// Construct a cylinder/frustum/cone primitive leaf.
    pub fn prim_cylinder(h: f64, r1: f64, r2: f64, center: bool, fragments: usize) -> Self {
        let p = CsgPrimitive::Cylinder {
            h,
            r1,
            r2,
            center,
            fragments,
        };
        if p.is_empty() {
            Self::Empty
        } else {
            Self::Primitive(p)
        }
    }

    /// Wrap this node in an affine transformation node.
    pub fn with_transform(self, mat: Mat4) -> Self {
        Self::Transform {
            mat,
            child: Box::new(self),
        }
    }

    /// Wrap this node in a color material node.
    pub fn with_color(self, rgba: [u8; 4]) -> Self {
        Self::Color {
            rgba,
            child: Box::new(self),
        }
    }

    /// Return `true` if this node is structurally `Empty`.
    pub fn is_empty(&self) -> bool {
        match self {
            Self::Empty => true,
            Self::Primitive(p) => p.is_empty(),
            _ => false,
        }
    }

    /// Compute a mathematically conservative world-space [`Aabb`] for this subtree without
    /// evaluating any mesh booleans or tessellating parametric leaves.
    pub fn aabb(&self) -> Aabb {
        match self {
            Self::Empty => Aabb::empty(),
            Self::Primitive(p) => p.aabb(),
            Self::Transform { mat, child } => {
                if mat.is_singular(SINGULAR_DET_EPS) {
                    Aabb::empty()
                } else {
                    child.aabb().transform(mat)
                }
            }
            Self::Color { child, .. } => child.aabb(),
            Self::Union(children) => {
                let mut acc = Aabb::empty();
                for c in children {
                    acc.expand_aabb(&c.aabb());
                }
                acc
            }
            Self::Difference { base, .. } => base.aabb(),
            Self::Intersection(children) => {
                let Some(first) = children.first() else {
                    return Aabb::empty();
                };
                let mut acc = first.aabb();
                if acc.is_empty() {
                    return Aabb::empty();
                }
                for child in children.iter().skip(1) {
                    acc = acc.intersect_conservative(&child.aabb(), PRUNE_EPS);
                    if acc.is_empty() {
                        return Aabb::empty();
                    }
                }
                acc
            }
        }
    }

    /// Count total scene-graph nodes in this subtree.
    pub fn node_count(&self) -> usize {
        match self {
            Self::Empty | Self::Primitive(_) => 1,
            Self::Transform { child, .. } | Self::Color { child, .. } => 1 + child.node_count(),
            Self::Union(children) | Self::Intersection(children) => {
                1 + children.iter().map(Self::node_count).sum::<usize>()
            }
            Self::Difference { base, subtractors } => {
                1 + base.node_count() + subtractors.iter().map(Self::node_count).sum::<usize>()
            }
        }
    }
}

/// Deterministic diagnostics emitted by [`optimize_csg_tree`].
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
pub struct CsgOptStats {
    pub raw_node_count: usize,
    pub optimized_node_count: usize,
    pub transforms_folded: usize,
    pub identity_transforms_eliminated: usize,
    pub empty_subtrees_eliminated: usize,
    pub unions_flattened: usize,
    pub difference_subtractors_pruned: usize,
    pub intersections_short_circuited: usize,
    pub intersection_union_branches_pruned: usize,
    pub redundant_colors_eliminated: usize,
}

impl CsgOptStats {
    /// Merge nested optimization statistics into this accumulator.
    pub fn merge(&mut self, other: &Self) {
        self.raw_node_count = self.raw_node_count.saturating_add(other.raw_node_count);
        self.optimized_node_count = self
            .optimized_node_count
            .saturating_add(other.optimized_node_count);
        self.transforms_folded = self
            .transforms_folded
            .saturating_add(other.transforms_folded);
        self.identity_transforms_eliminated = self
            .identity_transforms_eliminated
            .saturating_add(other.identity_transforms_eliminated);
        self.empty_subtrees_eliminated = self
            .empty_subtrees_eliminated
            .saturating_add(other.empty_subtrees_eliminated);
        self.unions_flattened = self.unions_flattened.saturating_add(other.unions_flattened);
        self.difference_subtractors_pruned = self
            .difference_subtractors_pruned
            .saturating_add(other.difference_subtractors_pruned);
        self.intersections_short_circuited = self
            .intersections_short_circuited
            .saturating_add(other.intersections_short_circuited);
        self.intersection_union_branches_pruned = self
            .intersection_union_branches_pruned
            .saturating_add(other.intersection_union_branches_pruned);
        self.redundant_colors_eliminated = self
            .redundant_colors_eliminated
            .saturating_add(other.redundant_colors_eliminated);
    }

    /// Total number of optimization rewrites applied across all passes.
    pub fn total_optimizations(&self) -> usize {
        self.transforms_folded
            .saturating_add(self.identity_transforms_eliminated)
            .saturating_add(self.empty_subtrees_eliminated)
            .saturating_add(self.unions_flattened)
            .saturating_add(self.difference_subtractors_pruned)
            .saturating_add(self.intersections_short_circuited)
            .saturating_add(self.intersection_union_branches_pruned)
            .saturating_add(self.redundant_colors_eliminated)
    }
}

/// Optimize a [`CsgNode`] scene graph prior to mesh tessellation and boolean execution.
///
/// Rewrites applied (all provably volume-preserving with 0.000% geometric divergence):
/// 1. Consecutive affine transform folding (`M1 * M2`, including commuting across `Color`).
/// 2. Identity transform elimination (`|M - I| <= 1e-12`) & singular/zero-scale pruning.
/// 3. Empty/degenerate subtree elimination and nested `Union`/`Intersection` flattening.
/// 4. Disjoint world-AABB subtractor pruning inside `Difference` (including union-flattened
///    subtractors and recursive multi-body union bases).
/// 5. Disjoint / empty `Intersection` early-exit short-circuiting to `CsgNode::Empty`, plus
///    pruning disjoint `Union` branches inside an `Intersection`.
pub fn optimize_csg_tree(node: &CsgNode) -> (CsgNode, CsgOptStats) {
    optimize_csg_tree_owned(node.clone())
}

/// Optimize an owned [`CsgNode`] scene graph in-place without cloning embedded mesh leaves.
pub fn optimize_csg_tree_owned(node: CsgNode) -> (CsgNode, CsgOptStats) {
    let mut stats = CsgOptStats {
        raw_node_count: node.node_count(),
        ..CsgOptStats::default()
    };
    let optimized = optimize_node_owned(node, &mut stats);
    stats.optimized_node_count = optimized.node_count();
    (optimized, stats)
}

fn optimize_node_owned(node: CsgNode, stats: &mut CsgOptStats) -> CsgNode {
    match node {
        CsgNode::Empty => CsgNode::Empty,
        CsgNode::Primitive(p) => {
            if p.is_empty() {
                stats.empty_subtrees_eliminated += 1;
                CsgNode::Empty
            } else {
                CsgNode::Primitive(p)
            }
        }
        CsgNode::Color { rgba, child } => {
            let opt_child = optimize_node_owned(*child, stats);
            apply_color_opt(rgba, opt_child, stats)
        }
        CsgNode::Transform { mat, child } => {
            if mat.is_singular(SINGULAR_DET_EPS) {
                stats.empty_subtrees_eliminated += 1;
                return CsgNode::Empty;
            }
            let opt_child = optimize_node_owned(*child, stats);
            apply_transform_opt(mat, opt_child, stats)
        }
        CsgNode::Union(children) => {
            let mut flat = Vec::with_capacity(children.len());
            for child in children {
                let opt = optimize_node_owned(child, stats);
                match opt {
                    CsgNode::Empty => {
                        stats.empty_subtrees_eliminated += 1;
                    }
                    CsgNode::Union(nested) => {
                        stats.unions_flattened += 1;
                        flat.extend(nested);
                    }
                    other => flat.push(other),
                }
            }
            match flat.len() {
                0 => CsgNode::Empty,
                1 => flat.into_iter().next().unwrap_or(CsgNode::Empty),
                _ => CsgNode::Union(flat),
            }
        }
        CsgNode::Difference { base, subtractors } => {
            let opt_base = optimize_node_owned(*base, stats);
            if matches!(opt_base, CsgNode::Empty) {
                if !subtractors.is_empty() {
                    stats.empty_subtrees_eliminated += 1;
                    stats.difference_subtractors_pruned += subtractors.len();
                }
                return CsgNode::Empty;
            }

            let base_aabb = opt_base.aabb();
            if base_aabb.is_empty() {
                stats.empty_subtrees_eliminated += 1;
                stats.difference_subtractors_pruned += subtractors.len();
                return CsgNode::Empty;
            }

            let mut candidate_subs = Vec::with_capacity(subtractors.len());
            for sub in subtractors {
                let opt_sub = optimize_node_owned(sub, stats);
                flatten_subtractor_candidates(opt_sub, stats, &mut candidate_subs);
            }

            let mut kept_subs = Vec::with_capacity(candidate_subs.len());
            for sub in candidate_subs {
                if matches!(sub, CsgNode::Empty) {
                    stats.empty_subtrees_eliminated += 1;
                    continue;
                }
                let sub_aabb = sub.aabb();
                if sub_aabb.is_empty() {
                    stats.empty_subtrees_eliminated += 1;
                    continue;
                }
                if !node_aabb_overlaps(&opt_base, &base_aabb, &sub_aabb, PRUNE_EPS) {
                    stats.difference_subtractors_pruned += 1;
                    continue;
                }
                kept_subs.push(sub);
            }

            if kept_subs.is_empty() {
                opt_base
            } else {
                CsgNode::Difference {
                    base: Box::new(opt_base),
                    subtractors: kept_subs,
                }
            }
        }
        CsgNode::Intersection(children) => {
            if children.is_empty() {
                return CsgNode::Empty;
            }

            let mut flat = Vec::with_capacity(children.len());
            for child in children {
                let opt = optimize_node_owned(child, stats);
                match opt {
                    CsgNode::Empty => {
                        stats.intersections_short_circuited += 1;
                        stats.empty_subtrees_eliminated += 1;
                        return CsgNode::Empty;
                    }
                    CsgNode::Intersection(nested) => {
                        flat.extend(nested);
                    }
                    other => flat.push(other),
                }
            }

            if flat.is_empty() {
                return CsgNode::Empty;
            }
            if flat.len() == 1 {
                return flat.into_iter().next().unwrap_or(CsgNode::Empty);
            }

            // Compute running conservative AABB intersection across all operands.
            let mut running_aabb = match flat.first() {
                Some(first) => first.aabb(),
                None => return CsgNode::Empty,
            };
            if running_aabb.is_empty() {
                stats.intersections_short_circuited += 1;
                return CsgNode::Empty;
            }
            for child in flat.iter().skip(1) {
                let caabb = child.aabb();
                running_aabb = running_aabb.intersect_conservative(&caabb, PRUNE_EPS);
                if running_aabb.is_empty() {
                    stats.intersections_short_circuited += 1;
                    return CsgNode::Empty;
                }
            }

            // Prune any union branches inside intersection operands that miss `running_aabb`.
            let mut pruned_children = Vec::with_capacity(flat.len());
            for child in flat {
                let pruned = prune_union_against_aabb(child, &running_aabb, stats);
                if matches!(pruned, CsgNode::Empty) {
                    stats.intersections_short_circuited += 1;
                    return CsgNode::Empty;
                }
                // Re-tighten running_aabb after union pruning.
                let paabb = pruned.aabb();
                running_aabb = running_aabb.intersect_conservative(&paabb, PRUNE_EPS);
                if running_aabb.is_empty() {
                    stats.intersections_short_circuited += 1;
                    return CsgNode::Empty;
                }
                pruned_children.push(pruned);
            }

            if pruned_children.len() == 1 {
                pruned_children.into_iter().next().unwrap_or(CsgNode::Empty)
            } else {
                CsgNode::Intersection(pruned_children)
            }
        }
    }
}

fn apply_color_opt(rgba: [u8; 4], child: CsgNode, stats: &mut CsgOptStats) -> CsgNode {
    match child {
        CsgNode::Empty => {
            stats.empty_subtrees_eliminated += 1;
            CsgNode::Empty
        }
        // Inner color covers every triangle of `grand`, so outer color is strictly redundant.
        CsgNode::Color {
            rgba: inner_rgba,
            child: grand,
        } => {
            stats.redundant_colors_eliminated += 1;
            CsgNode::Color {
                rgba: inner_rgba,
                child: grand,
            }
        }
        other => CsgNode::Color {
            rgba,
            child: Box::new(other),
        },
    }
}

fn apply_transform_opt(mat: Mat4, child: CsgNode, stats: &mut CsgOptStats) -> CsgNode {
    if mat.is_singular(SINGULAR_DET_EPS) {
        stats.empty_subtrees_eliminated += 1;
        return CsgNode::Empty;
    }
    match child {
        CsgNode::Empty => {
            stats.empty_subtrees_eliminated += 1;
            CsgNode::Empty
        }
        CsgNode::Transform {
            mat: inner_mat,
            child: grand,
        } => {
            let folded = mat.mul(&inner_mat);
            stats.transforms_folded += 1;
            if folded.is_singular(SINGULAR_DET_EPS) {
                stats.empty_subtrees_eliminated += 1;
                CsgNode::Empty
            } else if folded.is_identity(IDENTITY_EPS) {
                stats.identity_transforms_eliminated += 1;
                *grand
            } else {
                CsgNode::Transform {
                    mat: folded,
                    child: grand,
                }
            }
        }
        // Commute affine transform past `Color` so adjacent transforms inside/outside `color()` fold.
        CsgNode::Color { rgba, child: inner } => {
            let pushed = apply_transform_opt(mat, *inner, stats);
            apply_color_opt(rgba, pushed, stats)
        }
        other => {
            if mat.is_identity(IDENTITY_EPS) {
                stats.identity_transforms_eliminated += 1;
                other
            } else {
                CsgNode::Transform {
                    mat,
                    child: Box::new(other),
                }
            }
        }
    }
}

/// Flatten `Union` subtractors (including through `Transform` / `Color`) so each individual
/// cutter gets its own tight world-AABB overlap test against the `Difference` base.
fn flatten_subtractor_candidates(node: CsgNode, stats: &mut CsgOptStats, out: &mut Vec<CsgNode>) {
    match node {
        CsgNode::Empty => {
            stats.empty_subtrees_eliminated += 1;
        }
        CsgNode::Union(items) => {
            stats.unions_flattened += 1;
            for item in items {
                flatten_subtractor_candidates(item, stats, out);
            }
        }
        CsgNode::Color { rgba, child } => match *child {
            CsgNode::Union(items) => {
                stats.unions_flattened += 1;
                for item in items {
                    let colored = apply_color_opt(rgba, item, stats);
                    flatten_subtractor_candidates(colored, stats, out);
                }
            }
            other => {
                out.push(CsgNode::Color {
                    rgba,
                    child: Box::new(other),
                });
            }
        },
        CsgNode::Transform { mat, child } => match *child {
            CsgNode::Union(items) => {
                stats.unions_flattened += 1;
                for item in items {
                    let transformed = apply_transform_opt(mat, item, stats);
                    flatten_subtractor_candidates(transformed, stats, out);
                }
            }
            other => {
                out.push(CsgNode::Transform {
                    mat,
                    child: Box::new(other),
                });
            }
        },
        other => out.push(other),
    }
}

/// Check whether `sub_aabb` conservatively overlaps `base`, descending into `Union`/`Color`
/// structures so cutouts falling inside empty space between base union limbs are pruned too.
fn node_aabb_overlaps(base: &CsgNode, base_aabb: &Aabb, sub_aabb: &Aabb, eps: f64) -> bool {
    if !base_aabb.overlaps(sub_aabb, eps) {
        return false;
    }
    match base {
        CsgNode::Empty => false,
        CsgNode::Color { child, .. } => node_aabb_overlaps(child, base_aabb, sub_aabb, eps),
        CsgNode::Union(children) => children.iter().any(|c| {
            let ca = c.aabb();
            node_aabb_overlaps(c, &ca, sub_aabb, eps)
        }),
        _ => true,
    }
}

/// Prune `Union` branches inside an `Intersection` operand that do not intersect `bound`.
fn prune_union_against_aabb(node: CsgNode, bound: &Aabb, stats: &mut CsgOptStats) -> CsgNode {
    match node {
        CsgNode::Union(children) => {
            let mut kept = Vec::with_capacity(children.len());
            for c in children {
                let ca = c.aabb();
                if ca.overlaps(bound, PRUNE_EPS) {
                    kept.push(c);
                } else {
                    stats.intersection_union_branches_pruned += 1;
                }
            }
            match kept.len() {
                0 => CsgNode::Empty,
                1 => kept.into_iter().next().unwrap_or(CsgNode::Empty),
                _ => CsgNode::Union(kept),
            }
        }
        CsgNode::Color { rgba, child } => {
            let inner = prune_union_against_aabb(*child, bound, stats);
            apply_color_opt(rgba, inner, stats)
        }
        other => other,
    }
}

/// Heuristic indicating whether evaluating a [`CsgNode`] subtree warrants Rayon parallelism.
fn node_is_heavy(node: &CsgNode) -> bool {
    match node {
        CsgNode::Difference { .. } | CsgNode::Intersection(_) => true,
        CsgNode::Union(children) => children.len() >= 4 || children.iter().any(node_is_heavy),
        CsgNode::Transform { child, .. } | CsgNode::Color { child, .. } => node_is_heavy(child),
        CsgNode::Primitive(CsgPrimitive::Mesh { mesh, .. }) => mesh.triangles.len() >= 128,
        CsgNode::Primitive(CsgPrimitive::Sphere { fragments, .. }) => *fragments >= 24,
        _ => false,
    }
}

/// Evaluate an optimized (or arbitrary) [`CsgNode`] scene graph into a [`TriangleMesh`].
pub fn eval_csg_tree(node: &CsgNode) -> TriangleMesh {
    match node {
        CsgNode::Empty => TriangleMesh::empty(),
        CsgNode::Primitive(p) => p.materialize(),
        CsgNode::Transform { mat, child } => {
            let mut mesh = eval_csg_tree(child);
            if !mesh.is_empty() && !mat.is_identity(IDENTITY_EPS) {
                mesh.transform(mat);
            }
            mesh
        }
        CsgNode::Color { rgba, child } => {
            let mut mesh = eval_csg_tree(child);
            mesh.apply_color(*rgba);
            mesh
        }
        CsgNode::Union(children) => {
            if children.is_empty() {
                return TriangleMesh::empty();
            }
            let heavy_cnt = children.iter().filter(|c| node_is_heavy(c)).count();
            let meshes: Vec<TriangleMesh> =
                if children.len() >= PARALLEL_UNION_EVAL_THRESHOLD || heavy_cnt >= 2 {
                    children.par_iter().map(eval_csg_tree).collect()
                } else {
                    children.iter().map(eval_csg_tree).collect()
                };
            csg_union_many(meshes)
        }
        CsgNode::Difference { base, subtractors } => {
            if subtractors.is_empty() {
                return eval_csg_tree(base);
            }
            let (base_mesh, sub_meshes) = if subtractors.len() >= 4 {
                rayon::join(
                    || eval_csg_tree(base),
                    || {
                        subtractors
                            .par_iter()
                            .map(eval_csg_tree)
                            .collect::<Vec<_>>()
                    },
                )
            } else {
                (
                    eval_csg_tree(base),
                    subtractors.iter().map(eval_csg_tree).collect::<Vec<_>>(),
                )
            };
            let mut all = Vec::with_capacity(1 + sub_meshes.len());
            all.push(base_mesh);
            all.extend(sub_meshes);
            csg_difference_many(all)
        }
        CsgNode::Intersection(children) => {
            if children.is_empty() {
                return TriangleMesh::empty();
            }
            let heavy_cnt = children.iter().filter(|c| node_is_heavy(c)).count();
            let meshes: Vec<TriangleMesh> = if children.len() >= 2 && heavy_cnt >= 2 {
                children.par_iter().map(eval_csg_tree).collect()
            } else {
                children.iter().map(eval_csg_tree).collect()
            };
            csg_intersection_many(meshes)
        }
    }
}

/// Evaluate a raw [`CsgNode`] scene graph **without** running [`optimize_csg_tree`].
///
/// Every affine transform is applied sequentially vertex-by-vertex and every primitive,
/// subtractor, and intersection operand is materialized directly. Intended for differential
/// equivalence proofs (`0.000%` volume diff) and runtime speedup benchmarks against
/// [`optimize_and_eval_csg_tree`].
pub fn eval_csg_tree_unoptimized(node: &CsgNode) -> TriangleMesh {
    match node {
        CsgNode::Empty => TriangleMesh::empty(),
        CsgNode::Primitive(p) => p.materialize(),
        CsgNode::Transform { mat, child } => {
            let mut mesh = eval_csg_tree_unoptimized(child);
            if !mesh.is_empty() {
                if mat.is_singular(SINGULAR_DET_EPS) {
                    return TriangleMesh::empty();
                }
                mesh.transform(mat);
            }
            mesh
        }
        CsgNode::Color { rgba, child } => {
            let mut mesh = eval_csg_tree_unoptimized(child);
            mesh.apply_color(*rgba);
            mesh
        }
        CsgNode::Union(children) => {
            let meshes: Vec<TriangleMesh> =
                children.iter().map(eval_csg_tree_unoptimized).collect();
            csg_union_many(meshes)
        }
        CsgNode::Difference { base, subtractors } => {
            let mut all = Vec::with_capacity(1 + subtractors.len());
            all.push(eval_csg_tree_unoptimized(base));
            for s in subtractors {
                all.push(eval_csg_tree_unoptimized(s));
            }
            csg_difference_many(all)
        }
        CsgNode::Intersection(children) => {
            let meshes: Vec<TriangleMesh> =
                children.iter().map(eval_csg_tree_unoptimized).collect();
            csg_intersection_many(meshes)
        }
    }
}

/// Evaluate an owned [`CsgNode`] scene graph without cloning embedded mesh leaves.
pub fn eval_csg_tree_owned(node: CsgNode) -> TriangleMesh {
    match node {
        CsgNode::Empty => TriangleMesh::empty(),
        CsgNode::Primitive(p) => p.into_mesh(),
        CsgNode::Transform { mat, child } => {
            let mut mesh = eval_csg_tree_owned(*child);
            if !mesh.is_empty() && !mat.is_identity(IDENTITY_EPS) {
                mesh.transform(&mat);
            }
            mesh
        }
        CsgNode::Color { rgba, child } => {
            let mut mesh = eval_csg_tree_owned(*child);
            mesh.apply_color(rgba);
            mesh
        }
        CsgNode::Union(children) => {
            if children.is_empty() {
                return TriangleMesh::empty();
            }
            let heavy_cnt = children.iter().filter(|c| node_is_heavy(c)).count();
            let meshes: Vec<TriangleMesh> =
                if children.len() >= PARALLEL_UNION_EVAL_THRESHOLD || heavy_cnt >= 2 {
                    children.into_par_iter().map(eval_csg_tree_owned).collect()
                } else {
                    children.into_iter().map(eval_csg_tree_owned).collect()
                };
            csg_union_many(meshes)
        }
        CsgNode::Difference { base, subtractors } => {
            if subtractors.is_empty() {
                return eval_csg_tree_owned(*base);
            }
            let (base_mesh, sub_meshes) = if subtractors.len() >= 4 {
                rayon::join(
                    || eval_csg_tree_owned(*base),
                    || {
                        subtractors
                            .into_par_iter()
                            .map(eval_csg_tree_owned)
                            .collect::<Vec<_>>()
                    },
                )
            } else {
                (
                    eval_csg_tree_owned(*base),
                    subtractors
                        .into_iter()
                        .map(eval_csg_tree_owned)
                        .collect::<Vec<_>>(),
                )
            };
            let mut all = Vec::with_capacity(1 + sub_meshes.len());
            all.push(base_mesh);
            all.extend(sub_meshes);
            csg_difference_many(all)
        }
        CsgNode::Intersection(children) => {
            if children.is_empty() {
                return TriangleMesh::empty();
            }
            let heavy_cnt = children.iter().filter(|c| node_is_heavy(c)).count();
            let meshes: Vec<TriangleMesh> = if children.len() >= 2 && heavy_cnt >= 2 {
                children.into_par_iter().map(eval_csg_tree_owned).collect()
            } else {
                children.into_iter().map(eval_csg_tree_owned).collect()
            };
            csg_intersection_many(meshes)
        }
    }
}

/// Optimize a [`CsgNode`] scene graph and evaluate it into a watertight [`TriangleMesh`].
pub fn optimize_and_eval_csg_tree(node: &CsgNode) -> (TriangleMesh, CsgOptStats) {
    let (opt, stats) = optimize_csg_tree(node);
    let mesh = eval_csg_tree_owned(opt);
    (mesh, stats)
}

/// Optimize and evaluate an owned [`CsgNode`] with zero intermediate mesh clones.
pub fn optimize_and_eval_csg_tree_owned(node: CsgNode) -> (TriangleMesh, CsgOptStats) {
    let (opt, stats) = optimize_csg_tree_owned(node);
    let mesh = eval_csg_tree_owned(opt);
    (mesh, stats)
}

/// Extract per-color leaf subtrees from an optimized scene graph before cross-color union.
///
/// Descends deterministically through top-level `Union`, `Transform`, and `Color` nodes so
/// distinct OpenSCAD `color(...)` groups stay individually watertight for AMS/MMU multi-material
/// 3MF export while preserving exact appearance order.
pub fn extract_color_subtrees(node: &CsgNode) -> Vec<(Option<[u8; 4]>, Vec<CsgNode>)> {
    let mut group_index: BTreeMap<Option<[u8; 4]>, usize> = BTreeMap::new();
    let mut groups: Vec<(Option<[u8; 4]>, Vec<CsgNode>)> = Vec::new();
    collect_color_leaves(node, Mat4::identity(), None, &mut group_index, &mut groups);
    groups
}

fn collect_color_leaves(
    node: &CsgNode,
    accum_mat: Mat4,
    inherited_color: Option<[u8; 4]>,
    group_index: &mut BTreeMap<Option<[u8; 4]>, usize>,
    groups: &mut Vec<(Option<[u8; 4]>, Vec<CsgNode>)>,
) {
    match node {
        CsgNode::Empty => {}
        CsgNode::Union(children) => {
            for c in children {
                collect_color_leaves(c, accum_mat, inherited_color, group_index, groups);
            }
        }
        CsgNode::Transform { mat, child } => {
            let next_mat = accum_mat.mul(mat);
            if !next_mat.is_singular(SINGULAR_DET_EPS) {
                collect_color_leaves(child, next_mat, inherited_color, group_index, groups);
            }
        }
        CsgNode::Color { rgba, child } => {
            // Inner color overrides any outer color in OpenSCAD semantics.
            collect_color_leaves(child, accum_mat, Some(*rgba), group_index, groups);
        }
        other => {
            let mut leaf = other.clone();
            if !accum_mat.is_identity(IDENTITY_EPS) {
                leaf = CsgNode::Transform {
                    mat: accum_mat,
                    child: Box::new(leaf),
                };
            }
            if let Some(rgba) = inherited_color {
                leaf = CsgNode::Color {
                    rgba,
                    child: Box::new(leaf),
                };
            }
            let idx = *group_index.entry(inherited_color).or_insert_with(|| {
                let next = groups.len();
                groups.push((inherited_color, Vec::new()));
                next
            });
            if let Some((_, list)) = groups.get_mut(idx) {
                list.push(leaf);
            }
        }
    }
}

/// A color-tagged 3D mesh group (`None` denotes uncolored default geometry).
pub type ColorMeshGroup = (Option<[u8; 4]>, TriangleMesh);

/// Fast O(N) read-only check whether the top-level union/transform/color tree has 2+ distinct
/// color groups (including at least one explicit `color(...)`), avoiding any cloning on
/// single-color or uncolored scenes.
fn has_multiple_color_groups(node: &CsgNode) -> bool {
    let mut seen: std::collections::BTreeSet<Option<[u8; 4]>> = std::collections::BTreeSet::new();
    let mut has_explicit = false;
    scan_color_keys(node, None, &mut seen, &mut has_explicit);
    seen.len() >= 2 && has_explicit
}

fn scan_color_keys(
    node: &CsgNode,
    inherited: Option<[u8; 4]>,
    seen: &mut std::collections::BTreeSet<Option<[u8; 4]>>,
    has_explicit: &mut bool,
) {
    if seen.len() >= 2 && *has_explicit {
        return;
    }
    match node {
        CsgNode::Empty => {}
        CsgNode::Union(children) => {
            for c in children {
                scan_color_keys(c, inherited, seen, has_explicit);
            }
        }
        CsgNode::Transform { mat, child } => {
            if !mat.is_singular(SINGULAR_DET_EPS) {
                scan_color_keys(child, inherited, seen, has_explicit);
            }
        }
        CsgNode::Color { rgba, child } => {
            scan_color_keys(child, Some(*rgba), seen, has_explicit);
        }
        _ => {
            if inherited.is_some() {
                *has_explicit = true;
            }
            seen.insert(inherited);
        }
    }
}

/// Evaluate an optimized scene graph into both the unified [`TriangleMesh`] (exact STL/CGAL parity)
/// and preserved per-color watertight [`TriangleMesh`] groups when 2+ distinct colors exist.
pub fn eval_csg_tree_with_color_groups(opt_node: &CsgNode) -> (TriangleMesh, Vec<ColorMeshGroup>) {
    // Fast path for single-color or uncolored scenes: evaluate once with zero cloning overhead.
    if !has_multiple_color_groups(opt_node) {
        return (eval_csg_tree(opt_node), Vec::new());
    }
    eval_multi_color_groups(extract_color_subtrees(opt_node))
}

/// Owned zero-clone version of [`eval_csg_tree_with_color_groups`].
pub fn eval_csg_tree_with_color_groups_owned(
    opt_node: CsgNode,
) -> (TriangleMesh, Vec<ColorMeshGroup>) {
    if !has_multiple_color_groups(&opt_node) {
        return (eval_csg_tree_owned(opt_node), Vec::new());
    }
    let grouped_nodes = extract_color_subtrees(&opt_node);
    eval_multi_color_groups(grouped_nodes)
}

fn eval_multi_color_groups(
    grouped_nodes: Vec<(Option<[u8; 4]>, Vec<CsgNode>)>,
) -> (TriangleMesh, Vec<ColorMeshGroup>) {
    if grouped_nodes.len() <= 1 {
        let mut all = Vec::new();
        for (_, nodes) in grouped_nodes {
            all.extend(nodes);
        }
        return (eval_csg_tree_owned(CsgNode::Union(all)), Vec::new());
    }

    // Flatten `(group_idx, CsgNode)` so all leaf subtrees evaluate deterministically in parallel
    // while keeping individual sub-solids separated for fast O(N log N) sweep-and-prune union.
    let mut flat_tasks: Vec<(usize, CsgNode)> = Vec::new();
    let group_colors: Vec<Option<[u8; 4]>> = grouped_nodes.iter().map(|(c, _)| *c).collect();
    for (gidx, (_, nodes)) in grouped_nodes.into_iter().enumerate() {
        for n in nodes {
            flat_tasks.push((gidx, n));
        }
    }
    let heavy_cnt = flat_tasks.iter().filter(|(_, n)| node_is_heavy(n)).count();
    let evaluated_parts: Vec<(usize, TriangleMesh)> =
        if flat_tasks.len() >= PARALLEL_UNION_EVAL_THRESHOLD || heavy_cnt >= 2 {
            flat_tasks
                .into_par_iter()
                .map(|(gidx, n)| (gidx, eval_csg_tree_owned(n)))
                .collect()
        } else {
            flat_tasks
                .into_iter()
                .map(|(gidx, n)| (gidx, eval_csg_tree_owned(n)))
                .collect()
        };

    let mut per_group_solids: Vec<Vec<TriangleMesh>> = vec![Vec::new(); group_colors.len()];
    let mut all_solids: Vec<TriangleMesh> = Vec::with_capacity(evaluated_parts.len());

    for (gidx, mesh) in evaluated_parts {
        if mesh.is_empty() {
            continue;
        }
        all_solids.push(mesh.clone());
        if let Some(bucket) = per_group_solids.get_mut(gidx) {
            bucket.push(mesh);
        }
    }

    let mut color_groups: Vec<ColorMeshGroup> = Vec::with_capacity(group_colors.len());
    for (color_opt, solids) in group_colors.into_iter().zip(per_group_solids) {
        if solids.is_empty() {
            continue;
        }
        let group_mesh = csg_union_many(solids);
        if !group_mesh.is_empty() {
            color_groups.push((color_opt, group_mesh));
        }
    }

    let unified = csg_union_many(all_solids);
    if color_groups.len() <= 1 {
        (unified, Vec::new())
    } else {
        (unified, color_groups)
    }
}
