/// Parameter declaration for user-defined `function` or `module`.
#[derive(Debug, Clone, PartialEq)]
pub struct Param {
    pub name: String,
    pub default: Option<Expr>,
}

/// Argument passed to a function or module call (positional or `name = expr`).
#[derive(Debug, Clone, PartialEq)]
pub struct Arg {
    pub name: Option<String>,
    pub value: Expr,
}

/// OpenSCAD statement modifier (`*` disable, `!` root, `#` debug, `%` background).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Modifier {
    Disable,
    Root,
    Debug,
    Background,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Stmt {
    Empty,
    Include(String),
    Use(String),
    Assign {
        name: String,
        value: Expr,
    },
    FunctionDef {
        name: String,
        params: Vec<Param>,
        body: Expr,
    },
    ModuleDef {
        name: String,
        params: Vec<Param>,
        body: Box<Stmt>,
    },
    Block(Vec<Stmt>),
    If {
        cond: Expr,
        then_branch: Box<Stmt>,
        else_branch: Option<Box<Stmt>>,
    },
    For {
        bindings: Vec<(String, Expr)>,
        body: Box<Stmt>,
    },
    IntersectionFor {
        bindings: Vec<(String, Expr)>,
        body: Box<Stmt>,
    },
    Let {
        bindings: Vec<(String, Expr)>,
        body: Box<Stmt>,
    },
    ModuleCall {
        modifiers: Vec<Modifier>,
        name: String,
        args: Vec<Arg>,
        children: Vec<Stmt>,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    Mod,
    Pow,
    Eq,
    Ne,
    Lt,
    Le,
    Gt,
    Ge,
    And,
    Or,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UnaryOp {
    Neg,
    Pos,
    Not,
}

/// List comprehension / vector element supporting `each`, `for`, C-style `for`, `if`/`else`, `let`.
#[derive(Debug, Clone, PartialEq)]
pub enum ListElem {
    Expr(Expr),
    Each(Box<ListElem>),
    For {
        bindings: Vec<(String, Expr)>,
        body: Box<ListElem>,
    },
    CFor {
        init: Vec<(String, Expr)>,
        cond: Expr,
        update: Vec<(String, Expr)>,
        body: Box<ListElem>,
    },
    If {
        cond: Expr,
        then_elem: Box<ListElem>,
        else_elem: Option<Box<ListElem>>,
    },
    Let {
        bindings: Vec<(String, Expr)>,
        body: Box<ListElem>,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub enum Expr {
    Number(f64),
    Bool(bool),
    String(String),
    Undef,
    Var(String),
    Vector(Vec<Expr>),
    Range {
        start: Box<Expr>,
        step: Option<Box<Expr>>,
        end: Box<Expr>,
    },
    ListComp(Vec<ListElem>),
    Unary {
        op: UnaryOp,
        expr: Box<Expr>,
    },
    Binary {
        op: BinOp,
        lhs: Box<Expr>,
        rhs: Box<Expr>,
    },
    Ternary {
        cond: Box<Expr>,
        then_expr: Box<Expr>,
        else_expr: Box<Expr>,
    },
    Index {
        target: Box<Expr>,
        index: Box<Expr>,
    },
    Member {
        target: Box<Expr>,
        field: String,
    },
    Call {
        name: String,
        args: Vec<Arg>,
    },
    CallExpr {
        callee: Box<Expr>,
        args: Vec<Arg>,
    },
    FunctionLiteral {
        params: Vec<Param>,
        body: Box<Expr>,
    },
    Let {
        bindings: Vec<(String, Expr)>,
        body: Box<Expr>,
    },
    Assert {
        args: Vec<Arg>,
        body: Box<Expr>,
    },
    Echo {
        args: Vec<Arg>,
        body: Box<Expr>,
    },
}
