use thiserror::Error;

/// Typed error returned by the `openscad_rs-core` lexer, parser, evaluator, and mesh engine.
#[derive(Debug, Clone, Error, PartialEq)]
pub enum ScadError {
    #[error("lex error at line {line}, column {col}: {message}")]
    LexError {
        line: usize,
        col: usize,
        message: String,
    },

    #[error("parse error at line {line}, column {col}: {message}")]
    ParseError {
        line: usize,
        col: usize,
        message: String,
    },

    #[error("evaluation error: {0}")]
    EvalError(String),

    #[error("recursion or iteration limit exceeded: {0}")]
    LimitExceeded(String),

    #[error("geometry error: {0}")]
    GeometryError(String),

    #[error("export/import error: {0}")]
    ExportError(String),

    #[error("path confinement violation: {0}")]
    PathViolation(String),
}

pub type ScadResult<T> = Result<T, ScadError>;
