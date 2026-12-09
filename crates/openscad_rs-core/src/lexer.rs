use crate::error::{ScadError, ScadResult};

#[derive(Debug, Clone, PartialEq)]
pub enum TokenKind {
    Number(f64),
    StringLit(String),
    Ident(String),
    True,
    False,
    Undef,
    If,
    Else,
    For,
    Let,
    Each,
    Function,
    Module,
    Include(String),
    Use(String),
    Plus,
    Minus,
    Star,
    Slash,
    Percent,
    Caret,
    Bang,
    Hash,
    Eq,
    EqEq,
    BangEq,
    Lt,
    LtEq,
    Gt,
    GtEq,
    AndAnd,
    OrOr,
    Question,
    Colon,
    Comma,
    Semicolon,
    Dot,
    LParen,
    RParen,
    LBracket,
    RBracket,
    LBrace,
    RBrace,
    Eof,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Token {
    pub kind: TokenKind,
    pub line: usize,
    pub col: usize,
}

/// Tokenize an OpenSCAD `.scad` source string.
pub fn tokenize(src: &str) -> ScadResult<Vec<Token>> {
    let chars: Vec<char> = src.chars().collect();
    let len = chars.len();
    let mut i = 0usize;
    let mut line = 1usize;
    let mut col = 1usize;
    let mut tokens = Vec::new();

    while i < len {
        let Some(&ch) = chars.get(i) else {
            break;
        };

        // Whitespace
        if ch.is_whitespace() {
            if ch == '\n' {
                line += 1;
                col = 1;
            } else {
                col += 1;
            }
            i += 1;
            continue;
        }

        // Line comment `// ...`
        if ch == '/' && chars.get(i + 1) == Some(&'/') {
            i += 2;
            col += 2;
            while let Some(&c) = chars.get(i) {
                i += 1;
                if c == '\n' {
                    line += 1;
                    col = 1;
                    break;
                }
                col += 1;
            }
            continue;
        }

        // Block comment `/* ... */`
        if ch == '/' && chars.get(i + 1) == Some(&'*') {
            let start_line = line;
            let start_col = col;
            i += 2;
            col += 2;
            let mut closed = false;
            while i < len {
                if chars.get(i) == Some(&'*') && chars.get(i + 1) == Some(&'/') {
                    i += 2;
                    col += 2;
                    closed = true;
                    break;
                }
                if chars.get(i) == Some(&'\n') {
                    line += 1;
                    col = 1;
                } else {
                    col += 1;
                }
                i += 1;
            }
            if !closed {
                return Err(ScadError::LexError {
                    line: start_line,
                    col: start_col,
                    message: "unterminated block comment".to_string(),
                });
            }
            continue;
        }

        let start_line = line;
        let start_col = col;

        // String literal
        if ch == '"' {
            i += 1;
            col += 1;
            let mut s = String::new();
            let mut closed = false;
            while let Some(&c) = chars.get(i) {
                i += 1;
                if c == '"' {
                    col += 1;
                    closed = true;
                    break;
                }
                if c == '\\' {
                    col += 1;
                    if let Some(&esc) = chars.get(i) {
                        i += 1;
                        if esc == '\n' {
                            line += 1;
                            col = 1;
                        } else {
                            col += 1;
                        }
                        match esc {
                            'n' => s.push('\n'),
                            'r' => s.push('\r'),
                            't' => s.push('\t'),
                            '"' => s.push('"'),
                            '\\' => s.push('\\'),
                            other => s.push(other),
                        }
                    } else {
                        break;
                    }
                } else {
                    if c == '\n' {
                        line += 1;
                        col = 1;
                    } else {
                        col += 1;
                    }
                    s.push(c);
                }
            }
            if !closed {
                return Err(ScadError::LexError {
                    line: start_line,
                    col: start_col,
                    message: "unterminated string literal".to_string(),
                });
            }
            tokens.push(Token {
                kind: TokenKind::StringLit(s),
                line: start_line,
                col: start_col,
            });
            continue;
        }

        // Number literal (including `.5`, `123`, `1.2e-3`)
        let is_dot_num = ch == '.' && chars.get(i + 1).is_some_and(|c| c.is_ascii_digit());
        if ch.is_ascii_digit() || is_dot_num {
            let mut num_str = String::new();
            let mut has_dot = false;
            while let Some(&c) = chars.get(i) {
                if c.is_ascii_digit() {
                    num_str.push(c);
                    i += 1;
                    col += 1;
                } else if c == '.' && !has_dot {
                    has_dot = true;
                    num_str.push(c);
                    i += 1;
                    col += 1;
                } else {
                    break;
                }
            }
            // Optional scientific exponent
            if matches!(chars.get(i), Some(&'e' | &'E')) {
                let next1 = chars.get(i + 1);
                let next2 = chars.get(i + 2);
                let has_exp = next1.is_some_and(|c| c.is_ascii_digit())
                    || (matches!(next1, Some(&'+' | &'-'))
                        && next2.is_some_and(|c| c.is_ascii_digit()));
                if has_exp {
                    if let Some(&e_ch) = chars.get(i) {
                        num_str.push(e_ch);
                        i += 1;
                        col += 1;
                    }
                    if matches!(chars.get(i), Some(&'+' | &'-')) {
                        if let Some(&sign) = chars.get(i) {
                            num_str.push(sign);
                            i += 1;
                            col += 1;
                        }
                    }
                    while let Some(&c) = chars.get(i) {
                        if c.is_ascii_digit() {
                            num_str.push(c);
                            i += 1;
                            col += 1;
                        } else {
                            break;
                        }
                    }
                }
            }
            let val: f64 = num_str.parse().map_err(|_| ScadError::LexError {
                line: start_line,
                col: start_col,
                message: format!("invalid number literal '{num_str}'"),
            })?;
            tokens.push(Token {
                kind: TokenKind::Number(val),
                line: start_line,
                col: start_col,
            });
            continue;
        }

        // Identifier or keyword (including `$fn`, `$fa`, `$fs`, `$t`)
        if ch.is_ascii_alphabetic() || ch == '_' || ch == '$' {
            let mut ident = String::new();
            while let Some(&c) = chars.get(i) {
                if c.is_ascii_alphanumeric() || c == '_' || c == '$' {
                    ident.push(c);
                    i += 1;
                    col += 1;
                } else {
                    break;
                }
            }
            if ident == "include" || ident == "use" {
                // Look ahead past horizontal whitespace for `<path>`
                let mut j = i;
                let mut j_col = col;
                while let Some(&c) = chars.get(j) {
                    if c == ' ' || c == '\t' {
                        j += 1;
                        j_col += 1;
                    } else {
                        break;
                    }
                }
                if chars.get(j) == Some(&'<') {
                    j += 1;
                    j_col += 1;
                    let mut path = String::new();
                    let mut closed = false;
                    while let Some(&c) = chars.get(j) {
                        j += 1;
                        j_col += 1;
                        if c == '>' {
                            closed = true;
                            break;
                        }
                        if c == '\n' || c == '\r' {
                            break;
                        }
                        path.push(c);
                    }
                    if !closed {
                        return Err(ScadError::LexError {
                            line: start_line,
                            col: start_col,
                            message: format!("unterminated {ident} <...> directive"),
                        });
                    }
                    i = j;
                    col = j_col;
                    let kind = if ident == "include" {
                        TokenKind::Include(path.trim().to_string())
                    } else {
                        TokenKind::Use(path.trim().to_string())
                    };
                    tokens.push(Token {
                        kind,
                        line: start_line,
                        col: start_col,
                    });
                    continue;
                }
            }
            let kind = match ident.as_str() {
                "true" => TokenKind::True,
                "false" => TokenKind::False,
                "undef" => TokenKind::Undef,
                "if" => TokenKind::If,
                "else" => TokenKind::Else,
                "for" => TokenKind::For,
                "let" => TokenKind::Let,
                "each" => TokenKind::Each,
                "function" => TokenKind::Function,
                "module" => TokenKind::Module,
                _ => TokenKind::Ident(ident),
            };
            tokens.push(Token {
                kind,
                line: start_line,
                col: start_col,
            });
            continue;
        }

        // Two-character operators
        let next = chars.get(i + 1).copied();
        let two_char = match (ch, next) {
            ('=', Some('=')) => Some(TokenKind::EqEq),
            ('!', Some('=')) => Some(TokenKind::BangEq),
            ('<', Some('=')) => Some(TokenKind::LtEq),
            ('>', Some('=')) => Some(TokenKind::GtEq),
            ('&', Some('&')) => Some(TokenKind::AndAnd),
            ('|', Some('|')) => Some(TokenKind::OrOr),
            _ => None,
        };
        if let Some(kind) = two_char {
            tokens.push(Token {
                kind,
                line: start_line,
                col: start_col,
            });
            i += 2;
            col += 2;
            continue;
        }

        // Single-character operators and delimiters
        let kind = match ch {
            '+' => TokenKind::Plus,
            '-' => TokenKind::Minus,
            '*' => TokenKind::Star,
            '/' => TokenKind::Slash,
            '%' => TokenKind::Percent,
            '^' => TokenKind::Caret,
            '!' => TokenKind::Bang,
            '#' => TokenKind::Hash,
            '=' => TokenKind::Eq,
            '<' => TokenKind::Lt,
            '>' => TokenKind::Gt,
            '?' => TokenKind::Question,
            ':' => TokenKind::Colon,
            ',' => TokenKind::Comma,
            ';' => TokenKind::Semicolon,
            '.' => TokenKind::Dot,
            '(' => TokenKind::LParen,
            ')' => TokenKind::RParen,
            '[' => TokenKind::LBracket,
            ']' => TokenKind::RBracket,
            '{' => TokenKind::LBrace,
            '}' => TokenKind::RBrace,
            other => {
                return Err(ScadError::LexError {
                    line: start_line,
                    col: start_col,
                    message: format!("unexpected character '{other}'"),
                });
            }
        };
        tokens.push(Token {
            kind,
            line: start_line,
            col: start_col,
        });
        i += 1;
        col += 1;
    }

    tokens.push(Token {
        kind: TokenKind::Eof,
        line,
        col,
    });
    Ok(tokens)
}
