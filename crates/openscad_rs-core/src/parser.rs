use crate::ast::{Arg, BinOp, Expr, ListElem, Modifier, Param, Stmt, UnaryOp};
use crate::error::{ScadError, ScadResult};
use crate::lexer::{tokenize, Token, TokenKind};

const MAX_PARSE_DEPTH: usize = 128;

pub fn parse_program(src: &str) -> ScadResult<Vec<Stmt>> {
    let tokens = tokenize(src)?;
    let mut parser = Parser::new(tokens);
    parser.parse_stmts_until(TokenKind::Eof)
}

pub fn parse_expression(src: &str) -> ScadResult<Expr> {
    let tokens = tokenize(src)?;
    let mut parser = Parser::new(tokens);
    let expr = parser.parse_expr()?;
    if !matches!(parser.peek_kind(), TokenKind::Eof) {
        let tok = parser.peek();
        return Err(ScadError::ParseError {
            line: tok.line,
            col: tok.col,
            message: format!("unexpected trailing token {:?}", tok.kind),
        });
    }
    Ok(expr)
}

struct Parser {
    tokens: Vec<Token>,
    pos: usize,
    depth: usize,
}

impl Parser {
    fn new(tokens: Vec<Token>) -> Self {
        Self {
            tokens,
            pos: 0,
            depth: 0,
        }
    }

    fn enter(&mut self) -> ScadResult<()> {
        self.depth += 1;
        if self.depth > MAX_PARSE_DEPTH {
            let tok = self.peek();
            return Err(ScadError::ParseError {
                line: tok.line,
                col: tok.col,
                message: "maximum nesting depth exceeded".to_string(),
            });
        }
        Ok(())
    }

    fn leave(&mut self) {
        self.depth = self.depth.saturating_sub(1);
    }

    fn peek(&self) -> Token {
        self.tokens
            .get(self.pos)
            .cloned()
            .or_else(|| self.tokens.last().cloned())
            .unwrap_or(Token {
                kind: TokenKind::Eof,
                line: 1,
                col: 1,
            })
    }

    fn peek_kind(&self) -> TokenKind {
        self.peek().kind
    }

    fn peek_ahead_kind(&self, offset: usize) -> TokenKind {
        self.tokens
            .get(self.pos.saturating_add(offset))
            .map_or(TokenKind::Eof, |t| t.kind.clone())
    }

    fn advance(&mut self) -> Token {
        let tok = self.peek();
        if self.pos < self.tokens.len() {
            self.pos += 1;
        }
        tok
    }

    fn check(&self, kind: &TokenKind) -> bool {
        &self.peek_kind() == kind
    }

    fn eat(&mut self, kind: &TokenKind) -> bool {
        if self.check(kind) {
            self.advance();
            true
        } else {
            false
        }
    }

    fn expect(&mut self, kind: &TokenKind) -> ScadResult<Token> {
        let tok = self.peek();
        if &tok.kind == kind {
            Ok(self.advance())
        } else {
            Err(ScadError::ParseError {
                line: tok.line,
                col: tok.col,
                message: format!("expected {kind:?}, found {:?}", tok.kind),
            })
        }
    }

    fn expect_ident(&mut self) -> ScadResult<String> {
        let tok = self.peek();
        if let TokenKind::Ident(name) = tok.kind {
            self.advance();
            Ok(name)
        } else {
            Err(ScadError::ParseError {
                line: tok.line,
                col: tok.col,
                message: format!("expected identifier, found {:?}", tok.kind),
            })
        }
    }

    fn parse_stmts_until(&mut self, stop: TokenKind) -> ScadResult<Vec<Stmt>> {
        let mut stmts = Vec::new();
        while !self.check(&stop) && !self.check(&TokenKind::Eof) {
            let stmt = self.parse_stmt()?;
            if !matches!(stmt, Stmt::Empty) {
                stmts.push(stmt);
            }
        }
        Ok(stmts)
    }

    fn parse_stmt(&mut self) -> ScadResult<Stmt> {
        self.enter()?;
        let res = self.parse_stmt_inner();
        self.leave();
        res
    }

    fn parse_stmt_inner(&mut self) -> ScadResult<Stmt> {
        if self.eat(&TokenKind::Semicolon) {
            return Ok(Stmt::Empty);
        }

        if let TokenKind::Include(path) = self.peek_kind() {
            self.advance();
            let _ = self.eat(&TokenKind::Semicolon);
            return Ok(Stmt::Include(path));
        }

        if let TokenKind::Use(path) = self.peek_kind() {
            self.advance();
            let _ = self.eat(&TokenKind::Semicolon);
            return Ok(Stmt::Use(path));
        }

        if self.check(&TokenKind::LBrace) {
            self.advance();
            let stmts = self.parse_stmts_until(TokenKind::RBrace)?;
            self.expect(&TokenKind::RBrace)?;
            return Ok(Stmt::Block(stmts));
        }

        if self.eat(&TokenKind::Function) {
            let name = self.expect_ident()?;
            self.expect(&TokenKind::LParen)?;
            let params = self.parse_params()?;
            self.expect(&TokenKind::RParen)?;
            self.expect(&TokenKind::Eq)?;
            let body = self.parse_expr()?;
            self.expect(&TokenKind::Semicolon)?;
            return Ok(Stmt::FunctionDef { name, params, body });
        }

        if self.eat(&TokenKind::Module) {
            let name = self.expect_ident()?;
            self.expect(&TokenKind::LParen)?;
            let params = self.parse_params()?;
            self.expect(&TokenKind::RParen)?;
            let body = self.parse_stmt()?;
            return Ok(Stmt::ModuleDef {
                name,
                params,
                body: Box::new(body),
            });
        }

        if self.eat(&TokenKind::If) {
            self.expect(&TokenKind::LParen)?;
            let cond = self.parse_expr()?;
            self.expect(&TokenKind::RParen)?;
            let then_branch = self.parse_stmt()?;
            let else_branch = if self.eat(&TokenKind::Else) {
                Some(Box::new(self.parse_stmt()?))
            } else {
                None
            };
            return Ok(Stmt::If {
                cond,
                then_branch: Box::new(then_branch),
                else_branch,
            });
        }

        if self.eat(&TokenKind::For) {
            self.expect(&TokenKind::LParen)?;
            let bindings = self.parse_bindings()?;
            self.expect(&TokenKind::RParen)?;
            let body = self.parse_stmt()?;
            return Ok(Stmt::For {
                bindings,
                body: Box::new(body),
            });
        }

        if matches!(self.peek_kind(), TokenKind::Ident(ref s) if s == "intersection_for")
            && matches!(self.peek_ahead_kind(1), TokenKind::LParen)
        {
            self.advance();
            self.expect(&TokenKind::LParen)?;
            let bindings = self.parse_bindings()?;
            self.expect(&TokenKind::RParen)?;
            let body = self.parse_stmt()?;
            return Ok(Stmt::IntersectionFor {
                bindings,
                body: Box::new(body),
            });
        }

        if self.eat(&TokenKind::Let) {
            self.expect(&TokenKind::LParen)?;
            let bindings = self.parse_bindings()?;
            self.expect(&TokenKind::RParen)?;
            let body = self.parse_stmt()?;
            return Ok(Stmt::Let {
                bindings,
                body: Box::new(body),
            });
        }

        // Assignment: `ident = expr;`
        if matches!(self.peek_kind(), TokenKind::Ident(_))
            && matches!(self.peek_ahead_kind(1), TokenKind::Eq)
        {
            let name = self.expect_ident()?;
            self.expect(&TokenKind::Eq)?;
            let value = self.parse_expr()?;
            self.expect(&TokenKind::Semicolon)?;
            return Ok(Stmt::Assign { name, value });
        }

        // Optional OpenSCAD modifiers (`*`, `!`, `#`, `%`) before a module call.
        let mut modifiers = Vec::new();
        loop {
            match self.peek_kind() {
                TokenKind::Star => {
                    self.advance();
                    modifiers.push(Modifier::Disable);
                }
                TokenKind::Bang => {
                    self.advance();
                    modifiers.push(Modifier::Root);
                }
                TokenKind::Hash => {
                    self.advance();
                    modifiers.push(Modifier::Debug);
                }
                TokenKind::Percent => {
                    self.advance();
                    modifiers.push(Modifier::Background);
                }
                _ => break,
            }
        }

        if matches!(self.peek_kind(), TokenKind::Ident(_)) {
            let name = self.expect_ident()?;
            self.expect(&TokenKind::LParen)?;
            let args = self.parse_args()?;
            self.expect(&TokenKind::RParen)?;

            let children = if self.eat(&TokenKind::Semicolon) {
                Vec::new()
            } else if self.check(&TokenKind::LBrace) {
                self.advance();
                let stmts = self.parse_stmts_until(TokenKind::RBrace)?;
                self.expect(&TokenKind::RBrace)?;
                stmts
            } else {
                let child = self.parse_stmt()?;
                if matches!(child, Stmt::Empty) {
                    Vec::new()
                } else {
                    vec![child]
                }
            };

            return Ok(Stmt::ModuleCall {
                modifiers,
                name,
                args,
                children,
            });
        }

        let tok = self.peek();
        Err(ScadError::ParseError {
            line: tok.line,
            col: tok.col,
            message: format!("unexpected token {:?} while parsing statement", tok.kind),
        })
    }

    fn parse_params(&mut self) -> ScadResult<Vec<Param>> {
        let mut params = Vec::new();
        if self.check(&TokenKind::RParen) {
            return Ok(params);
        }
        loop {
            let name = self.expect_ident()?;
            let default = if self.eat(&TokenKind::Eq) {
                Some(self.parse_expr()?)
            } else {
                None
            };
            params.push(Param { name, default });
            if !self.eat(&TokenKind::Comma) {
                break;
            }
            if self.check(&TokenKind::RParen) {
                break;
            }
        }
        Ok(params)
    }

    fn parse_args(&mut self) -> ScadResult<Vec<Arg>> {
        let mut args = Vec::new();
        if self.check(&TokenKind::RParen) {
            return Ok(args);
        }
        loop {
            if matches!(self.peek_kind(), TokenKind::Ident(_))
                && matches!(self.peek_ahead_kind(1), TokenKind::Eq)
            {
                let name = self.expect_ident()?;
                self.expect(&TokenKind::Eq)?;
                let value = self.parse_expr()?;
                args.push(Arg {
                    name: Some(name),
                    value,
                });
            } else {
                let value = self.parse_expr()?;
                args.push(Arg { name: None, value });
            }
            if !self.eat(&TokenKind::Comma) {
                break;
            }
            if self.check(&TokenKind::RParen) {
                break;
            }
        }
        Ok(args)
    }

    fn parse_bindings(&mut self) -> ScadResult<Vec<(String, Expr)>> {
        let mut bindings = Vec::new();
        if self.check(&TokenKind::RParen) || self.check(&TokenKind::Semicolon) {
            return Ok(bindings);
        }
        loop {
            let name = self.expect_ident()?;
            self.expect(&TokenKind::Eq)?;
            let value = self.parse_expr()?;
            bindings.push((name, value));
            if !self.eat(&TokenKind::Comma) {
                break;
            }
            if self.check(&TokenKind::RParen) || self.check(&TokenKind::Semicolon) {
                break;
            }
        }
        Ok(bindings)
    }

    fn parse_expr(&mut self) -> ScadResult<Expr> {
        self.enter()?;
        let res = self.parse_let_or_ternary();
        self.leave();
        res
    }

    fn parse_let_or_ternary(&mut self) -> ScadResult<Expr> {
        if self.eat(&TokenKind::Let) {
            self.expect(&TokenKind::LParen)?;
            let bindings = self.parse_bindings()?;
            self.expect(&TokenKind::RParen)?;
            let body = self.parse_expr()?;
            return Ok(Expr::Let {
                bindings,
                body: Box::new(body),
            });
        }

        if matches!(self.peek_kind(), TokenKind::Ident(ref s) if s == "assert" || s == "echo")
            && matches!(self.peek_ahead_kind(1), TokenKind::LParen)
        {
            let name = self.expect_ident()?;
            self.expect(&TokenKind::LParen)?;
            let args = self.parse_args()?;
            self.expect(&TokenKind::RParen)?;
            let body = if matches!(
                self.peek_kind(),
                TokenKind::RParen
                    | TokenKind::RBracket
                    | TokenKind::Comma
                    | TokenKind::Semicolon
                    | TokenKind::Eof
            ) {
                Expr::Undef
            } else {
                self.parse_expr()?
            };
            return if name == "assert" {
                Ok(Expr::Assert {
                    args,
                    body: Box::new(body),
                })
            } else {
                Ok(Expr::Echo {
                    args,
                    body: Box::new(body),
                })
            };
        }

        let cond = self.parse_or()?;
        if self.eat(&TokenKind::Question) {
            let then_expr = self.parse_expr()?;
            self.expect(&TokenKind::Colon)?;
            let else_expr = self.parse_expr()?;
            Ok(Expr::Ternary {
                cond: Box::new(cond),
                then_expr: Box::new(then_expr),
                else_expr: Box::new(else_expr),
            })
        } else {
            Ok(cond)
        }
    }

    fn parse_or(&mut self) -> ScadResult<Expr> {
        let mut lhs = self.parse_and()?;
        while self.eat(&TokenKind::OrOr) {
            let rhs = self.parse_and()?;
            lhs = Expr::Binary {
                op: BinOp::Or,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_and(&mut self) -> ScadResult<Expr> {
        let mut lhs = self.parse_equality()?;
        while self.eat(&TokenKind::AndAnd) {
            let rhs = self.parse_equality()?;
            lhs = Expr::Binary {
                op: BinOp::And,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_equality(&mut self) -> ScadResult<Expr> {
        let mut lhs = self.parse_comparison()?;
        loop {
            let op = match self.peek_kind() {
                TokenKind::EqEq => BinOp::Eq,
                TokenKind::BangEq => BinOp::Ne,
                _ => break,
            };
            self.advance();
            let rhs = self.parse_comparison()?;
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_comparison(&mut self) -> ScadResult<Expr> {
        let mut lhs = self.parse_additive()?;
        loop {
            let op = match self.peek_kind() {
                TokenKind::Lt => BinOp::Lt,
                TokenKind::LtEq => BinOp::Le,
                TokenKind::Gt => BinOp::Gt,
                TokenKind::GtEq => BinOp::Ge,
                _ => break,
            };
            self.advance();
            let rhs = self.parse_additive()?;
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_additive(&mut self) -> ScadResult<Expr> {
        let mut lhs = self.parse_multiplicative()?;
        loop {
            let op = match self.peek_kind() {
                TokenKind::Plus => BinOp::Add,
                TokenKind::Minus => BinOp::Sub,
                _ => break,
            };
            self.advance();
            let rhs = self.parse_multiplicative()?;
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_multiplicative(&mut self) -> ScadResult<Expr> {
        let mut lhs = self.parse_unary()?;
        loop {
            let op = match self.peek_kind() {
                TokenKind::Star => BinOp::Mul,
                TokenKind::Slash => BinOp::Div,
                TokenKind::Percent => BinOp::Mod,
                _ => break,
            };
            self.advance();
            let rhs = self.parse_unary()?;
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn parse_unary(&mut self) -> ScadResult<Expr> {
        let op = match self.peek_kind() {
            TokenKind::Minus => Some(UnaryOp::Neg),
            TokenKind::Plus => Some(UnaryOp::Pos),
            TokenKind::Bang => Some(UnaryOp::Not),
            _ => None,
        };
        if let Some(op) = op {
            self.advance();
            let expr = self.parse_unary()?;
            Ok(Expr::Unary {
                op,
                expr: Box::new(expr),
            })
        } else {
            self.parse_power()
        }
    }

    fn parse_power(&mut self) -> ScadResult<Expr> {
        let base = self.parse_postfix()?;
        if self.eat(&TokenKind::Caret) {
            let exp = self.parse_unary()?;
            Ok(Expr::Binary {
                op: BinOp::Pow,
                lhs: Box::new(base),
                rhs: Box::new(exp),
            })
        } else {
            Ok(base)
        }
    }

    fn parse_postfix(&mut self) -> ScadResult<Expr> {
        let mut expr = self.parse_primary()?;
        loop {
            if self.eat(&TokenKind::LBracket) {
                let idx = self.parse_expr()?;
                self.expect(&TokenKind::RBracket)?;
                expr = Expr::Index {
                    target: Box::new(expr),
                    index: Box::new(idx),
                };
            } else if self.eat(&TokenKind::Dot) {
                let field = self.expect_ident()?;
                expr = Expr::Member {
                    target: Box::new(expr),
                    field,
                };
            } else if self.eat(&TokenKind::LParen) {
                let args = self.parse_args()?;
                self.expect(&TokenKind::RParen)?;
                expr = Expr::CallExpr {
                    callee: Box::new(expr),
                    args,
                };
            } else {
                break;
            }
        }
        Ok(expr)
    }

    fn parse_primary(&mut self) -> ScadResult<Expr> {
        let tok = self.peek();
        match tok.kind {
            TokenKind::Number(n) => {
                self.advance();
                Ok(Expr::Number(n))
            }
            TokenKind::True => {
                self.advance();
                Ok(Expr::Bool(true))
            }
            TokenKind::False => {
                self.advance();
                Ok(Expr::Bool(false))
            }
            TokenKind::Undef => {
                self.advance();
                Ok(Expr::Undef)
            }
            TokenKind::StringLit(s) => {
                self.advance();
                Ok(Expr::String(s))
            }
            TokenKind::Ident(name) => {
                self.advance();
                if self.eat(&TokenKind::LParen) {
                    let args = self.parse_args()?;
                    self.expect(&TokenKind::RParen)?;
                    Ok(Expr::Call { name, args })
                } else {
                    Ok(Expr::Var(name))
                }
            }
            TokenKind::Function => {
                self.advance();
                self.expect(&TokenKind::LParen)?;
                let params = self.parse_params()?;
                self.expect(&TokenKind::RParen)?;
                let body = self.parse_expr()?;
                Ok(Expr::FunctionLiteral {
                    params,
                    body: Box::new(body),
                })
            }
            TokenKind::LParen => {
                self.advance();
                let expr = self.parse_expr()?;
                self.expect(&TokenKind::RParen)?;
                Ok(expr)
            }
            TokenKind::LBracket => {
                self.advance();
                self.parse_bracket_expr()
            }
            _ => Err(ScadError::ParseError {
                line: tok.line,
                col: tok.col,
                message: format!("unexpected token {:?} in expression", tok.kind),
            }),
        }
    }

    fn parse_bracket_expr(&mut self) -> ScadResult<Expr> {
        if self.eat(&TokenKind::RBracket) {
            return Ok(Expr::Vector(Vec::new()));
        }

        // Check for range `[start : end]` or `[start : step : end]` when first element is a plain expr.
        let starts_with_generator = matches!(
            self.peek_kind(),
            TokenKind::For | TokenKind::If | TokenKind::Each | TokenKind::Let
        );

        let mut elems = Vec::new();
        if !starts_with_generator {
            // Support parenthesized list comprehension generator at element 0, e.g. `[(for (i=[0:2]) i)]`,
            // while preserving range syntax `[(1 + 2) : 10]` and ordinary parenthesized expressions.
            let mut parsed_paren_gen = false;
            if self.check(&TokenKind::LParen) {
                let saved = self.pos;
                if let Ok(elem) = self.parse_list_elem() {
                    if !matches!(elem, ListElem::Expr(_)) {
                        elems.push(elem);
                        parsed_paren_gen = true;
                    } else {
                        self.pos = saved;
                    }
                } else {
                    self.pos = saved;
                }
            }
            if !parsed_paren_gen {
                let first = self.parse_expr()?;
                if self.eat(&TokenKind::Colon) {
                    let second = self.parse_expr()?;
                    if self.eat(&TokenKind::Colon) {
                        let third = self.parse_expr()?;
                        self.expect(&TokenKind::RBracket)?;
                        return Ok(Expr::Range {
                            start: Box::new(first),
                            step: Some(Box::new(second)),
                            end: Box::new(third),
                        });
                    }
                    self.expect(&TokenKind::RBracket)?;
                    return Ok(Expr::Range {
                        start: Box::new(first),
                        step: None,
                        end: Box::new(second),
                    });
                }
                elems.push(ListElem::Expr(first));
            }
        } else {
            elems.push(self.parse_list_elem()?);
        }

        while self.eat(&TokenKind::Comma) {
            if self.check(&TokenKind::RBracket) {
                break;
            }
            elems.push(self.parse_list_elem()?);
        }
        self.expect(&TokenKind::RBracket)?;

        let all_plain = elems.iter().all(|e| matches!(e, ListElem::Expr(_)));
        if all_plain {
            let exprs = elems
                .into_iter()
                .filter_map(|e| match e {
                    ListElem::Expr(ex) => Some(ex),
                    _ => None,
                })
                .collect();
            Ok(Expr::Vector(exprs))
        } else {
            Ok(Expr::ListComp(elems))
        }
    }

    fn parse_list_elem(&mut self) -> ScadResult<ListElem> {
        self.enter()?;
        let res = self.parse_list_elem_inner();
        self.leave();
        res
    }

    fn parse_list_elem_inner(&mut self) -> ScadResult<ListElem> {
        if self.check(&TokenKind::LParen) {
            let saved = self.pos;
            self.advance();
            let starts_gen = matches!(
                self.peek_kind(),
                TokenKind::For
                    | TokenKind::If
                    | TokenKind::Each
                    | TokenKind::Let
                    | TokenKind::LParen
            );
            if starts_gen {
                if let Ok(inner) = self.parse_list_elem() {
                    if self.eat(&TokenKind::RParen)
                        && matches!(
                            self.peek_kind(),
                            TokenKind::Comma
                                | TokenKind::RBracket
                                | TokenKind::RParen
                                | TokenKind::Else
                        )
                    {
                        return Ok(inner);
                    }
                }
            }
            self.pos = saved;
        }

        if self.eat(&TokenKind::Each) {
            let inner = self.parse_list_elem()?;
            return Ok(ListElem::Each(Box::new(inner)));
        }

        if self.eat(&TokenKind::For) {
            self.expect(&TokenKind::LParen)?;
            let first_bindings = self.parse_bindings()?;
            if self.eat(&TokenKind::Semicolon) {
                // C-style for: `for (init; cond; update) body`
                let cond = self.parse_expr()?;
                self.expect(&TokenKind::Semicolon)?;
                let update = self.parse_bindings()?;
                self.expect(&TokenKind::RParen)?;
                let body = self.parse_list_elem()?;
                return Ok(ListElem::CFor {
                    init: first_bindings,
                    cond,
                    update,
                    body: Box::new(body),
                });
            }
            self.expect(&TokenKind::RParen)?;
            let body = self.parse_list_elem()?;
            return Ok(ListElem::For {
                bindings: first_bindings,
                body: Box::new(body),
            });
        }

        if self.eat(&TokenKind::If) {
            self.expect(&TokenKind::LParen)?;
            let cond = self.parse_expr()?;
            self.expect(&TokenKind::RParen)?;
            let then_elem = self.parse_list_elem()?;
            let else_elem = if self.eat(&TokenKind::Else) {
                Some(Box::new(self.parse_list_elem()?))
            } else {
                None
            };
            return Ok(ListElem::If {
                cond,
                then_elem: Box::new(then_elem),
                else_elem,
            });
        }

        if self.eat(&TokenKind::Let) {
            self.expect(&TokenKind::LParen)?;
            let bindings = self.parse_bindings()?;
            self.expect(&TokenKind::RParen)?;
            let body = self.parse_list_elem()?;
            return Ok(ListElem::Let {
                bindings,
                body: Box::new(body),
            });
        }

        Ok(ListElem::Expr(self.parse_expr()?))
    }
}
