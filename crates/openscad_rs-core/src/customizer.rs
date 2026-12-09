use serde::{Deserialize, Serialize};

/// Type of an OpenSCAD Customizer parameter.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ParamType {
    Number,
    Boolean,
    String,
    Vector,
}

/// Default or selectable option value for a Customizer parameter.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(untagged)]
pub enum ParamValue {
    Number(f64),
    Bool(bool),
    String(String),
    Vector(Vec<ParamValue>),
}

/// Single dropdown option (`value` + display `label`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ParamOption {
    pub value: ParamValue,
    pub label: String,
}

/// Extracted metadata for one OpenSCAD / Thingiverse Customizer parameter.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CustomizerParam {
    pub name: String,
    pub tab: String,
    pub hidden: bool,
    #[serde(rename = "type")]
    pub param_type: ParamType,
    pub default: ParamValue,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub step: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_length: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub options: Option<Vec<ParamOption>>,
    pub line: usize,
}

/// Complete Customizer specification extracted from a `.scad` source file.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CustomizerSpec {
    pub tabs: Vec<String>,
    pub parameters: Vec<CustomizerParam>,
}

/// Extract OpenSCAD / Thingiverse Customizer metadata from `.scad` source text.
///
/// Supports:
/// - Tabs: `/* [Dimensions] */`, `/* [Hidden] */`, `/* [Global] */`
/// - Tooltips: preceding `// ...` or `/* ... */` comments (reset by blank lines)
/// - Slider ranges: `// [min:max]`, `// [min:step:max]`
/// - Spinbox step: `// [step]` on numbers/vectors
/// - Dropdowns: `// [round, hex, square]`, `// [0:Small, 1:Medium, 2:Large]`
/// - Max string lengths: `// 16` or `// [16]` on string parameters
/// - Stops at the first `module`, `function`, or geometry statement per OpenSCAD Customizer rules.
pub fn extract_customizer_params(source: &str) -> CustomizerSpec {
    let mut current_tab = "Parameters".to_string();
    let mut is_hidden = false;
    let mut pending_desc: Vec<String> = Vec::new();
    let mut parameters: Vec<CustomizerParam> = Vec::new();
    let mut tabs: Vec<String> = Vec::new();

    let lines: Vec<&str> = source.lines().collect();
    let mut i = 0usize;

    while i < lines.len() {
        let Some(&raw_line) = lines.get(i) else {
            break;
        };
        let trimmed = raw_line.trim();
        let line_no = i + 1;

        // Blank line resets any pending tooltip description.
        if trimmed.is_empty() {
            pending_desc.clear();
            i += 1;
            continue;
        }

        // Line comment (`// ...`): accumulate as tooltip for the next parameter.
        if let Some(rest) = trimmed.strip_prefix("//") {
            let text = rest.trim();
            if !text.is_empty() {
                pending_desc.push(text.to_string());
            }
            i += 1;
            continue;
        }

        // Block comment (`/* ... */`): either a tab header `/* [Tab Name] */` or a tooltip.
        if trimmed.starts_with("/*") {
            let mut comment_buf = String::new();
            let mut cur = trimmed.strip_prefix("/*").unwrap_or("");
            let mut closed = false;
            loop {
                if let Some(end_idx) = cur.find("*/") {
                    if let Some(prefix) = cur.get(..end_idx) {
                        comment_buf.push_str(prefix);
                    }
                    closed = true;
                    break;
                }
                comment_buf.push_str(cur);
                comment_buf.push('\n');
                i += 1;
                let Some(&next_line) = lines.get(i) else {
                    break;
                };
                cur = next_line;
            }
            i += 1;
            if !closed {
                break;
            }
            let inner = comment_buf.trim();
            if let Some(tab_name) = parse_tab_header(inner) {
                current_tab = tab_name.to_string();
                is_hidden = tab_name.eq_ignore_ascii_case("hidden");
                pending_desc.clear();
            } else if !inner.is_empty() {
                let cleaned: Vec<&str> = inner
                    .lines()
                    .map(|l| l.trim().trim_start_matches('*').trim())
                    .filter(|l| !l.is_empty())
                    .collect();
                if !cleaned.is_empty() {
                    pending_desc.push(cleaned.join(" "));
                }
            }
            continue;
        }

        // Allow `use <...>` and `include <...>` before/between parameters.
        if is_directive_line(trimmed, "use") || is_directive_line(trimmed, "include") {
            pending_desc.clear();
            i += 1;
            continue;
        }

        // Stop scanning at the first `module`, `function`, or non-assignment geometry statement.
        if is_stop_statement(trimmed) {
            break;
        }

        // Gather a full statement up to `;` (supporting multi-line vectors) and any trailing `//` on the final line.
        let stmt_start_line = line_no;
        let mut stmt_code = String::new();
        let mut trailing_comment: Option<String> = None;
        let mut found_semi = false;

        while i < lines.len() {
            let Some(&cur_line) = lines.get(i) else {
                break;
            };
            if let Some((before_semi, after_semi)) = split_at_semicolon_outside_strings(cur_line) {
                stmt_code.push_str(before_semi);
                found_semi = true;
                if let Some(comment) = extract_trailing_comment(after_semi) {
                    trailing_comment = Some(comment);
                }
                i += 1;
                break;
            }
            // Strip any line comment before newline when continuing a multi-line assignment.
            let code_part = strip_line_comment_outside_strings(cur_line);
            stmt_code.push_str(code_part);
            stmt_code.push(' ');
            i += 1;
        }

        if !found_semi {
            // Incomplete or block-opening geometry statement (e.g. `difference() {`).
            break;
        }

        // Parse `name = literal_value`.
        let desc = if pending_desc.is_empty() {
            None
        } else {
            Some(pending_desc.join("\n"))
        };
        pending_desc.clear();

        let Some((name, rhs)) = split_assignment(&stmt_code) else {
            // Non-assignment statement ending with `;` (e.g. `cube(10);`) stops Customizer scanning.
            break;
        };

        // Special `$` variables (`$fn`, `$fa`, `$fs`, etc.) are not Customizer parameters.
        if name.starts_with('$') {
            continue;
        }

        // Only top-level literal assignments are Customizer parameters; skip computed expressions.
        let Some((param_type, default_val)) = parse_literal_value(rhs.trim()) else {
            continue;
        };

        let mut param = CustomizerParam {
            name: name.to_string(),
            tab: current_tab.clone(),
            hidden: is_hidden,
            param_type,
            default: default_val,
            description: desc,
            min: None,
            max: None,
            step: None,
            max_length: None,
            options: None,
            line: stmt_start_line,
        };

        if let Some(ref comment) = trailing_comment {
            apply_trailing_annotation(&mut param, comment);
        }

        if !tabs.iter().any(|t| t == &param.tab) {
            tabs.push(param.tab.clone());
        }
        parameters.push(param);
    }

    CustomizerSpec { tabs, parameters }
}

fn parse_tab_header(inner: &str) -> Option<&str> {
    let s = inner.trim();
    let stripped = s.strip_prefix('[')?.strip_suffix(']')?;
    let name = stripped.trim();
    if name.is_empty() || name.contains('\n') || name.contains('[') || name.contains(']') {
        return None;
    }
    Some(name)
}

fn is_directive_line(trimmed: &str, kw: &str) -> bool {
    let Some(rest) = trimmed.strip_prefix(kw) else {
        return false;
    };
    let rest = rest.trim_start();
    rest.starts_with('<')
}

fn is_stop_statement(trimmed: &str) -> bool {
    for kw in [
        "module",
        "function",
        "for",
        "intersection_for",
        "if",
        "let",
        "echo",
        "assert",
    ] {
        if let Some(rest) = trimmed.strip_prefix(kw) {
            if rest.is_empty() || rest.starts_with(|c: char| !c.is_ascii_alphanumeric() && c != '_')
            {
                return true;
            }
        }
    }
    if trimmed.starts_with('{')
        || trimmed.starts_with('}')
        || trimmed.starts_with('#')
        || trimmed.starts_with('%')
        || trimmed.starts_with('!')
        || trimmed.starts_with('*')
    {
        return true;
    }
    // Check if the first identifier is followed immediately by `(` (a module call like `cube(10);`).
    let mut chars = trimmed.chars().peekable();
    let mut saw_ident = false;
    while let Some(&c) = chars.peek() {
        if c.is_ascii_alphanumeric() || c == '_' || c == '$' {
            saw_ident = true;
            chars.next();
        } else {
            break;
        }
    }
    if saw_ident {
        while let Some(&c) = chars.peek() {
            if c.is_ascii_whitespace() {
                chars.next();
            } else {
                return c == '(';
            }
        }
    }
    false
}

fn split_at_semicolon_outside_strings(line: &str) -> Option<(&str, &str)> {
    let bytes = line.as_bytes();
    let mut in_str = false;
    let mut escaped = false;
    let mut i = 0usize;
    while i < bytes.len() {
        let Some(&b) = bytes.get(i) else {
            break;
        };
        if in_str {
            if escaped {
                escaped = false;
            } else if b == b'\\' {
                escaped = true;
            } else if b == b'"' {
                in_str = false;
            }
            i += 1;
            continue;
        }
        if b == b'"' {
            in_str = true;
            i += 1;
            continue;
        }
        if b == b'/' && bytes.get(i + 1) == Some(&b'/') {
            return None;
        }
        if b == b';' {
            let before = line.get(..i)?;
            let after = line.get((i + 1)..)?;
            return Some((before, after));
        }
        i += 1;
    }
    None
}

fn strip_line_comment_outside_strings(line: &str) -> &str {
    let bytes = line.as_bytes();
    let mut in_str = false;
    let mut escaped = false;
    let mut i = 0usize;
    while i < bytes.len() {
        let Some(&b) = bytes.get(i) else {
            break;
        };
        if in_str {
            if escaped {
                escaped = false;
            } else if b == b'\\' {
                escaped = true;
            } else if b == b'"' {
                in_str = false;
            }
            i += 1;
            continue;
        }
        if b == b'"' {
            in_str = true;
            i += 1;
            continue;
        }
        if b == b'/' && bytes.get(i + 1) == Some(&b'/') {
            return line.get(..i).unwrap_or(line);
        }
        i += 1;
    }
    line
}

fn extract_trailing_comment(after_semi: &str) -> Option<String> {
    let trimmed = after_semi.trim();
    if let Some(rest) = trimmed.strip_prefix("//") {
        let s = rest.trim();
        if !s.is_empty() {
            return Some(s.to_string());
        }
    } else if let Some(rest) = trimmed.strip_prefix("/*") {
        if let Some(end) = rest.find("*/") {
            if let Some(inner) = rest.get(..end) {
                let s = inner.trim();
                if !s.is_empty() {
                    return Some(s.to_string());
                }
            }
        }
    }
    None
}

fn split_assignment(stmt: &str) -> Option<(&str, &str)> {
    let s = stmt.trim();
    let eq_pos = s.find('=')?;
    // Reject `==` or `!=` or `<=` or `>=`.
    if s.as_bytes().get(eq_pos + 1) == Some(&b'=') {
        return None;
    }
    let lhs = s.get(..eq_pos)?.trim();
    let rhs = s.get((eq_pos + 1)..)?;
    if !is_valid_ident(lhs) {
        return None;
    }
    Some((lhs, rhs))
}

fn is_valid_ident(s: &str) -> bool {
    let mut chars = s.chars();
    let Some(first) = chars.next() else {
        return false;
    };
    if !(first.is_ascii_alphabetic() || first == '_' || first == '$') {
        return false;
    }
    chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
}

fn parse_literal_value(s: &str) -> Option<(ParamType, ParamValue)> {
    let t = s.trim();
    if t == "true" {
        return Some((ParamType::Boolean, ParamValue::Bool(true)));
    }
    if t == "false" {
        return Some((ParamType::Boolean, ParamValue::Bool(false)));
    }
    if let Some(unquoted) = parse_quoted_string(t) {
        return Some((ParamType::String, ParamValue::String(unquoted)));
    }
    if let Some(n) = parse_number_literal(t) {
        return Some((ParamType::Number, ParamValue::Number(n)));
    }
    if t.starts_with('[') && t.ends_with(']') {
        let inner = t.get(1..(t.len().saturating_sub(1)))?;
        let parts = split_top_level_commas(inner)?;
        let mut elems = Vec::with_capacity(parts.len());
        for part in parts {
            let p = part.trim();
            if p.is_empty() {
                continue;
            }
            let (_, val) = parse_literal_value(p)?;
            elems.push(val);
        }
        return Some((ParamType::Vector, ParamValue::Vector(elems)));
    }
    None
}

fn parse_number_literal(s: &str) -> Option<f64> {
    let t = s.trim();
    if t.is_empty() {
        return None;
    }
    // Disallow NaN/inf keywords from matching as numeric literals.
    let stripped = t
        .strip_prefix('-')
        .or_else(|| t.strip_prefix('+'))
        .unwrap_or(t)
        .trim_start();
    let first = stripped.chars().next()?;
    if !(first.is_ascii_digit() || first == '.') {
        return None;
    }
    let normalized = if t.starts_with('-') {
        format!("-{stripped}")
    } else {
        stripped.to_string()
    };
    let n: f64 = normalized.parse().ok()?;
    n.is_finite().then_some(n)
}

fn parse_quoted_string(s: &str) -> Option<String> {
    let t = s.trim();
    if t.len() < 2 || !t.starts_with('"') || !t.ends_with('"') {
        return None;
    }
    let inner = t.get(1..(t.len() - 1))?;
    let mut out = String::with_capacity(inner.len());
    let mut chars = inner.chars();
    while let Some(c) = chars.next() {
        if c == '\\' {
            match chars.next() {
                Some('n') => out.push('\n'),
                Some('r') => out.push('\r'),
                Some('t') => out.push('\t'),
                Some('"') => out.push('"'),
                Some('\\') => out.push('\\'),
                Some(other) => out.push(other),
                None => return None,
            }
        } else if c == '"' {
            // Unescaped quote inside means this is not a single string literal (e.g. `"a" + "b"`).
            return None;
        } else {
            out.push(c);
        }
    }
    Some(out)
}

fn split_top_level_commas(s: &str) -> Option<Vec<&str>> {
    let mut parts = Vec::new();
    let mut depth = 0usize;
    let mut in_str = false;
    let mut escaped = false;
    let mut start = 0usize;

    for (idx, ch) in s.char_indices() {
        if in_str {
            if escaped {
                escaped = false;
            } else if ch == '\\' {
                escaped = true;
            } else if ch == '"' {
                in_str = false;
            }
            continue;
        }
        match ch {
            '"' => in_str = true,
            '[' | '(' => depth += 1,
            ']' | ')' => {
                if depth == 0 {
                    return None;
                }
                depth -= 1;
            }
            ',' if depth == 0 => {
                parts.push(s.get(start..idx)?);
                start = idx + 1;
            }
            _ => {}
        }
    }
    if in_str || depth != 0 {
        return None;
    }
    parts.push(s.get(start..)?);
    Some(parts)
}

fn apply_trailing_annotation(param: &mut CustomizerParam, comment: &str) {
    let trimmed = comment.trim();
    if trimmed.is_empty() {
        return;
    }

    // 1. Bare integer on string parameter -> max string length (`// 16`).
    if param.param_type == ParamType::String {
        if let Ok(max_len) = trimmed.parse::<usize>() {
            param.max_length = Some(max_len);
            return;
        }
    }

    // 2. Bracketed annotation `[...]` (slider range, spinbox step, max length, or dropdown).
    if let Some(after_open) = trimmed.strip_prefix('[') {
        if let Some(close_idx) = find_matching_bracket(after_open) {
            if let Some(inside) = after_open.get(..close_idx) {
                let inside = inside.trim();
                let trailing_note = after_open
                    .get((close_idx + 1)..)
                    .map(str::trim)
                    .filter(|s| !s.is_empty());
                if param.description.is_none() {
                    if let Some(note) = trailing_note {
                        param.description = Some(note.to_string());
                    }
                }
                parse_bracket_annotation(param, inside);
                return;
            }
        }
    }

    // 3. Plain text trailing comment acts as fallback description if none preceded the line.
    if param.description.is_none() {
        param.description = Some(trimmed.to_string());
    }
}

fn find_matching_bracket(s: &str) -> Option<usize> {
    let mut in_str = false;
    let mut escaped = false;
    for (idx, ch) in s.char_indices() {
        if in_str {
            if escaped {
                escaped = false;
            } else if ch == '\\' {
                escaped = true;
            } else if ch == '"' {
                in_str = false;
            }
            continue;
        }
        if ch == '"' {
            in_str = true;
        } else if ch == ']' {
            return Some(idx);
        }
    }
    None
}

fn parse_bracket_annotation(param: &mut CustomizerParam, inside: &str) {
    if inside.is_empty() {
        return;
    }

    // Check for comma-separated dropdown options first (`[round, hex, square]` or `[0:Small, 1:Medium]`).
    let has_comma = has_top_level_comma(inside);

    if !has_comma {
        // String max length in brackets: `// [16]`
        if param.param_type == ParamType::String {
            if let Ok(max_len) = inside.parse::<usize>() {
                param.max_length = Some(max_len);
                return;
            }
        }

        // Check range syntax: `[min:max]` or `[min:step:max]` or single-value step `[step]`.
        if matches!(param.param_type, ParamType::Number | ParamType::Vector) {
            let colon_parts: Vec<&str> = inside.split(':').map(str::trim).collect();
            match colon_parts.as_slice() {
                [single] => {
                    if let Some(step) = parse_number_literal(single) {
                        param.step = Some(step);
                        return;
                    }
                }
                [min_s, max_s] => {
                    if let (Some(min_v), Some(max_v)) =
                        (parse_number_literal(min_s), parse_number_literal(max_s))
                    {
                        param.min = Some(min_v);
                        param.max = Some(max_v);
                        return;
                    }
                }
                [min_s, step_s, max_s] => {
                    if let (Some(min_v), Some(step_v), Some(max_v)) = (
                        parse_number_literal(min_s),
                        parse_number_literal(step_s),
                        parse_number_literal(max_s),
                    ) {
                        param.min = Some(min_v);
                        param.step = Some(step_v);
                        param.max = Some(max_v);
                        return;
                    }
                }
                _ => {}
            }
        }
    }

    // Parse as dropdown options (works for both multi-item and single-item labeled/unlabeled lists).
    let Some(items) = split_top_level_commas(inside) else {
        return;
    };
    let mut options = Vec::with_capacity(items.len());
    for raw_item in items {
        let item = raw_item.trim();
        if item.is_empty() {
            continue;
        }
        let (raw_val, raw_label) = split_option_value_label(item);
        let value = match param.param_type {
            ParamType::Number => {
                let Some(n) = parse_number_literal(raw_val) else {
                    return;
                };
                ParamValue::Number(n)
            }
            ParamType::String => {
                let s = parse_quoted_string(raw_val).unwrap_or_else(|| raw_val.to_string());
                ParamValue::String(s)
            }
            ParamType::Boolean => match raw_val {
                "true" => ParamValue::Bool(true),
                "false" => ParamValue::Bool(false),
                _ => return,
            },
            ParamType::Vector => return,
        };
        let label = match raw_label {
            Some(lbl) => parse_quoted_string(lbl).unwrap_or_else(|| lbl.to_string()),
            None => match &value {
                ParamValue::String(s) => s.clone(),
                ParamValue::Number(n) => format_compact_number(*n),
                ParamValue::Bool(b) => b.to_string(),
                ParamValue::Vector(_) => raw_val.to_string(),
            },
        };
        options.push(ParamOption { value, label });
    }
    if !options.is_empty() {
        param.options = Some(options);
    }
}

fn has_top_level_comma(s: &str) -> bool {
    let mut in_str = false;
    let mut escaped = false;
    for ch in s.chars() {
        if in_str {
            if escaped {
                escaped = false;
            } else if ch == '\\' {
                escaped = true;
            } else if ch == '"' {
                in_str = false;
            }
            continue;
        }
        if ch == '"' {
            in_str = true;
        } else if ch == ',' {
            return true;
        }
    }
    false
}

fn split_option_value_label(item: &str) -> (&str, Option<&str>) {
    let mut in_str = false;
    let mut escaped = false;
    for (idx, ch) in item.char_indices() {
        if in_str {
            if escaped {
                escaped = false;
            } else if ch == '\\' {
                escaped = true;
            } else if ch == '"' {
                in_str = false;
            }
            continue;
        }
        if ch == '"' {
            in_str = true;
        } else if ch == ':' {
            let val = item.get(..idx).map(str::trim).unwrap_or(item);
            let lbl = item.get((idx + 1)..).map(str::trim);
            return (val, lbl.filter(|l| !l.is_empty()));
        }
    }
    (item.trim(), None)
}

fn format_compact_number(n: f64) -> String {
    if (n - n.round()).abs() < 1e-12 && n.abs() < 1e15 {
        format!("{}", n.round() as i64)
    } else {
        format!("{n}")
    }
}
