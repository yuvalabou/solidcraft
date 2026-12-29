//! Pure-Rust, crash-safe pricing formula template & expression evaluator.

use serde::{Deserialize, Serialize};

/// Supported pricing formula templates for post-processing and custom rules.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum FormulaTemplate {
    /// `max(min_fee, base + area * rate)`
    #[default]
    Standard,
    /// `max(min_fee, base)`
    FlatPerPart,
    /// `max(min_fee, area * rate)`
    AreaOnly,
    /// `max(min_fee, base + volume * rate)`
    VolumeBased,
    /// `max(min_fee, base + bbox_vol * rate)`
    BoundingBoxVolume,
    /// User-defined arithmetic expression (e.g. `"base + area * rate * 0.9"`).
    Custom(String),
}

impl FormulaTemplate {
    /// Human-readable label for dropdown menus.
    pub fn label(&self) -> &'static str {
        match self {
            Self::Standard => "Standard (base + area * rate)",
            Self::FlatPerPart => "Flat per part (base)",
            Self::AreaOnly => "Area only (area * rate)",
            Self::VolumeBased => "Volume-based (base + volume * rate)",
            Self::BoundingBoxVolume => "BBox volume (base + bbox_vol * rate)",
            Self::Custom(_) => "Custom formula",
        }
    }

    /// All preset variants (with an example expression for `Custom`).
    pub fn all_presets() -> [Self; 6] {
        [
            Self::Standard,
            Self::FlatPerPart,
            Self::AreaOnly,
            Self::VolumeBased,
            Self::BoundingBoxVolume,
            Self::Custom("base + area * rate".to_owned()),
        ]
    }

    /// Evaluate the template against `ctx`, falling back to `Standard` if a custom
    /// expression is invalid or evaluates to a non-finite value.
    pub fn evaluate(&self, ctx: &FormulaContext) -> f64 {
        let raw = match self {
            Self::Standard => ctx.base + ctx.area * ctx.rate,
            Self::FlatPerPart => ctx.base,
            Self::AreaOnly => ctx.area * ctx.rate,
            Self::VolumeBased => ctx.base + ctx.volume * ctx.rate,
            Self::BoundingBoxVolume => ctx.base + ctx.bbox_vol * ctx.rate,
            Self::Custom(expr) => match eval_formula(expr, ctx) {
                Ok(v) if v.is_finite() => v,
                _ => ctx.base + ctx.area * ctx.rate,
            },
        };
        let finite = if raw.is_finite() { raw.max(0.0) } else { 0.0 };
        let min_fee = if ctx.min_fee.is_finite() {
            ctx.min_fee.max(0.0)
        } else {
            0.0
        };
        finite.max(min_fee)
    }
}

/// Variable bindings passed into [`FormulaTemplate::evaluate`] and [`eval_formula`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FormulaContext {
    pub base: f64,
    pub rate: f64,
    pub min_fee: f64,
    pub area: f64,
    pub volume: f64,
    pub bbox_vol: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub qty: f64,
    pub build_qty: f64,
    pub hw: f64,
    pub labor: f64,
    /// Number of dimensions to inspect (inspection formulas).
    pub dims: f64,
    /// SLA overhang surface area needing supports (cm²).
    pub support_area: f64,
    /// SLA estimated support resin volume (cm³).
    pub support_vol: f64,
    /// SLA projected support shadow footprint area on the build plate (cm²).
    pub shadow_area: f64,
}

impl FormulaContext {
    fn lookup(&self, ident: &str) -> Option<f64> {
        match ident.to_ascii_lowercase().as_str() {
            "base" => Some(self.base),
            "rate" => Some(self.rate),
            "min_fee" => Some(self.min_fee),
            "area" => Some(self.area),
            "volume" | "vol" => Some(self.volume),
            "bbox_vol" | "bbox" => Some(self.bbox_vol),
            "x" => Some(self.x),
            "y" => Some(self.y),
            "z" => Some(self.z),
            "qty" => Some(self.qty),
            "build_qty" | "n" => Some(self.build_qty),
            "hw" => Some(self.hw),
            "labor" => Some(self.labor),
            "dims" | "dim" => Some(self.dims),
            "support_area" => Some(self.support_area),
            "support_vol" => Some(self.support_vol),
            "shadow_area" => Some(self.shadow_area),
            _ => None,
        }
    }
}

/// Validate a custom formula expression against [`FormulaContext::default()`].
pub fn validate_formula(expr: &str) -> std::result::Result<(), String> {
    let trimmed = expr.trim();
    if trimmed.is_empty() {
        return Err("Formula cannot be empty".to_owned());
    }
    let test_ctx = FormulaContext {
        base: 10.0,
        rate: 0.1,
        min_fee: 0.0,
        area: 50.0,
        volume: 20.0,
        bbox_vol: 40.0,
        x: 40.0,
        y: 30.0,
        z: 20.0,
        qty: 5.0,
        build_qty: 10.0,
        hw: 1.0,
        labor: 2.0,
        dims: 3.0,
        support_area: 12.0,
        support_vol: 4.5,
        shadow_area: 10.0,
    };
    let val = eval_formula(trimmed, &test_ctx)?;
    if !val.is_finite() {
        return Err("Formula produced a non-finite value".to_owned());
    }
    Ok(())
}

/// Evaluate a pricing formula expression safely without panicking.
pub fn eval_formula(expr: &str, ctx: &FormulaContext) -> std::result::Result<f64, String> {
    let tokens = tokenize(expr)?;
    if tokens.is_empty() {
        return Err("Empty expression".to_owned());
    }
    let mut parser = Parser {
        tokens: &tokens,
        pos: 0,
        ctx,
        depth: 0,
    };
    let val = parser.parse_expr()?;
    if parser.pos < parser.tokens.len() {
        return Err("Unexpected trailing tokens".to_owned());
    }
    if !val.is_finite() {
        return Err("Result is not finite".to_owned());
    }
    Ok(val)
}

#[derive(Debug, Clone, PartialEq)]
enum Token {
    Num(f64),
    Ident(String),
    Plus,
    Minus,
    Star,
    Slash,
    Caret,
    LParen,
    RParen,
    Comma,
}

fn tokenize(expr: &str) -> std::result::Result<Vec<Token>, String> {
    let mut tokens = Vec::new();
    let bytes = expr.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        let ch = bytes[i] as char;
        if ch.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        match ch {
            '+' => {
                tokens.push(Token::Plus);
                i += 1;
            }
            '-' => {
                tokens.push(Token::Minus);
                i += 1;
            }
            '*' => {
                tokens.push(Token::Star);
                i += 1;
            }
            '/' => {
                tokens.push(Token::Slash);
                i += 1;
            }
            '^' => {
                tokens.push(Token::Caret);
                i += 1;
            }
            '(' => {
                tokens.push(Token::LParen);
                i += 1;
            }
            ')' => {
                tokens.push(Token::RParen);
                i += 1;
            }
            ',' => {
                tokens.push(Token::Comma);
                i += 1;
            }
            c if c.is_ascii_digit() || c == '.' => {
                let start = i;
                let mut seen_dot = c == '.';
                i += 1;
                while i < bytes.len() {
                    let nc = bytes[i] as char;
                    if nc.is_ascii_digit() {
                        i += 1;
                    } else if nc == '.' && !seen_dot {
                        seen_dot = true;
                        i += 1;
                    } else {
                        break;
                    }
                }
                let slice = &expr[start..i];
                let num: f64 = slice
                    .parse()
                    .map_err(|_| format!("Invalid number '{slice}'"))?;
                tokens.push(Token::Num(num));
            }
            c if c.is_ascii_alphabetic() || c == '_' => {
                let start = i;
                i += 1;
                while i < bytes.len() {
                    let nc = bytes[i] as char;
                    if nc.is_ascii_alphanumeric() || nc == '_' {
                        i += 1;
                    } else {
                        break;
                    }
                }
                tokens.push(Token::Ident(expr[start..i].to_owned()));
            }
            other => {
                return Err(format!("Unexpected character '{other}'"));
            }
        }
    }
    Ok(tokens)
}

const MAX_PARSE_DEPTH: usize = 64;

struct Parser<'a> {
    tokens: &'a [Token],
    pos: usize,
    ctx: &'a FormulaContext,
    depth: usize,
}

impl<'a> Parser<'a> {
    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.pos)
    }

    fn next(&mut self) -> Option<&Token> {
        let tok = self.tokens.get(self.pos);
        if tok.is_some() {
            self.pos += 1;
        }
        tok
    }

    fn parse_expr(&mut self) -> std::result::Result<f64, String> {
        self.depth += 1;
        if self.depth > MAX_PARSE_DEPTH {
            self.depth -= 1;
            return Err("Expression too deeply nested".to_owned());
        }
        let res = self.parse_add_sub();
        self.depth -= 1;
        res
    }

    fn parse_add_sub(&mut self) -> std::result::Result<f64, String> {
        let mut lhs = self.parse_mul_div()?;
        while let Some(tok) = self.peek() {
            match tok {
                Token::Plus => {
                    self.next();
                    lhs += self.parse_mul_div()?;
                }
                Token::Minus => {
                    self.next();
                    lhs -= self.parse_mul_div()?;
                }
                _ => break,
            }
        }
        Ok(lhs)
    }

    fn parse_mul_div(&mut self) -> std::result::Result<f64, String> {
        let mut lhs = self.parse_power()?;
        while let Some(tok) = self.peek() {
            match tok {
                Token::Star => {
                    self.next();
                    lhs *= self.parse_power()?;
                }
                Token::Slash => {
                    self.next();
                    let rhs = self.parse_power()?;
                    if rhs.abs() < 1e-12 {
                        return Err("Division by zero".to_owned());
                    }
                    lhs /= rhs;
                }
                _ => break,
            }
        }
        Ok(lhs)
    }

    fn parse_power(&mut self) -> std::result::Result<f64, String> {
        let base = self.parse_unary()?;
        if matches!(self.peek(), Some(Token::Caret)) {
            self.next();
            self.depth += 1;
            if self.depth > MAX_PARSE_DEPTH {
                self.depth -= 1;
                return Err("Expression too deeply nested".to_owned());
            }
            let exp_res = self.parse_power();
            self.depth -= 1;
            let exp = exp_res?;
            let res = base.powf(exp);
            if !res.is_finite() {
                return Err("Power produced non-finite value".to_owned());
            }
            return Ok(res);
        }
        Ok(base)
    }

    fn parse_unary(&mut self) -> std::result::Result<f64, String> {
        let mut neg = false;
        while let Some(tok) = self.peek() {
            match tok {
                Token::Plus => {
                    self.next();
                }
                Token::Minus => {
                    self.next();
                    neg = !neg;
                }
                _ => break,
            }
        }
        let val = self.parse_primary()?;
        Ok(if neg { -val } else { val })
    }

    fn parse_primary(&mut self) -> std::result::Result<f64, String> {
        let tok = self
            .next()
            .cloned()
            .ok_or_else(|| "Unexpected end of expression".to_owned())?;
        match tok {
            Token::Num(v) => Ok(v),
            Token::LParen => {
                let inner = self.parse_expr()?;
                match self.next() {
                    Some(Token::RParen) => Ok(inner),
                    _ => Err("Expected closing ')'".to_owned()),
                }
            }
            Token::Ident(name) => {
                if matches!(self.peek(), Some(Token::LParen)) {
                    self.next();
                    let mut args = Vec::new();
                    if !matches!(self.peek(), Some(Token::RParen)) {
                        loop {
                            args.push(self.parse_expr()?);
                            match self.peek() {
                                Some(Token::Comma) => {
                                    self.next();
                                }
                                Some(Token::RParen) => break,
                                _ => return Err("Expected ',' or ')' in function call".to_owned()),
                            }
                        }
                    }
                    self.next();
                    eval_function(&name, &args)
                } else {
                    self.ctx
                        .lookup(&name)
                        .ok_or_else(|| format!("Unknown variable '{name}'"))
                }
            }
            _ => Err("Expected number, variable, or '('".to_owned()),
        }
    }
}

fn eval_function(name: &str, args: &[f64]) -> std::result::Result<f64, String> {
    match name.to_ascii_lowercase().as_str() {
        "min" if args.len() == 2 => Ok(args[0].min(args[1])),
        "max" if args.len() == 2 => Ok(args[0].max(args[1])),
        "round" if args.len() == 1 => Ok(args[0].round()),
        "ceil" if args.len() == 1 => Ok(args[0].ceil()),
        "floor" if args.len() == 1 => Ok(args[0].floor()),
        "abs" if args.len() == 1 => Ok(args[0].abs()),
        "clamp" if args.len() == 3 => {
            if args.iter().any(|v| !v.is_finite()) {
                return Err("Non-finite argument to 'clamp'".to_owned());
            }
            let lo = args[1].min(args[2]);
            let hi = args[1].max(args[2]);
            Ok(args[0].clamp(lo, hi))
        }
        "min" | "max" => Err(format!("'{name}' expects 2 arguments")),
        "round" | "ceil" | "floor" | "abs" => Err(format!("'{name}' expects 1 argument")),
        "clamp" => Err("'clamp' expects 3 arguments".to_owned()),
        _ => Err(format!("Unknown function '{name}'")),
    }
}
