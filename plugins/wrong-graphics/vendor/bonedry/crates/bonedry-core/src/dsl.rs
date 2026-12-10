use crate::d2::Vec2;
pub use crate::dsl_spec::{
    render_gbnf, render_spec, SpecTopic, OPERATOR_NAMES, SPEC_CORE as SPEC_REFERENCE,
};
use crate::math::Vec3;

#[derive(Debug, Clone)]
pub struct Program {
    pub stmts: Vec<Stmt>,
}

#[derive(Debug, Clone)]
pub enum Stmt {
    Assign { name: String, expr: PipeExpr },
    Expr(PipeExpr),
}

#[derive(Debug, Clone)]
pub struct PipeExpr {
    pub stages: Vec<CallExpr>,
}

#[derive(Debug, Clone)]
pub struct CallExpr {
    pub name: String,
    pub is_bare_ident: bool,
    pub args: Vec<Arg>,
}

#[derive(Debug, Clone)]
pub struct Arg {
    pub key: Option<String>,
    pub value: Value,
}

#[derive(Debug, Clone)]
pub enum Value {
    Number(f64),
    Bool(bool),
    Str(String),
    Ident(String),
    Tuple(Vec<Value>),
    List(Vec<Value>),
}

impl Value {
    pub fn as_f64(&self) -> Result<f64, String> {
        match self {
            Value::Number(n) => Ok(*n),
            _ => Err(format!("expected number, got {self:?}")),
        }
    }

    pub fn as_bool(&self) -> Result<bool, String> {
        match self {
            Value::Bool(b) => Ok(*b),
            _ => Err(format!("expected bool, got {self:?}")),
        }
    }

    pub fn as_str(&self) -> Result<&str, String> {
        match self {
            Value::Str(s) | Value::Ident(s) => Ok(s.as_str()),
            _ => Err(format!("expected string/ident, got {self:?}")),
        }
    }

    pub fn as_vec2(&self) -> Result<Vec2, String> {
        match self {
            Value::Tuple(v) if v.len() == 2 => Ok(Vec2::new(v[0].as_f64()?, v[1].as_f64()?)),
            _ => Err(format!("expected 2-tuple (x,y), got {self:?}")),
        }
    }

    pub fn as_vec3(&self) -> Result<Vec3, String> {
        match self {
            Value::Tuple(v) if v.len() == 3 => {
                Ok(Vec3::new(v[0].as_f64()?, v[1].as_f64()?, v[2].as_f64()?))
            }
            _ => Err(format!("expected 3-tuple (x,y,z), got {self:?}")),
        }
    }

    pub fn as_pair_f64(&self) -> Result<(f64, f64), String> {
        match self {
            Value::Tuple(v) if v.len() == 2 => Ok((v[0].as_f64()?, v[1].as_f64()?)),
            _ => Err(format!("expected 2-tuple (a,b), got {self:?}")),
        }
    }

    pub fn as_list(&self) -> Result<&[Value], String> {
        match self {
            Value::List(v) => Ok(v.as_slice()),
            _ => Err(format!("expected list [...], got {self:?}")),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Tok {
    Ident(String),
    Str(String),
    Num(f64),
    LParen,
    RParen,
    LBracket,
    RBracket,
    Comma,
    Eq,
    Pipe,
    Plus,
    Minus,
    Star,
    Slash,
    Newline,
    Semi,
    Eof,
}

fn tokenize(src: &str) -> Result<Vec<Tok>, String> {
    let bytes = src.as_bytes();
    let mut i = 0;
    let mut toks = Vec::new();
    while i < bytes.len() {
        let b = bytes[i];
        match b {
            b' ' | b'\t' | b'\r' => i += 1,
            b'\n' => {
                toks.push(Tok::Newline);
                i += 1;
            }
            b';' => {
                toks.push(Tok::Semi);
                i += 1;
            }
            b'/' if i + 1 < bytes.len() && bytes[i + 1] == b'/' => {
                i += 2;
                while i < bytes.len() && bytes[i] != b'\n' {
                    i += 1;
                }
            }
            b'#' => {
                i += 1;
                while i < bytes.len() && bytes[i] != b'\n' {
                    i += 1;
                }
            }
            b'(' => {
                toks.push(Tok::LParen);
                i += 1;
            }
            b')' => {
                toks.push(Tok::RParen);
                i += 1;
            }
            b'[' => {
                toks.push(Tok::LBracket);
                i += 1;
            }
            b']' => {
                toks.push(Tok::RBracket);
                i += 1;
            }
            b',' => {
                toks.push(Tok::Comma);
                i += 1;
            }
            b'=' => {
                toks.push(Tok::Eq);
                i += 1;
            }
            b'|' => {
                toks.push(Tok::Pipe);
                i += 1;
            }
            b'+' => {
                toks.push(Tok::Plus);
                i += 1;
            }
            b'-' => {
                toks.push(Tok::Minus);
                i += 1;
            }
            b'*' => {
                toks.push(Tok::Star);
                i += 1;
            }
            b'/' => {
                toks.push(Tok::Slash);
                i += 1;
            }
            b'"' => {
                i += 1;
                let start = i;
                while i < bytes.len() && bytes[i] != b'"' {
                    if bytes[i] == b'\n' {
                        return Err("unterminated string literal".into());
                    }
                    i += 1;
                }
                if i >= bytes.len() {
                    return Err("unterminated string literal".into());
                }
                let s = std::str::from_utf8(&bytes[start..i])
                    .map_err(|e| e.to_string())?
                    .to_string();
                toks.push(Tok::Str(s));
                i += 1;
            }
            c if c.is_ascii_digit() => {
                let start = i;
                while i < bytes.len()
                    && (bytes[i].is_ascii_digit()
                        || bytes[i] == b'.'
                        || bytes[i] == b'e'
                        || bytes[i] == b'E'
                        || ((bytes[i] == b'+' || bytes[i] == b'-')
                            && i > start
                            && (bytes[i - 1] == b'e' || bytes[i - 1] == b'E')))
                {
                    i += 1;
                }
                let s = std::str::from_utf8(&bytes[start..i]).map_err(|e| e.to_string())?;
                let n: f64 = s.parse().map_err(|_| format!("invalid number '{s}'"))?;
                toks.push(Tok::Num(n));
            }
            c if c.is_ascii_alphabetic() || c == b'_' => {
                let start = i;
                while i < bytes.len()
                    && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_')
                {
                    i += 1;
                }
                let s = std::str::from_utf8(&bytes[start..i])
                    .map_err(|e| e.to_string())?
                    .to_string();
                toks.push(Tok::Ident(s));
            }
            other => {
                return Err(format!("unexpected character '{}' in DSL", other as char));
            }
        }
    }
    toks.push(Tok::Eof);
    Ok(toks)
}

struct Parser {
    toks: Vec<Tok>,
    pos: usize,
}

impl Parser {
    fn peek(&self) -> &Tok {
        self.toks.get(self.pos).unwrap_or(&Tok::Eof)
    }

    fn peek_non_nl(&self) -> &Tok {
        let mut p = self.pos;
        while matches!(self.toks.get(p), Some(Tok::Newline)) {
            p += 1;
        }
        self.toks.get(p).unwrap_or(&Tok::Eof)
    }

    fn bump(&mut self) -> Tok {
        let t = self.peek().clone();
        if self.pos < self.toks.len() {
            self.pos += 1;
        }
        t
    }

    fn skip_seps(&mut self) {
        while matches!(self.peek(), Tok::Newline | Tok::Semi) {
            self.bump();
        }
    }

    fn skip_nls(&mut self) {
        while matches!(self.peek(), Tok::Newline) {
            self.bump();
        }
    }

    fn parse_program(&mut self) -> Result<Program, String> {
        let mut stmts = Vec::new();
        self.skip_seps();
        while !matches!(self.peek(), Tok::Eof) {
            let stmt = self.parse_stmt()?;
            stmts.push(stmt);
            self.skip_seps();
        }
        Ok(Program { stmts })
    }

    fn parse_stmt(&mut self) -> Result<Stmt, String> {
        if let Tok::Ident(name) = self.peek().clone() {
            if matches!(self.toks.get(self.pos + 1), Some(Tok::Eq)) {
                self.bump();
                self.bump();
                self.skip_nls();
                let expr = self.parse_pipe_expr()?;
                return Ok(Stmt::Assign { name, expr });
            }
        }
        Ok(Stmt::Expr(self.parse_pipe_expr()?))
    }

    fn parse_pipe_expr(&mut self) -> Result<PipeExpr, String> {
        let mut stages = vec![self.parse_call_expr()?];
        while matches!(self.peek_non_nl(), Tok::Pipe) {
            self.skip_nls();
            self.bump(); // '|'
            self.skip_nls();
            stages.push(self.parse_call_expr()?);
        }
        Ok(PipeExpr { stages })
    }

    fn parse_call_expr(&mut self) -> Result<CallExpr, String> {
        let name = match self.bump() {
            Tok::Ident(s) => s,
            other => return Err(format!("expected identifier, got {other:?}")),
        };
        if matches!(self.peek(), Tok::LParen) {
            self.bump();
            let mut args = Vec::new();
            self.skip_nls();
            while !matches!(self.peek(), Tok::RParen | Tok::Eof) {
                args.push(self.parse_arg()?);
                self.skip_nls();
                if matches!(self.peek(), Tok::Comma) {
                    self.bump();
                    self.skip_nls();
                } else {
                    break;
                }
            }
            if !matches!(self.bump(), Tok::RParen) {
                return Err(format!("expected ')' closing call to '{name}'"));
            }
            Ok(CallExpr { name, is_bare_ident: false, args })
        } else {
            Ok(CallExpr { name, is_bare_ident: true, args: Vec::new() })
        }
    }

    fn parse_arg(&mut self) -> Result<Arg, String> {
        if let Tok::Ident(k) = self.peek().clone() {
            if matches!(self.toks.get(self.pos + 1), Some(Tok::Eq)) {
                self.bump();
                self.bump();
                self.skip_nls();
                let value = self.parse_value()?;
                return Ok(Arg { key: Some(k), value });
            }
        }
        let value = self.parse_value()?;
        Ok(Arg { key: None, value })
    }

    fn parse_value(&mut self) -> Result<Value, String> {
        self.skip_nls();
        match self.peek().clone() {
            Tok::Str(s) => {
                self.bump();
                Ok(Value::Str(s))
            }
            Tok::LBracket => {
                self.bump();
                let mut items = Vec::new();
                self.skip_nls();
                while !matches!(self.peek(), Tok::RBracket | Tok::Eof) {
                    items.push(self.parse_value()?);
                    self.skip_nls();
                    if matches!(self.peek(), Tok::Comma) {
                        self.bump();
                        self.skip_nls();
                    } else {
                        break;
                    }
                }
                if !matches!(self.bump(), Tok::RBracket) {
                    return Err("expected ']'".into());
                }
                Ok(Value::List(items))
            }
            Tok::LParen => {
                // Distinguish tuple `(a, b, ...)` from parenthesized arithmetic `(a + b)`.
                let saved = self.pos;
                self.bump();
                self.skip_nls();
                let first = self.parse_value()?;
                self.skip_nls();
                if matches!(self.peek(), Tok::Comma) {
                    let mut elems = vec![first];
                    while matches!(self.peek(), Tok::Comma) {
                        self.bump();
                        self.skip_nls();
                        if matches!(self.peek(), Tok::RParen) {
                            break;
                        }
                        elems.push(self.parse_value()?);
                        self.skip_nls();
                    }
                    if !matches!(self.bump(), Tok::RParen) {
                        return Err("expected ')' closing tuple".into());
                    }
                    Ok(Value::Tuple(elems))
                } else {
                    self.pos = saved;
                    Ok(Value::Number(self.parse_num_expr()?))
                }
            }
            Tok::Ident(ref s) if s == "true" => {
                self.bump();
                Ok(Value::Bool(true))
            }
            Tok::Ident(ref s) if s == "false" => {
                self.bump();
                Ok(Value::Bool(false))
            }
            Tok::Ident(ref s)
                if matches!(
                    s.as_str(),
                    "pi" | "sin" | "cos" | "sqrt" | "abs" | "min" | "max"
                ) =>
            {
                Ok(Value::Number(self.parse_num_expr()?))
            }
            Tok::Ident(s) => {
                self.bump();
                Ok(Value::Ident(s))
            }
            Tok::Num(_) | Tok::Minus | Tok::Plus => Ok(Value::Number(self.parse_num_expr()?)),
            other => Err(format!("unexpected token in value: {other:?}")),
        }
    }

    fn parse_num_expr(&mut self) -> Result<f64, String> {
        let mut lhs = self.parse_term()?;
        loop {
            match self.peek() {
                Tok::Plus => {
                    self.bump();
                    lhs += self.parse_term()?;
                }
                Tok::Minus => {
                    self.bump();
                    lhs -= self.parse_term()?;
                }
                _ => break,
            }
        }
        Ok(lhs)
    }

    fn parse_term(&mut self) -> Result<f64, String> {
        let mut lhs = self.parse_factor()?;
        loop {
            match self.peek() {
                Tok::Star => {
                    self.bump();
                    lhs *= self.parse_factor()?;
                }
                Tok::Slash => {
                    self.bump();
                    let rhs = self.parse_factor()?;
                    if rhs.abs() < 1e-18 {
                        return Err("division by zero in DSL expression".into());
                    }
                    lhs /= rhs;
                }
                _ => break,
            }
        }
        Ok(lhs)
    }

    fn parse_factor(&mut self) -> Result<f64, String> {
        match self.bump() {
            Tok::Minus => Ok(-self.parse_factor()?),
            Tok::Plus => self.parse_factor(),
            Tok::Num(n) => Ok(n),
            Tok::LParen => {
                let v = self.parse_num_expr()?;
                if !matches!(self.bump(), Tok::RParen) {
                    return Err("expected ')'".into());
                }
                Ok(v)
            }
            Tok::Ident(s) if s == "pi" => Ok(std::f64::consts::PI),
            Tok::Ident(func) => {
                if !matches!(self.bump(), Tok::LParen) {
                    return Err(format!("expected '(' after math function '{func}'"));
                }
                let mut args = vec![self.parse_num_expr()?];
                while matches!(self.peek(), Tok::Comma) {
                    self.bump();
                    args.push(self.parse_num_expr()?);
                }
                if !matches!(self.bump(), Tok::RParen) {
                    return Err(format!("expected ')' after '{func}' arguments"));
                }
                match func.as_str() {
                    "sin" => Ok(args[0].sin()),
                    "cos" => Ok(args[0].cos()),
                    "sqrt" => Ok(args[0].sqrt()),
                    "abs" => Ok(args[0].abs()),
                    "min" if args.len() == 2 => Ok(args[0].min(args[1])),
                    "max" if args.len() == 2 => Ok(args[0].max(args[1])),
                    _ => Err(format!("unknown math function '{func}'")),
                }
            }
            other => Err(format!("expected numeric factor, got {other:?}")),
        }
    }
}

pub fn parse_program(src: &str) -> Result<Program, String> {
    let toks = tokenize(src)?;
    let mut parser = Parser { toks, pos: 0 };
    parser.parse_program()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_multiline_pipe_script() {
        let src = r#"
units("m")
asm = assembly()
  | part_box("base", size=(0.3, 0.3, 0.1), at=(0, 0, 0.05))
  | part_cyl("arm", r=0.04, h=0.4, axis=z, at=(0, 0, 0.3))
rig = asm
  | rig_from_parts(root="base")
  | joint("shoulder", parent="base", child="arm", type="hinge", anchor=(0,0,0.1), axis=(0,1,0), range=(-90, 90))
  | auto_inertia(density=2700)
clip = animate(rig, duration=2.0, fps=60, loop=true)
  | actuate("shoulder", from=-45, to=45, ease="cubic", cyclic=true)
  | smooth(mode="spring", halflife=0.05)
export(rig, clip, out=["strip.png", "arm.glb", "arm.mjcf", "arm.urdf"])
"#;
        let prog = parse_program(src).expect("should parse");
        assert_eq!(prog.stmts.len(), 5);
    }
}
