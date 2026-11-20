// SPDX-License-Identifier: AGPL-3.0-or-later
//! A small LaTeX-like markup for formulas and numeric substitutions.
//!
//! The markup is parsed into a tree of [`Node`]s that the UI lays out like a textbook
//! (stacked fractions, radicals, scripts, growing parentheses) and that can also be turned back
//! into a single-line Unicode string ([`to_plain`]) for text-only places.
//!
//! Supported syntax (whitespace is ignored outside `\text{}`):
//! - groups `{...}`, scripts `x^{2}`, `x_{i}`, `x_{i}^{2}` (a script without braces takes one
//!   character or one command),
//! - `\frac{a}{b}`, `\sqrt{x}`, `\text{...}` (upright text, spaces kept), `\left( ... \right)`,
//! - plain `(...)` and `[...]` pairs are matched automatically and grow with their content,
//! - Greek letters (`\rho`, `\Delta`, ...), `\cdot`, `\times`, `\pm`, `\le`, `\ge`, `\approx`,
//!   `\neq`, `\Rightarrow`, `\sum`, `\infty`, `\deg`, `\partial`, `\sin`, `\cos`, `\tan`,
//!   `\log`, `\ln`, `\exp`,
//! - spaces `\,` `\;` `\:` `\ ` `\quad` `\qquad`, escapes `\_` `\%` `\{` `\}` `\&`,
//! - `\\` starts a new line and `&` marks an alignment point.
//!
//! Unicode math characters (`ρ`, `·`, `−`, `≤`, ...) may be written directly. `%` is an
//! ordinary character (there are no comments). Errors are reported, never panicked on.

use std::fmt;

/// Spacing class of a leaf symbol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AtomKind {
    /// Letters forming a variable name (`x`, `MAC`, `ρ`).
    Ident,
    /// A number (`3.14`).
    Num,
    /// Other ordinary symbols (`/`, `%`, `°`, `∞`).
    Ord,
    /// Binary operator (`+`, `−`, `·`, `×`).
    Bin,
    /// Relation (`=`, `≤`, `≈`).
    Rel,
    /// Punctuation (`,`, `;`, `:`).
    Punct,
    /// Unmatched opening bracket.
    Open,
    /// Unmatched closing bracket.
    Close,
    /// Operator name written upright (`sin`, `log`).
    OpName,
    /// Large operator (`∑`).
    Large,
    /// Upright text from `\text{}`.
    Text,
}

/// One node of a parsed formula.
#[derive(Clone, Debug, PartialEq)]
pub enum Node {
    Atom(AtomKind, String),
    /// Horizontal space in em.
    Space(f32),
    Group(Vec<Node>),
    Frac(Vec<Node>, Vec<Node>),
    Sqrt(Vec<Node>),
    Scripts {
        base: Box<Node>,
        sub: Option<Vec<Node>>,
        sup: Option<Vec<Node>>,
    },
    /// Bracket pair growing with its body; `' '` means no visible bracket on that side.
    Delim {
        open: char,
        close: char,
        body: Vec<Node>,
    },
    Align,
    NewLine,
}

/// Why a markup string could not be parsed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParseError {
    pub pos: usize,
    pub msg: &'static str,
}

impl fmt::Display for ParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} at char {}", self.msg, self.pos)
    }
}

impl std::error::Error for ParseError {}

const MAX_DEPTH: usize = 64;

#[derive(Clone, Copy, PartialEq, Eq)]
enum End {
    Eof,
    Brace,
    Right,
}

struct Parser {
    chars: Vec<char>,
    i: usize,
    depth: usize,
}

/// Parses markup into nodes.
pub fn parse(src: &str) -> Result<Vec<Node>, ParseError> {
    let mut p = Parser {
        chars: src.chars().collect(),
        i: 0,
        depth: 0,
    };
    p.seq(End::Eof)
}

fn greek(name: &str) -> Option<char> {
    Some(match name {
        "alpha" => 'α',
        "beta" => 'β',
        "gamma" => 'γ',
        "delta" => 'δ',
        "epsilon" | "varepsilon" => 'ε',
        "zeta" => 'ζ',
        "eta" => 'η',
        "theta" => 'θ',
        "kappa" => 'κ',
        "lambda" => 'λ',
        "mu" => 'μ',
        "nu" => 'ν',
        "xi" => 'ξ',
        "pi" => 'π',
        "rho" => 'ρ',
        "sigma" => 'σ',
        "tau" => 'τ',
        "phi" | "varphi" => 'φ',
        "chi" => 'χ',
        "psi" => 'ψ',
        "omega" => 'ω',
        "Gamma" => 'Γ',
        "Delta" => 'Δ',
        "Theta" => 'Θ',
        "Lambda" => 'Λ',
        "Pi" => 'Π',
        "Sigma" => 'Σ',
        "Phi" => 'Φ',
        "Psi" => 'Ψ',
        "Omega" => 'Ω',
        _ => return None,
    })
}

fn is_greek(c: char) -> bool {
    ('\u{0391}'..='\u{03A9}').contains(&c) || ('\u{03B1}'..='\u{03C9}').contains(&c)
}

fn classify(c: char) -> Node {
    let (kind, s) = match c {
        '+' | '±' | '∓' | '×' | '÷' => (AtomKind::Bin, c.to_string()),
        '-' | '−' => (AtomKind::Bin, "−".to_string()),
        '*' | '·' | '⋅' => (AtomKind::Bin, "·".to_string()),
        '=' | '<' | '>' | '≤' | '≥' | '≈' | '≠' | '⇒' | '→' | '∝' => {
            (AtomKind::Rel, c.to_string())
        }
        ',' | ';' | ':' | '!' | '?' => (AtomKind::Punct, c.to_string()),
        '(' | '[' => (AtomKind::Open, c.to_string()),
        ')' | ']' => (AtomKind::Close, c.to_string()),
        '∑' => (AtomKind::Large, c.to_string()),
        c if is_greek(c) => (AtomKind::Ident, c.to_string()),
        _ => (AtomKind::Ord, c.to_string()),
    };
    Node::Atom(kind, s)
}

fn matching_open(close: char) -> char {
    if close == ')' { '(' } else { '[' }
}

impl Parser {
    fn peek(&self) -> Option<char> {
        self.chars.get(self.i).copied()
    }

    fn err(&self, msg: &'static str) -> ParseError {
        ParseError { pos: self.i, msg }
    }

    fn skip_ws(&mut self) {
        while self.peek().is_some_and(char::is_whitespace) {
            self.i += 1;
        }
    }

    fn seq(&mut self, end: End) -> Result<Vec<Node>, ParseError> {
        self.depth += 1;
        if self.depth > MAX_DEPTH {
            return Err(self.err("nesting too deep"));
        }
        let mut out: Vec<Node> = Vec::new();
        // Positions in `out` of still-open plain brackets.
        let mut opens: Vec<(usize, char)> = Vec::new();
        loop {
            self.skip_ws();
            let Some(c) = self.peek() else {
                if end == End::Eof {
                    break;
                }
                return Err(self.err(if end == End::Brace {
                    "missing }"
                } else {
                    "\\left without \\right"
                }));
            };
            match c {
                '}' => {
                    if end == End::Brace {
                        self.i += 1;
                        break;
                    }
                    return Err(self.err("unexpected }"));
                }
                '{' => {
                    self.i += 1;
                    let g = self.seq(End::Brace)?;
                    out.push(Node::Group(g));
                }
                '^' | '_' => {
                    self.i += 1;
                    let arg = self.script_arg()?;
                    self.attach(&mut out, c == '^', arg)?;
                }
                '&' => {
                    self.i += 1;
                    out.push(Node::Align);
                }
                '\\' => {
                    if end == End::Right && self.at_command("right") {
                        break;
                    }
                    let nodes = self.command()?;
                    out.extend(nodes);
                }
                c if c.is_ascii_digit()
                    || (c == '.'
                        && self.chars.get(self.i + 1).is_some_and(char::is_ascii_digit)) =>
                {
                    let start = self.i;
                    while self.peek().is_some_and(|d| d.is_ascii_digit() || d == '.') {
                        self.i += 1;
                    }
                    let s: String = self.chars[start..self.i].iter().collect();
                    out.push(Node::Atom(AtomKind::Num, s));
                }
                c if c.is_ascii_alphabetic() => {
                    let start = self.i;
                    while self.peek().is_some_and(|d| d.is_ascii_alphabetic()) {
                        self.i += 1;
                    }
                    let s: String = self.chars[start..self.i].iter().collect();
                    out.push(Node::Atom(AtomKind::Ident, s));
                }
                '(' | '[' => {
                    self.i += 1;
                    // Open plain brackets count towards the nesting depth, since they become
                    // nested boxes once matched.
                    self.depth += 1;
                    if self.depth > MAX_DEPTH {
                        return Err(self.err("nesting too deep"));
                    }
                    opens.push((out.len(), c));
                    out.push(classify(c));
                }
                ')' | ']' => {
                    self.i += 1;
                    let want = matching_open(c);
                    if opens.last().is_some_and(|&(_, o)| o == want) {
                        let (at, open) = opens.pop().unwrap_or((0, want));
                        let body: Vec<Node> = out.drain(at + 1..).collect();
                        out.truncate(at);
                        // Brackets opened inside the body no longer exist at this level.
                        let before = opens.len();
                        opens.retain(|&(pos, _)| pos < at);
                        self.depth -= before - opens.len() + 1;
                        out.push(Node::Delim {
                            open,
                            close: c,
                            body,
                        });
                    } else {
                        out.push(classify(c));
                    }
                }
                _ => {
                    self.i += 1;
                    out.push(classify(c));
                }
            }
        }
        self.depth -= 1 + opens.len();
        Ok(out)
    }

    fn at_command(&self, name: &str) -> bool {
        let n: Vec<char> = name.chars().collect();
        let s = self.i + 1;
        self.chars.get(s..s + n.len()) == Some(&n[..])
            && !self
                .chars
                .get(s + n.len())
                .is_some_and(|c| c.is_ascii_alphabetic())
    }

    fn attach(&self, out: &mut Vec<Node>, sup: bool, arg: Vec<Node>) -> Result<(), ParseError> {
        let last = out.pop().unwrap_or(Node::Group(Vec::new()));
        let node = match last {
            Node::Scripts {
                base,
                sub: s,
                sup: p,
            } => {
                if (sup && p.is_some()) || (!sup && s.is_some()) {
                    return Err(self.err("double script"));
                }
                if sup {
                    Node::Scripts {
                        base,
                        sub: s,
                        sup: Some(arg),
                    }
                } else {
                    Node::Scripts {
                        base,
                        sub: Some(arg),
                        sup: p,
                    }
                }
            }
            Node::Align | Node::NewLine => return Err(self.err("script without base")),
            other => Node::Scripts {
                base: Box::new(other),
                sub: if sup { None } else { Some(arg.clone()) },
                sup: if sup { Some(arg) } else { None },
            },
        };
        out.push(node);
        Ok(())
    }

    fn script_arg(&mut self) -> Result<Vec<Node>, ParseError> {
        self.skip_ws();
        match self.peek() {
            None => Err(self.err("missing script")),
            Some('{') => {
                self.i += 1;
                self.seq(End::Brace)
            }
            Some('\\') => {
                let nodes = self.command()?;
                if nodes
                    .iter()
                    .any(|n| matches!(n, Node::NewLine | Node::Align))
                {
                    return Err(self.err("bad script"));
                }
                Ok(nodes)
            }
            Some('}' | '^' | '_' | '&') => Err(self.err("bad script")),
            Some(c) => {
                self.i += 1;
                let node = if c.is_ascii_digit() {
                    Node::Atom(AtomKind::Num, c.to_string())
                } else if c.is_ascii_alphabetic() {
                    Node::Atom(AtomKind::Ident, c.to_string())
                } else {
                    classify(c)
                };
                Ok(vec![node])
            }
        }
    }

    fn arg(&mut self) -> Result<Vec<Node>, ParseError> {
        self.skip_ws();
        if self.peek() != Some('{') {
            return Err(self.err("expected {"));
        }
        self.i += 1;
        self.seq(End::Brace)
    }

    fn text_arg(&mut self) -> Result<String, ParseError> {
        self.skip_ws();
        if self.peek() != Some('{') {
            return Err(self.err("expected {"));
        }
        self.i += 1;
        let mut s = String::new();
        let mut level = 0usize;
        loop {
            let Some(c) = self.peek() else {
                return Err(self.err("missing }"));
            };
            self.i += 1;
            match c {
                '\\' => match self.peek() {
                    Some(e @ ('{' | '}' | '\\' | '_' | '%' | '&' | '^' | '$' | '#')) => {
                        self.i += 1;
                        s.push(e);
                    }
                    _ => s.push('\\'),
                },
                '{' => {
                    level += 1;
                    s.push(c);
                }
                '}' => {
                    if level == 0 {
                        break;
                    }
                    level -= 1;
                    s.push(c);
                }
                _ => s.push(c),
            }
        }
        Ok(s)
    }

    fn delim_char(&mut self) -> Result<char, ParseError> {
        self.skip_ws();
        let Some(c) = self.peek() else {
            return Err(self.err("missing delimiter"));
        };
        self.i += 1;
        match c {
            '(' | ')' | '[' | ']' | '|' => Ok(c),
            '.' => Ok(' '),
            '\\' => match self.peek() {
                Some(b @ ('{' | '}')) => {
                    self.i += 1;
                    Ok(b)
                }
                _ => Err(self.err("bad delimiter")),
            },
            _ => Err(self.err("bad delimiter")),
        }
    }

    fn command(&mut self) -> Result<Vec<Node>, ParseError> {
        // At a backslash.
        self.i += 1;
        let Some(first) = self.peek() else {
            return Err(self.err("dangling \\"));
        };
        if !first.is_ascii_alphabetic() {
            self.i += 1;
            let node = match first {
                '\\' => Node::NewLine,
                ',' => Node::Space(0.17),
                ':' => Node::Space(0.22),
                ';' => Node::Space(0.28),
                ' ' => Node::Space(0.25),
                '!' => Node::Space(-0.17),
                '_' | '%' | '&' | '{' | '}' | '#' | '$' => {
                    Node::Atom(AtomKind::Ord, first.to_string())
                }
                _ => return Err(self.err("unknown escape")),
            };
            return Ok(vec![node]);
        }
        let start = self.i;
        while self.peek().is_some_and(|c| c.is_ascii_alphabetic()) {
            self.i += 1;
        }
        let name: String = self.chars[start..self.i].iter().collect();
        if let Some(g) = greek(&name) {
            return Ok(vec![Node::Atom(AtomKind::Ident, g.to_string())]);
        }
        let atom = |k: AtomKind, s: &str| Ok(vec![Node::Atom(k, s.to_string())]);
        match name.as_str() {
            "frac" | "tfrac" | "dfrac" => {
                let num = self.arg()?;
                let den = self.arg()?;
                Ok(vec![Node::Frac(num, den)])
            }
            "sqrt" => {
                self.skip_ws();
                if self.peek() == Some('[') {
                    return Err(self.err("root index not supported"));
                }
                Ok(vec![Node::Sqrt(self.arg()?)])
            }
            "text" | "mathrm" | "textrm" | "mbox" | "operatorname" => {
                let s = self.text_arg()?;
                let kind = if name == "operatorname" {
                    AtomKind::OpName
                } else {
                    AtomKind::Text
                };
                Ok(vec![Node::Atom(kind, s)])
            }
            "left" => {
                let open = self.delim_char()?;
                let body = self.seq(End::Right)?;
                // At `\right`.
                self.i += 1 + "right".len();
                let close = self.delim_char()?;
                Ok(vec![Node::Delim { open, close, body }])
            }
            "right" => Err(self.err("\\right without \\left")),
            "cdot" => atom(AtomKind::Bin, "·"),
            "times" => atom(AtomKind::Bin, "×"),
            "pm" => atom(AtomKind::Bin, "±"),
            "mp" => atom(AtomKind::Bin, "∓"),
            "div" => atom(AtomKind::Bin, "÷"),
            "le" | "leq" => atom(AtomKind::Rel, "≤"),
            "ge" | "geq" => atom(AtomKind::Rel, "≥"),
            "approx" => atom(AtomKind::Rel, "≈"),
            "ne" | "neq" => atom(AtomKind::Rel, "≠"),
            "Rightarrow" | "implies" => atom(AtomKind::Rel, "⇒"),
            "to" | "rightarrow" => atom(AtomKind::Rel, "→"),
            "propto" => atom(AtomKind::Rel, "∝"),
            "sum" => atom(AtomKind::Large, "∑"),
            "infty" => atom(AtomKind::Ord, "∞"),
            "deg" | "circ" => atom(AtomKind::Ord, "°"),
            "partial" => atom(AtomKind::Ord, "∂"),
            "ldots" | "dots" => atom(AtomKind::Ord, "…"),
            "quad" => Ok(vec![Node::Space(1.0)]),
            "qquad" => Ok(vec![Node::Space(2.0)]),
            "sin" | "cos" | "tan" | "log" | "ln" | "exp" | "min" | "max" => {
                atom(AtomKind::OpName, &name)
            }
            _ => Err(self.err("unknown command")),
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Plain text
// ---------------------------------------------------------------------------------------------

fn superscript_digit(c: char) -> Option<char> {
    Some(match c {
        '0' => '⁰',
        '1' => '¹',
        '2' => '²',
        '3' => '³',
        '4' => '⁴',
        '5' => '⁵',
        '6' => '⁶',
        '7' => '⁷',
        '8' => '⁸',
        '9' => '⁹',
        _ => return None,
    })
}

fn subscript_digit(c: char) -> Option<char> {
    Some(match c {
        '0' => '₀',
        '1' => '₁',
        '2' => '₂',
        '3' => '₃',
        '4' => '₄',
        '5' => '₅',
        '6' => '₆',
        '7' => '₇',
        '8' => '₈',
        '9' => '₉',
        _ => return None,
    })
}

/// True when the nodes need parentheses when written inline after/before `/` or `^`.
fn is_compound(nodes: &[Node]) -> bool {
    let visible: Vec<&Node> = nodes
        .iter()
        .filter(|n| !matches!(n, Node::Space(_)))
        .collect();
    match visible.as_slice() {
        [] => false,
        [Node::Group(g)] => is_compound(g),
        [Node::Atom(..) | Node::Delim { .. } | Node::Sqrt(_) | Node::Scripts { .. }] => false,
        _ => true,
    }
}

fn plain_wrapped(nodes: &[Node], out: &mut String) {
    if is_compound(nodes) {
        out.push('(');
        plain_into(nodes, out);
        out.push(')');
    } else {
        plain_into(nodes, out);
    }
}

fn plain_into(nodes: &[Node], out: &mut String) {
    let mut prev: Option<&Node> = None;
    for n in nodes {
        match n {
            Node::Atom(kind, s) => match kind {
                AtomKind::Bin => {
                    let unary = matches!(
                        prev,
                        None | Some(
                            Node::Atom(
                                AtomKind::Bin | AtomKind::Rel | AtomKind::Open | AtomKind::Punct,
                                _
                            ) | Node::Align
                                | Node::NewLine
                        )
                    );
                    if unary {
                        out.push_str(s);
                    } else {
                        out.push(' ');
                        out.push_str(s);
                        out.push(' ');
                    }
                }
                AtomKind::Rel => {
                    out.push(' ');
                    out.push_str(s);
                    out.push(' ');
                }
                AtomKind::Punct => {
                    out.push_str(s);
                    out.push(' ');
                }
                AtomKind::OpName | AtomKind::Large => {
                    out.push_str(s);
                    out.push(' ');
                }
                _ => out.push_str(s),
            },
            Node::Space(w) => {
                if *w > 0.0 {
                    out.push(' ');
                }
            }
            Node::Group(g) => plain_into(g, out),
            Node::Frac(a, b) => {
                plain_wrapped(a, out);
                out.push_str(" / ");
                plain_wrapped(b, out);
            }
            Node::Sqrt(a) => {
                out.push_str("√(");
                plain_into(a, out);
                out.push(')');
            }
            Node::Scripts { base, sub, sup } => {
                plain_into(std::slice::from_ref(base.as_ref()), out);
                if let Some(s) = sub {
                    let txt = to_plain(s);
                    let digits: Option<String> = txt.chars().map(subscript_digit).collect();
                    match digits {
                        Some(d) if !d.is_empty() => out.push_str(&d),
                        _ => {
                            out.push('_');
                            out.push_str(&txt);
                        }
                    }
                }
                if let Some(s) = sup {
                    let txt = to_plain(s);
                    let digits: Option<String> = txt.chars().map(superscript_digit).collect();
                    match digits {
                        Some(d) if !d.is_empty() => out.push_str(&d),
                        _ => {
                            out.push('^');
                            plain_wrapped(s, out);
                        }
                    }
                }
            }
            Node::Delim { open, close, body } => {
                if *open != ' ' {
                    out.push(*open);
                }
                plain_into(body, out);
                if *close != ' ' {
                    out.push(*close);
                }
            }
            Node::Align => {}
            Node::NewLine => out.push_str(" | "),
        }
        prev = Some(n);
    }
}

/// Single-line Unicode rendering of parsed nodes (`a / b`, `√(x)`, `x²`).
pub fn to_plain(nodes: &[Node]) -> String {
    let mut raw = String::new();
    plain_into(nodes, &mut raw);
    let mut out = String::with_capacity(raw.len());
    let mut last_space = true;
    for c in raw.chars() {
        if c == ' ' {
            if !last_space {
                out.push(' ');
            }
            last_space = true;
        } else {
            // No space between an opening bracket and its content, or before a closing one.
            if matches!(c, ')' | ']') && out.ends_with(' ') {
                out.pop();
            }
            out.push(c);
            last_space = matches!(c, '(' | '[');
        }
    }
    out.trim().to_string()
}

/// Plain text of a markup string; the markup itself is returned when it does not parse.
pub fn plain_of(src: &str) -> String {
    match parse(src) {
        Ok(nodes) => to_plain(&nodes),
        Err(_) => src.to_string(),
    }
}

/// Escapes text for use inside `\text{...}`.
pub fn escape_text(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        if matches!(c, '{' | '}' | '\\') {
            out.push('\\');
        }
        out.push(c);
    }
    out
}

// ---------------------------------------------------------------------------------------------
// Rows for aligned display
// ---------------------------------------------------------------------------------------------

/// Whether a row shows the symbolic formula or the numeric substitution.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RowKind {
    Formula,
    Substitution,
}

/// One displayed line: `left` is right-aligned against the relation column, `right` starts
/// with the relation (`= ...`).
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    pub left: Vec<Node>,
    pub right: Vec<Node>,
    pub kind: RowKind,
}

/// Splits at top-level line breaks.
pub fn split_lines(nodes: &[Node]) -> Vec<Vec<Node>> {
    let mut lines = vec![Vec::new()];
    for n in nodes {
        match n {
            Node::NewLine => lines.push(Vec::new()),
            Node::Align => {}
            other => {
                if let Some(l) = lines.last_mut() {
                    l.push(other.clone());
                }
            }
        }
    }
    lines.retain(|l| !l.is_empty());
    lines
}

fn is_split_rel(n: &Node) -> bool {
    matches!(n, Node::Atom(AtomKind::Rel, s) if s == "=" || s == "≈")
}

/// Splits a line at top-level `=` / `≈`: the first part is the left-hand side, every later part
/// starts with its relation.
pub fn split_relations(nodes: &[Node]) -> Vec<Vec<Node>> {
    let mut parts = vec![Vec::new()];
    for n in nodes {
        if is_split_rel(n) {
            parts.push(Vec::new());
        }
        if let Some(last) = parts.last_mut() {
            last.push(n.clone());
        }
    }
    parts
}

fn formula_row(line: &[Node]) -> Row {
    let parts = split_relations(line);
    if parts.len() == 1 {
        return Row {
            left: Vec::new(),
            right: line.to_vec(),
            kind: RowKind::Formula,
        };
    }
    Row {
        left: parts[0].clone(),
        right: parts[1..].concat(),
        kind: RowKind::Formula,
    }
}

fn substitution_rows(line: &[Node], lhs: Option<&[Node]>, rows: &mut Vec<Row>) {
    let parts = split_relations(line);
    let row = |left: Vec<Node>, right: Vec<Node>| Row {
        left,
        right,
        kind: RowKind::Substitution,
    };
    if parts.len() == 1 {
        rows.push(row(Vec::new(), line.to_vec()));
        return;
    }
    let same_lhs = lhs.is_some_and(|l| to_plain(l) == to_plain(&parts[0]));
    for (i, part) in parts.into_iter().enumerate() {
        match i {
            0 if same_lhs => {}
            0 => rows.push(row(part, Vec::new())),
            1 if !same_lhs => {
                if let Some(r) = rows.last_mut() {
                    r.right = part;
                }
            }
            _ => rows.push(row(Vec::new(), part)),
        }
    }
}

/// Rows of a formula alone: one row per line, aligned at the first `=`.
pub fn equation_rows(formula: &str) -> Result<Vec<Row>, ParseError> {
    let nodes = parse(formula)?;
    Ok(split_lines(&nodes).iter().map(|l| formula_row(l)).collect())
}

/// Textbook derivation: each formula line followed by its substitution as `= ... = result`
/// rows aligned under the formula's `=`.
pub fn derivation(formula: &str, substitution: &str) -> Result<Vec<Row>, ParseError> {
    let f_lines = split_lines(&parse(formula)?);
    let s_lines = split_lines(&parse(substitution)?);
    let mut rows = Vec::new();
    if f_lines.len() == s_lines.len() {
        for (fl, sl) in f_lines.iter().zip(&s_lines) {
            let fr = formula_row(fl);
            let lhs = fr.left.clone();
            rows.push(fr);
            substitution_rows(sl, (!lhs.is_empty()).then_some(&lhs[..]), &mut rows);
        }
    } else {
        let lhss: Vec<Vec<Node>> = f_lines.iter().map(|l| formula_row(l).left).collect();
        rows.extend(f_lines.iter().map(|l| formula_row(l)));
        for sl in &s_lines {
            let parts = split_relations(sl);
            let lhs = lhss
                .iter()
                .find(|l| !l.is_empty() && to_plain(l) == to_plain(&parts[0]));
            substitution_rows(sl, lhs.map(|l| &l[..]), &mut rows);
        }
    }
    Ok(rows)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn atom(k: AtomKind, s: &str) -> Node {
        Node::Atom(k, s.to_string())
    }

    #[test]
    fn parses_simple_fraction() {
        let n = parse(r"Re = \frac{\rho V c}{\mu}").unwrap();
        assert_eq!(n.len(), 3);
        assert_eq!(n[0], atom(AtomKind::Ident, "Re"));
        assert_eq!(n[1], atom(AtomKind::Rel, "="));
        match &n[2] {
            Node::Frac(a, b) => {
                assert_eq!(a.len(), 3);
                assert_eq!(b, &vec![atom(AtomKind::Ident, "μ")]);
            }
            other => panic!("{other:?}"),
        }
        assert_eq!(to_plain(&n), "Re = (ρVc) / μ");
    }

    #[test]
    fn fraction_inside_sqrt_and_nesting() {
        let n = parse(r"V = \sqrt{\frac{2 W}{\rho \sqrt{\frac{C_{D0}}{k}}}}").unwrap();
        let Node::Sqrt(inner) = &n[2] else {
            panic!("{n:?}")
        };
        let Node::Frac(_, den) = &inner[0] else {
            panic!("{inner:?}")
        };
        assert!(matches!(den[1], Node::Sqrt(_)));
        assert_eq!(to_plain(&n), "V = √((2W) / (ρ√(C_D0 / k)))");
    }

    #[test]
    fn sub_and_sup_together_in_either_order() {
        for src in [r"d_{out}^{2}", r"d^{2}_{out}", "d_{out}^2"] {
            let n = parse(src).unwrap();
            let Node::Scripts { base, sub, sup } = &n[0] else {
                panic!("{n:?}")
            };
            assert_eq!(**base, atom(AtomKind::Ident, "d"));
            assert_eq!(sub.as_deref(), Some(&[atom(AtomKind::Ident, "out")][..]));
            assert_eq!(sup.as_deref(), Some(&[atom(AtomKind::Num, "2")][..]));
            assert_eq!(to_plain(&n), "d_out²");
        }
        assert_eq!(plain_of("T_0"), "T₀");
        assert_eq!(plain_of(r"S_\mu"), "S_μ");
    }

    #[test]
    fn brackets_pair_and_take_scripts() {
        let n = parse(r"(1 - \frac{L h}{T_0})^{5.256}").unwrap();
        assert_eq!(n.len(), 1);
        let Node::Scripts { base, sup, .. } = &n[0] else {
            panic!("{n:?}")
        };
        assert!(matches!(
            **base,
            Node::Delim {
                open: '(',
                close: ')',
                ..
            }
        ));
        assert!(sup.is_some());
        // Unmatched brackets stay ordinary symbols.
        let n = parse("a ) b ( c").unwrap();
        assert!(n.iter().all(|x| matches!(x, Node::Atom(..))));
        let n = parse(r"\left[ x \right)").unwrap();
        assert!(matches!(
            n[0],
            Node::Delim {
                open: '[',
                close: ')',
                ..
            }
        ));
        // Mismatched kinds do not pair.
        let n = parse("( x ]").unwrap();
        assert_eq!(n.len(), 3);
    }

    #[test]
    fn text_keeps_spaces_and_escapes() {
        let n = parse(r"x = 3\,\text{kg/m³ {a} \} ok}").unwrap();
        assert_eq!(n[4], atom(AtomKind::Text, "kg/m³ {a} } ok"));
        assert_eq!(
            plain_of(&format!(r"\text{{{}}}", escape_text("a{b}\\c"))),
            "a{b}\\c"
        );
        assert_eq!(
            plain_of(r"t = 2.5\,\text{h}\;\text{(150 min)}"),
            "t = 2.5 h (150 min)"
        );
    }

    #[test]
    fn unary_minus_and_percent() {
        assert_eq!(plain_of("MS = -0.25"), "MS = −0.25");
        assert_eq!(plain_of("SM = %12.5"), "SM = %12.5");
        assert_eq!(plain_of(r"a - b \cdot c"), "a − b · c");
    }

    #[test]
    fn malformed_input_is_an_error_not_a_panic() {
        for bad in [
            r"\frac{a}",
            r"\frac{a}{b",
            "{",
            "}",
            "x^",
            "x^{2}^{3}",
            "x_1_2",
            r"\unknowncmd",
            r"\left( x",
            r"\right)",
            r"\sqrt[3]{x}",
            "\\",
            r"\text{abc",
            r"\left< x \right>",
            "&^2",
        ] {
            assert!(parse(bad).is_err(), "should fail: {bad}");
            // Plain fallback returns the source unchanged.
            assert_eq!(plain_of(bad), bad);
        }
        let deep = "{".repeat(500) + &"}".repeat(500);
        assert!(parse(&deep).is_err());
        let deep = "(".repeat(5000) + "x" + &")".repeat(5000);
        assert!(parse(&deep).is_err());
        let deep = "(".repeat(5000);
        assert!(parse(&deep).is_err());
        let ok = "(".repeat(20) + "x" + &")".repeat(20);
        assert!(parse(&ok).is_ok());
        for s in ["", "   ", "x", "∑", "√", "(((", ")))"] {
            assert!(parse(s).is_ok(), "{s}");
        }
    }

    #[test]
    fn lines_and_relations_split_at_top_level_only() {
        let n = parse(r"a = (b = c) = d \\ e \approx f").unwrap();
        let lines = split_lines(&n);
        assert_eq!(lines.len(), 2);
        assert_eq!(split_relations(&lines[0]).len(), 3);
        assert_eq!(split_relations(&lines[1]).len(), 2);
    }

    #[test]
    fn derivation_aligns_substitution_under_formula() {
        let rows = derivation(
            r"Re = \frac{\rho V c}{\mu}",
            r"Re = \frac{1.2 \cdot 20}{1.8} = 13.3",
        )
        .unwrap();
        assert_eq!(rows.len(), 3);
        assert_eq!(to_plain(&rows[0].left), "Re");
        assert!(rows[1].left.is_empty() && rows[2].left.is_empty());
        assert_eq!(to_plain(&rows[2].right), "= 13.3");
        assert_eq!(rows[1].kind, RowKind::Substitution);
        // Different left-hand side keeps its own label; mismatched line counts still render.
        let rows = derivation(r"x_{b} = a \\ y = b", r"x_{rec} = 3 \\ y = 1 \\ z").unwrap();
        assert!(rows.iter().any(|r| to_plain(&r.left) == "x_rec"));
        assert_eq!(rows.len(), 2 + 1 + 1 + 1);
    }
}
