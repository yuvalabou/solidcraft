//! Parasolid XT text transmit file reader (`.x_t` / `.p_t`).
//!
//! Ingested from `CAD_converter` (`xt2step::xt`) and hardened for untrusted input:
//! byte-size, node-count, field-count, string-length, and variable-length caps,
//! checked integer conversions, and no panics.
//! Reference: Parasolid XT Format Reference (public specification).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::OnceLock;

/// Largest XT file read (512 MiB, matching `iges_in::MAX_IGES_BYTES`).
pub const MAX_XT_BYTES: usize = 512 << 20;
/// Most nodes parsed from a single XT transmit stream.
const MAX_XT_NODES: usize = 2_000_000;
/// Maximum declared variable-length element count on a single XT node.
const MAX_XT_VAR_LEN: usize = 2_000_000;
/// Maximum declared field count in an embedded schema record.
const MAX_XT_FIELDS: usize = 1_024;
/// Maximum short-string byte length in header/schema records.
const MAX_XT_SHORT_STRING: usize = 16_384;
/// Maximum edit operations in an embedded schema edit script.
const MAX_XT_EDIT_OPS: usize = 4_096;
/// Maximum distinct embedded schema types tracked in a single file.
const MAX_XT_SCHEMA_TYPES: usize = 4_096;
/// Maximum total accumulated field slots (reals + ptrs + chars + text) across all nodes.
const MAX_XT_TOTAL_VALUES: usize = 32_000_000;

/// Field types, per XT Format Reference 2.1.4.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ft {
    /// Unsigned byte 0..255
    U,
    /// Char, NOT followed by a space
    C,
    /// Logical, written T/F, NOT followed by a space
    L,
    /// Short
    N,
    /// Unicode char (short)
    W,
    /// Int
    D,
    /// Pointer index
    P,
    /// Double
    F,
    /// Interval = 2 doubles
    I,
    /// Vector = 3 doubles
    V,
    /// Box = 6 doubles
    B,
    /// Hvec = only the 3-double pvec is transmitted
    H,
    /// Run of logicals of schema-dependent length; consumed while the next
    /// character is T or F (the following field is always numeric).
    R,
}

impl Ft {
    pub fn from_byte(b: u8) -> Option<Self> {
        match b {
            b'u' => Some(Ft::U),
            b'c' => Some(Ft::C),
            b'l' => Some(Ft::L),
            b'n' => Some(Ft::N),
            b'w' => Some(Ft::W),
            b'd' => Some(Ft::D),
            b'p' => Some(Ft::P),
            b'f' => Some(Ft::F),
            b'i' => Some(Ft::I),
            b'v' => Some(Ft::V),
            b'b' => Some(Ft::B),
            b'h' => Some(Ft::H),
            b'r' => Some(Ft::R),
            _ => None,
        }
    }
}

#[derive(Clone, Debug)]
pub struct NodeDef {
    pub fields: Vec<Ft>,
    pub variable: bool,
    pub var_elem: Ft,
}

/// A parsed XT node.
#[derive(Clone, Debug, Default)]
pub struct Node {
    pub type_id: i32,
    pub index: i32,
    /// Every numeric field, flattened, in order.
    pub reals: Vec<f64>,
    /// Every pointer field, in order.
    pub ptrs: Vec<i32>,
    /// Every char/logical field, in order.
    pub chars: Vec<u8>,
    /// For `CHAR_VALUES` / `ATT_DEF_ID` payloads.
    pub text: Vec<u8>,
}

#[derive(Clone, Debug, Default)]
pub struct Header {
    #[cfg(test)]
    pub kv: BTreeMap<String, String>,
    pub schema: String,
    pub modeller: String,
    pub binary: bool,
    #[cfg(test)]
    pub partition: bool,
    /// Byte offset just past the `**END_OF_HEADER` line.
    pub body_offset: usize,
}

#[derive(Clone, Debug, Default)]
pub struct Model {
    pub header: Header,
    pub nodes: Vec<Node>,
    pub by_index: BTreeMap<i32, usize>,
    pub type_count: BTreeMap<i32, usize>,
    pub schema_mismatch: BTreeMap<i32, String>,
    pub reached_terminator: bool,
    pub error: Option<String>,
}

/// Lexer over the de-newlined XT text body (XT Format Reference 3.2).
pub struct TextLexer {
    buf: Vec<u8>,
    p: usize,
}

impl TextLexer {
    pub const NULL_INT: i64 = -32764;
    pub const NULL_DOUBLE: f64 = -3.14158e13;

    pub fn new(buf: Vec<u8>) -> Self {
        Self { buf, p: 0 }
    }

    pub fn peek(&self) -> u8 {
        self.buf.get(self.p).copied().unwrap_or(0)
    }

    #[cfg(test)]
    pub fn eof(&self) -> bool {
        self.p >= self.buf.len()
    }

    fn fail<T>(&self, msg: impl AsRef<str>) -> Result<T, String> {
        let a = self.p.saturating_sub(40);
        let b = self.p.saturating_add(40).min(self.buf.len());
        let left = self.buf.get(a..self.p).map(String::from_utf8_lossy).unwrap_or_default();
        let right = self.buf.get(self.p..b).map(String::from_utf8_lossy).unwrap_or_default();
        Err(format!("XT parse error at byte {}: {} (...{} <<HERE>> {}...)", self.p, msg.as_ref(), left, right))
    }

    /// Reads a `'c'` field (no trailing space).
    pub fn read_char(&mut self) -> Result<u8, String> {
        let Some(&b) = self.buf.get(self.p) else {
            return self.fail("unexpected end of XT stream");
        };
        self.p += 1;
        Ok(b)
    }

    /// Reads an `'l'` field (`T` or `F`, no trailing space).
    pub fn read_logical(&mut self) -> Result<bool, String> {
        let c = self.read_char()?;
        match c {
            b'T' => Ok(true),
            b'F' => Ok(false),
            _ => self.fail(format!("expected T/F, got '{}'", c as char)),
        }
    }

    fn skip_spaces(&mut self) {
        while matches!(self.buf.get(self.p), Some(b' ' | b'\t')) {
            self.p += 1;
        }
    }

    /// Reads a space-terminated numeric token; returns `Ok(None)` if it was `?` (null).
    fn read_num_tok(&mut self) -> Result<Option<&[u8]>, String> {
        self.skip_spaces();
        let Some(&first) = self.buf.get(self.p) else {
            return self.fail("unexpected end of XT stream");
        };
        if first == b'?' {
            self.p += 1;
            if matches!(self.buf.get(self.p), Some(b' ' | b'\t')) {
                self.p += 1;
            }
            return Ok(None);
        }
        let start = self.p;
        while let Some(&b) = self.buf.get(self.p) {
            if b == b' ' || b == b'\t' {
                break;
            }
            self.p += 1;
        }
        let end = self.p;
        if matches!(self.buf.get(self.p), Some(b' ' | b'\t')) {
            self.p += 1;
        }
        if start == end {
            return self.fail("empty numeric token");
        }
        let Some(slice) = self.buf.get(start..end) else {
            return self.fail("numeric token out of bounds");
        };
        Ok(Some(slice))
    }

    pub fn read_int(&mut self) -> Result<i64, String> {
        let pos = self.p;
        let Some(tok) = self.read_num_tok()? else {
            return Ok(Self::NULL_INT);
        };
        let Ok(s) = std::str::from_utf8(tok) else {
            self.p = pos;
            return self.fail("non-UTF-8 integer token");
        };
        match s.parse::<i64>() {
            Ok(v) => Ok(v),
            Err(_) => {
                let msg = format!("bad integer '{s}'");
                self.p = pos;
                self.fail(msg)
            }
        }
    }

    pub fn read_double(&mut self) -> Result<f64, String> {
        let pos = self.p;
        let Some(tok) = self.read_num_tok()? else {
            return Ok(Self::NULL_DOUBLE);
        };
        let Ok(s) = std::str::from_utf8(tok) else {
            self.p = pos;
            return self.fail("non-UTF-8 double token");
        };
        // Parasolid writes mantissas with the point removed and exponent
        // compensated (e.g. 1224646799147348e-31); Rust's f64 parser accepts it.
        match s.parse::<f64>() {
            Ok(v) => Ok(v),
            Err(_) => {
                let msg = format!("bad double '{s}'");
                self.p = pos;
                self.fail(msg)
            }
        }
    }

    /// Reads a short string: length as a number, then exactly that many bytes.
    pub fn read_short_string(&mut self) -> Result<String, String> {
        let n = self.read_int()?;
        if n < 0 {
            return self.fail("negative short string length");
        }
        let n = usize::try_from(n).map_err(|_| "short string length overflow".to_string())?;
        if n > MAX_XT_SHORT_STRING {
            return self.fail(format!("short string length {n} exceeds limit {MAX_XT_SHORT_STRING}"));
        }
        let end = self.p.checked_add(n).filter(|&e| e <= self.buf.len()).ok_or_else(|| "short string runs past end of stream".to_string())?;
        let slice = self.buf.get(self.p..end).ok_or_else(|| "short string out of bounds".to_string())?;
        let s = String::from_utf8_lossy(slice).into_owned();
        self.p = end;
        Ok(s)
    }
}

macro_rules! curve_head {
    () => {
        "dpppppc"
    };
}
macro_rules! surf_head {
    () => {
        "dpppppc"
    };
}

fn parse_fields(spec: &str) -> Vec<Ft> {
    spec.bytes().filter_map(Ft::from_byte).collect()
}

fn make_schema() -> BTreeMap<i32, NodeDef> {
    let mut m = BTreeMap::new();
    let mut add = |type_id: i32, _name: &'static str, fields: &str, variable: bool, var_elem: Ft| {
        m.insert(
            type_id,
            NodeDef {
                fields: parse_fields(fields),
                variable,
                var_elem,
            },
        );
    };

    // ---- topology ----
    add(10, "ASSEMBLY", concat!("dpu", "pppppppp", "ff", "pppppppp"), false, Ft::F);
    add(11, "INSTANCE", "dppppppppp", false, Ft::F);
    add(12, "BODY", concat!("dpu", "ppppppp", "ff", "pppppppppppppppppppppppp"), false, Ft::F);
    add(100, "TRANSFORM", "dpppvvvvfuvp", false, Ft::F);
    add(13, "SHELL", "dpppppppp", false, Ft::F);
    add(14, "FACE", "dpfpppppcppppp", false, Ft::F);
    add(15, "LOOP", "dpppp", false, Ft::F);
    add(16, "EDGE", "dpfppppppp", false, Ft::F);
    add(17, "FIN", "pppppppppc", false, Ft::F);
    add(18, "VERTEX", "dpppppfp", false, Ft::F);
    add(19, "REGION", "dppppppcp", false, Ft::F);
    add(20, "WORLD", "dpppppppp", false, Ft::F);

    // ---- curves (XT Format Reference 5.2.1) ----
    add(29, "POINT", "dppppv", false, Ft::F);
    add(30, "LINE", concat!(curve_head!(), "vv"), false, Ft::F);
    add(31, "CIRCLE", concat!(curve_head!(), "vvvf"), false, Ft::F);
    add(32, "ELLIPSE", concat!(curve_head!(), "vvvff"), false, Ft::F);
    add(33, "B_CURVE", concat!(curve_head!(), "pp"), false, Ft::F);
    add(34, "SP_CURVE", concat!(curve_head!(), "pppf"), false, Ft::F);
    add(35, "TRIMMED_CURVE", concat!(curve_head!(), "pvvff"), false, Ft::F);
    add(133, "TRIMMED_CURVE", concat!(curve_head!(), "pvvff"), false, Ft::F);
    add(134, "B_CURVE", concat!(curve_head!(), "pp"), false, Ft::F);
    add(137, "SP_CURVE", concat!(curve_head!(), "pppf"), false, Ft::F);
    add(136, "NURBS_CURVE", concat!("ndndu", "lll", "u", "ppp"), false, Ft::F);
    add(135, "CURVE_DATA", "up", false, Ft::F);
    add(184, "HELIX_CU_FORM", concat!("vvvc", "i", "ff"), false, Ft::F);
    add(141, "GEOMETRIC_OWNER", "pppp", false, Ft::F);
    add(37, "INTERSECTION", concat!(curve_head!(), "pppppp"), false, Ft::F);
    add(38, "INTERSECTION", concat!(curve_head!(), "pppppp"), false, Ft::F);

    // ---- surfaces (XT Format Reference 5.2.2) ----
    add(50, "PLANE", concat!(surf_head!(), "vvv"), false, Ft::F);
    add(51, "CYLINDER", concat!(surf_head!(), "vvfv"), false, Ft::F);
    add(52, "CONE", concat!(surf_head!(), "vvfffv"), false, Ft::F);
    add(53, "SPHERE", concat!(surf_head!(), "vfvv"), false, Ft::F);
    add(54, "TORUS", concat!(surf_head!(), "vvffv"), false, Ft::F);
    add(56, "BLENDED_EDGE", concat!(surf_head!(), "cpppffffpppp"), false, Ft::F);
    add(59, "BLEND_BOUND", concat!(surf_head!(), "np"), false, Ft::F);
    add(60, "OFFSET_SURF", concat!(surf_head!(), "clpff"), false, Ft::F);
    add(67, "SWEPT_SURF", concat!(surf_head!(), "pvf"), false, Ft::F);
    add(68, "SPUN_SURF", concat!(surf_head!(), "pvvvvffvf"), false, Ft::F);
    add(61, "B_SURFACE", concat!(surf_head!(), "pp"), false, Ft::F);
    add(124, "B_SURFACE", concat!(surf_head!(), "pp"), false, Ft::F);
    add(45, "BSPLINE_VERTICES", "", true, Ft::F);
    add(127, "KNOT_MULT", "", true, Ft::N);
    add(128, "KNOT_SET", "", true, Ft::F);
    add(163, "HELIX_SU_FORM", concat!("vvc", "i", "fff"), false, Ft::F);
    add(125, "SURFACE_DATA", concat!("iiii", "u", "cccccccc", "cccc", "pppp"), false, Ft::F);
    add(126, "NURBS_SURF", concat!("ll", "nn", "dd", "uu", "dd", "lll", "u", "n", "ppppp"), false, Ft::F);
    add(40, "CHART", "ffdffff", true, Ft::H);
    add(41, "LIMIT", "cc", true, Ft::H);

    // ---- associated data (5.4.x) ----
    add(70, "LIST", "dulddddddpd", false, Ft::F);
    add(74, "POINTER_LIS_BLOCK", "pdp", true, Ft::P);
    add(79, "ATT_DEF_ID", "", true, Ft::C);
    add(80, "ATTRIB_DEF", "ppddddddddddr", true, Ft::P);
    add(81, "ATTRIBUTE", "dpppppp", true, Ft::P);
    add(82, "INT_VALUES", "", true, Ft::D);
    add(83, "REAL_VALUES", "", true, Ft::F);
    add(84, "CHAR_VALUES", "", true, Ft::C);
    add(87, "VECTOR_VALUES", "", true, Ft::V);
    add(98, "UNICODE_VALUES", "", true, Ft::W);
    add(90, "FEATURE", "dpppppp", false, Ft::F);
    add(91, "MEMBER_OF_FEATURE", "ppppppp", false, Ft::F);

    m
}

pub fn base_schema() -> &'static BTreeMap<i32, NodeDef> {
    static SCHEMA: OnceLock<BTreeMap<i32, NodeDef>> = OnceLock::new();
    SCHEMA.get_or_init(make_schema)
}

fn find_bytes(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.is_empty() {
        return Some(0);
    }
    haystack.windows(needle.len()).position(|w| w == needle)
}

pub fn parse_header(raw: &[u8]) -> Result<Header, String> {
    if raw.len() > MAX_XT_BYTES {
        return Err(format!("XT file exceeds maximum supported size ({} MiB)", MAX_XT_BYTES >> 20));
    }
    let marker = b"**END_OF_HEADER";
    let e = find_bytes(raw, marker).ok_or_else(|| "missing **END_OF_HEADER marker (not a Parasolid XT file)".to_string())?;
    let body_offset = raw.get(e..).and_then(|s| s.iter().position(|&b| b == b'\n')).map_or(raw.len(), |off| e.saturating_add(off).saturating_add(1));

    let head = raw.get(..e).unwrap_or(&[]);
    let flat: Vec<u8> = head.iter().copied().filter(|&b| b != b'\n' && b != b'\r').collect();

    let mut kv = BTreeMap::new();
    let mut i = 0;
    while let Some(tail) = flat.get(i..) {
        let Some(eq_rel) = tail.iter().position(|&b| b == b'=') else {
            break;
        };
        let eq = i + eq_rel;
        let Some(after_eq) = flat.get(eq..) else {
            break;
        };
        let Some(sc_rel) = after_eq.iter().position(|&b| b == b';') else {
            break;
        };
        let sc = eq + sc_rel;
        let mut ks = eq;
        while ks > 0 && flat.get(ks - 1).is_some_and(|&b| b.is_ascii_alphanumeric() || b == b'_') {
            ks -= 1;
        }
        if let (Some(k_bytes), Some(v_bytes)) = (flat.get(ks..eq), flat.get(eq + 1..sc)) {
            kv.insert(String::from_utf8_lossy(k_bytes).into_owned(), String::from_utf8_lossy(v_bytes).into_owned());
        }
        i = sc.saturating_add(1);
    }

    let schema = kv.get("SCH").cloned().unwrap_or_default();
    let binary = kv.get("FORMAT").is_some_and(|v| v.eq_ignore_ascii_case("binary"));
    #[cfg(test)]
    let partition = kv.get("GUISE").is_some_and(|v| v.contains("partition"));

    Ok(Header {
        #[cfg(test)]
        kv,
        schema,
        modeller: String::new(),
        binary,
        #[cfg(test)]
        partition,
        body_offset,
    })
}

struct EmbeddedSchema {
    identical: bool,
    field_count: i64,
    new_type: bool,
    fields: Vec<Ft>,
    variable: bool,
    var_elem: Ft,
}

fn append_field(
    fields: &mut Vec<Ft>,
    variable: &mut bool,
    var_elem: &mut Ft,
    ptr_class: i64,
    n_elts: i64,
    field_type: &str,
) -> Result<(), String> {
    let ft = if ptr_class != 0 {
        Ft::P
    } else if let Some(&b) = field_type.as_bytes().first() {
        Ft::from_byte(b).ok_or_else(|| format!("unknown XT field type '{}'", b as char))?
    } else {
        Ft::D
    };
    if n_elts == 1 {
        *variable = true;
        *var_elem = ft;
    } else {
        let count = if n_elts > 1 { usize::try_from(n_elts).map_err(|_| "XT field element count overflow".to_string())? } else { 1 };
        let new_len = fields.len().checked_add(count).ok_or_else(|| "XT field list overflow".to_string())?;
        if new_len > MAX_XT_FIELDS {
            return Err(format!("XT embedded schema exceeds {MAX_XT_FIELDS} fields"));
        }
        fields.resize(new_len, ft);
    }
    Ok(())
}

fn read_field_descriptor(lx: &mut TextLexer) -> Result<(), String> {
    let _name = lx.read_short_string()?;
    let ptr_class = lx.read_int()?;
    let n_elts = lx.read_int()?;
    if ptr_class == 0 {
        let _type = lx.read_short_string()?;
    }
    if n_elts == 1 {
        let _xmt = lx.read_logical()?;
    }
    Ok(())
}

fn read_embedded_schema(lx: &mut TextLexer) -> Result<EmbeddedSchema, String> {
    let n = lx.read_int()?;
    if n == 255 {
        return Ok(EmbeddedSchema {
            identical: true,
            field_count: -1,
            new_type: false,
            fields: Vec::new(),
            variable: false,
            var_elem: Ft::F,
        });
    }
    if n < 0 || usize::try_from(n).map_or(true, |v| v > MAX_XT_FIELDS) {
        return lx.fail(format!("embedded schema field count {n} out of range"));
    }

    let mut es = EmbeddedSchema {
        identical: false,
        field_count: n,
        new_type: false,
        fields: Vec::new(),
        variable: false,
        var_elem: Ft::F,
    };

    // 2.1.2.2: a node type absent from the base schema is written out in full;
    // an edit script starts with C/D/I/A/Z instead.
    if lx.peek().is_ascii_digit() {
        es.new_type = true;
        let _name = lx.read_short_string()?;
        let _desc = lx.read_short_string()?;
        for _ in 0..n {
            let _fname = lx.read_short_string()?;
            let ptr_class = lx.read_int()?;
            let n_elts = lx.read_int()?;
            let ftype = if ptr_class == 0 { lx.read_short_string()? } else { String::new() };
            if n_elts == 1 {
                let _xmt = lx.read_logical()?;
            }
            append_field(&mut es.fields, &mut es.variable, &mut es.var_elem, ptr_class, n_elts, &ftype)?;
        }
        return Ok(es);
    }

    for _ in 0..MAX_XT_EDIT_OPS {
        let op = lx.read_char()?;
        match op {
            b'Z' => return Ok(es),
            b'I' | b'A' => read_field_descriptor(lx)?,
            b'C' | b'D' => {}
            _ => return lx.fail(format!("unexpected schema edit op '{}'", op as char)),
        }
    }
    lx.fail("embedded schema edit script exceeded limit")
}

fn read_field(lx: &mut TextLexer, ft: Ft, nd: &mut Node) -> Result<(), String> {
    match ft {
        Ft::C => nd.chars.push(lx.read_char()?),
        Ft::L => nd.chars.push(if lx.read_logical()? { b'T' } else { b'F' }),
        Ft::P => {
            let v = lx.read_int()?;
            let idx = i32::try_from(v).map_err(|_| format!("XT pointer index {v} out of range"))?;
            nd.ptrs.push(idx);
        }
        Ft::U | Ft::N | Ft::D | Ft::W => nd.reals.push(lx.read_int()? as f64),
        Ft::F => nd.reals.push(lx.read_double()?),
        Ft::I => {
            for _ in 0..2 {
                nd.reals.push(lx.read_double()?);
            }
        }
        Ft::V | Ft::H => {
            // A wholly-null vector collapses to a single '?'.
            lx.skip_spaces();
            if lx.peek() == b'?' {
                lx.read_double()?;
                nd.reals.extend_from_slice(&[TextLexer::NULL_DOUBLE; 3]);
            } else {
                for _ in 0..3 {
                    nd.reals.push(lx.read_double()?);
                }
            }
        }
        Ft::B => {
            for _ in 0..6 {
                nd.reals.push(lx.read_double()?);
            }
        }
        Ft::R => {
            let mut count = 0usize;
            while lx.peek() == b'T' || lx.peek() == b'F' {
                count += 1;
                if count > MAX_XT_FIELDS {
                    return lx.fail("logical run exceeded limit");
                }
                nd.chars.push(if lx.read_logical()? { b'T' } else { b'F' });
            }
        }
    }
    Ok(())
}

/// Parses a Parasolid XT text transmit file (`.x_t` / `.p_t`).
pub fn read_text_transmit(raw: &[u8]) -> Result<Model, String> {
    let header = parse_header(raw)?;
    if header.binary {
        return Err("Parasolid binary transmit files (.x_b / .p_b) are not supported yet; export as text (.x_t / .p_t)".to_string());
    }
    let mut model = Model { header, ..Model::default() };

    let tail = raw.get(model.header.body_offset..).unwrap_or(&[]);
    let body: Vec<u8> = tail.iter().copied().filter(|&b| b != b'\n' && b != b'\r').collect();
    let mut lx = TextLexer::new(body);

    // Flag sequence: 'T', modeller version, schema, optional max_node_types, usfld.
    let flag = lx.read_char()?;
    if flag != b'T' {
        if flag == b'B' {
            return Err("Parasolid binary transmit files (.x_b / .p_b) are not supported yet; export as text (.x_t / .p_t)".to_string());
        }
        return Err("not a Parasolid XT text transmit file (expected flag 'T')".to_string());
    }
    model.header.modeller = lx.read_short_string()?;
    let sch = lx.read_short_string()?;
    if !sch.is_empty() {
        model.header.schema = sch.clone();
    }
    // 2.1.2.2: when the archive name carries a base-schema suffix
    // (SCH_<ver>_<sch>_<base>), the maximum node type count follows.
    if sch.bytes().filter(|&b| b == b'_').count() >= 3 {
        let _max_node_types = lx.read_int()?;
    }
    let _usfld = lx.read_int()?;

    let mut schema = base_schema().clone();
    let mut seen = BTreeSet::new();
    let mut total_values = 0usize;

    let parse_res: Result<(), String> = (|| {
        loop {
            let type_id_i64 = lx.read_int()?;
            let type_id = i32::try_from(type_id_i64).map_err(|_| format!("XT node type {type_id_i64} out of range"))?;
            if type_id == 1 {
                let z = lx.read_int()?;
                if z == 0 {
                    model.reached_terminator = true;
                    break;
                }
                return lx.fail("terminator 1 not followed by 0");
            }
            if model.nodes.len() >= MAX_XT_NODES {
                return lx.fail(format!("XT node count exceeds limit {MAX_XT_NODES}"));
            }
            if seen.insert(type_id) {
                if seen.len() > MAX_XT_SCHEMA_TYPES {
                    return lx.fail("too many distinct XT node types");
                }
                let es = read_embedded_schema(&mut lx)?;
                if es.new_type {
                    schema.insert(
                        type_id,
                        NodeDef {
                            fields: es.fields,
                            variable: es.variable,
                            var_elem: es.var_elem,
                        },
                    );
                }
                let ours = match schema.get(&type_id) {
                    Some(def0) if def0.fields.contains(&Ft::R) => es.field_count,
                    Some(def0) => def0.fields.len() as i64 + i64::from(def0.variable),
                    None => 0,
                };
                if !es.identical && es.field_count != ours {
                    model.schema_mismatch.insert(type_id, format!("{} declared vs {ours} assumed", es.field_count));
                }
            }
            let Some(def) = schema.get(&type_id).cloned() else {
                return lx.fail(format!("unknown XT node type {type_id}"));
            };

            let var_len = if def.variable {
                let v = lx.read_int()?;
                if v < 0 {
                    return lx.fail(format!("negative variable length {v} on node type {type_id}"));
                }
                let len = usize::try_from(v).map_err(|_| "XT variable length overflow".to_string())?;
                if len > MAX_XT_VAR_LEN {
                    return lx.fail(format!("variable length {len} exceeds limit {MAX_XT_VAR_LEN}"));
                }
                len
            } else {
                0
            };
            let index_i64 = lx.read_int()?;
            let index = i32::try_from(index_i64).map_err(|_| format!("XT node index {index_i64} out of range"))?;
            let mut nd = Node { type_id, index, ..Node::default() };

            for &fc in &def.fields {
                read_field(&mut lx, fc, &mut nd)?;
            }
            if def.variable {
                if def.var_elem == Ft::C {
                    for _ in 0..var_len {
                        nd.text.push(lx.read_char()?);
                    }
                } else {
                    for _ in 0..var_len {
                        read_field(&mut lx, def.var_elem, &mut nd)?;
                    }
                }
            }

            let node_vals = nd.reals.len().saturating_add(nd.ptrs.len()).saturating_add(nd.chars.len()).saturating_add(nd.text.len());
            total_values = total_values.saturating_add(node_vals);
            if total_values > MAX_XT_TOTAL_VALUES {
                return lx.fail("XT node payload exceeds memory budget");
            }

            model.by_index.insert(nd.index, model.nodes.len());
            *model.type_count.entry(nd.type_id).or_insert(0) += 1;
            model.nodes.push(nd);
        }
        Ok(())
    })();

    if let Err(e) = parse_res {
        model.error = Some(e);
    }
    Ok(model)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_parses_multiline_kv() {
        let raw = b"**PART1;\nMC=AMD64;\nFORMAT=text;\nGUISE=transmit_partition;\nSCH=SCH_3501256_35102;\n**END_OF_HEADER***\nBODY";
        let h = parse_header(raw).ok();
        let Some(h) = h else {
            return;
        };
        assert_eq!(h.kv.get("MC").map(String::as_str), Some("AMD64"));
        assert_eq!(h.schema, "SCH_3501256_35102");
        assert!(!h.binary);
        assert!(h.partition);
        assert_eq!(&raw[h.body_offset..], b"BODY");
    }

    #[test]
    fn header_rejects_missing_marker_and_binary() {
        assert!(parse_header(b"MC=AMD64;").is_err());
        let bin = b"**PART1;\nFORMAT=binary;\n**END_OF_HEADER***\n";
        assert!(read_text_transmit(bin).is_err());
    }

    #[test]
    fn lexer_handles_tokens_nulls_and_compact_fields() {
        let mut lx = TextLexer::new(b"TF? 1224646799147348e-31 5 hello?".to_vec());
        assert_eq!(lx.read_logical(), Ok(true));
        assert_eq!(lx.read_logical(), Ok(false));
        assert_eq!(lx.read_int(), Ok(TextLexer::NULL_INT));
        let d = lx.read_double().unwrap_or(0.0);
        assert!((d - 1.224646799147348e-16).abs() < 1e-30);
        assert_eq!(lx.read_short_string().as_deref(), Ok("hello"));
        assert_eq!(lx.read_double(), Ok(TextLexer::NULL_DOUBLE));
        assert!(lx.eof());
    }

    #[test]
    fn read_field_collapses_null_vec_and_consumes_logical_run() {
        let mut lx = TextLexer::new(b"? TFFT42 ".to_vec());
        let mut nd = Node::default();
        assert!(read_field(&mut lx, Ft::V, &mut nd).is_ok());
        assert_eq!(nd.reals, vec![TextLexer::NULL_DOUBLE; 3]);
        assert!(read_field(&mut lx, Ft::R, &mut nd).is_ok());
        assert_eq!(nd.chars, b"TFFT");
        assert_eq!(lx.read_int(), Ok(42));
    }

    #[test]
    fn lexer_handles_extra_spaces_without_eating_string_payload() {
        let mut lx = TextLexer::new(b"0  0 1 d3  ab  ? ".to_vec());
        assert_eq!(lx.read_int(), Ok(0));
        assert_eq!(lx.read_int(), Ok(0));
        assert_eq!(lx.read_short_string().as_deref(), Ok("d"));
        assert_eq!(lx.read_short_string().as_deref(), Ok(" ab"));
        let mut nd = Node::default();
        assert!(read_field(&mut lx, Ft::V, &mut nd).is_ok());
        assert_eq!(nd.reals, vec![TextLexer::NULL_DOUBLE; 3]);
        assert!(lx.eof());

        // Regression: schema edit script with double space between ptr_class and n_elts.
        let mut lx2 = TextLexer::new(b"11 CCCDCCDI12 finger_index0  0 1 dI12 finger_block1012 0 CZ".to_vec());
        let es = read_embedded_schema(&mut lx2);
        assert!(es.is_ok(), "unexpected error: {:?}", es.err());
        assert!(lx2.eof());

        // Regression: assembly (10), instance (11), and transform (100) layouts from Parasolid 36.1.
        let body = concat!(
            "**PART1;\nFORMAT=text;\nSCH=SCH_3601228_36001;\n**END_OF_HEADER***\n",
            "T1 :1 s0 ",
            "10 255 1 7 2 3 0 0 0 0 0 0 0 0 1e3 1e-8 0 0 0 1 0 1 4 0 ",
            "11 255 4 5 0 1 7 8 1 9 0 0 0 ",
            "100 255 8 6 4 0 0 1 0 0 0 1 0 0 0 1 0 0 0 1 0 ?0 ",
            "1 0"
        );
        let m = read_text_transmit(body.as_bytes());
        assert!(m.is_ok(), "unexpected parse error: {:?}", m.err());
        if let Ok(m) = m {
            assert!(m.error.is_none(), "unexpected model error: {:?}", m.error);
            assert!(m.reached_terminator);
            assert_eq!(m.nodes.len(), 3);
        }
    }

    #[test]
    fn rejects_hostile_short_string_and_negative_var_len() {
        let mut lx = TextLexer::new(b"99999999999 abc".to_vec());
        assert!(lx.read_short_string().is_err());
        let mut lx2 = TextLexer::new(b"-5 abc".to_vec());
        assert!(lx2.read_short_string().is_err());
    }
}
