//! A small reader for ASAM MCD-2 MC (A2L / "DAMOS") description files: enough to find
//! the measurement variables of an ECU image by name and turn their raw RAM values into
//! physical ones.
//!
//! The emulator ships no A2L; the user supplies the one that belongs to their image.
//! Read: `MEASUREMENT` (name, description, datatype, conversion, `ECU_ADDRESS`,
//! `BIT_MASK`, `ARRAY_SIZE`/`MATRIX_DIM`), `COMPU_METHOD` (`IDENTICAL`, `LINEAR`,
//! `RAT_FUNC`, `TAB_VERB`) and `COMPU_VTAB`. Strings may escape quotes as `\"` or `""`.

use std::collections::HashMap;

/// Scalar datatypes of a measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DataType {
    /// 8-bit unsigned.
    UByte,
    /// 8-bit signed.
    SByte,
    /// 16-bit unsigned.
    UWord,
    /// 16-bit signed.
    SWord,
    /// 32-bit unsigned.
    ULong,
    /// 32-bit signed.
    SLong,
    /// IEEE single.
    Float32,
    /// IEEE double.
    Float64,
}

impl DataType {
    fn parse(s: &str) -> Option<Self> {
        Some(match s {
            "UBYTE" => Self::UByte,
            "SBYTE" => Self::SByte,
            "UWORD" => Self::UWord,
            "SWORD" => Self::SWord,
            "ULONG" => Self::ULong,
            "SLONG" => Self::SLong,
            "FLOAT32_IEEE" => Self::Float32,
            "FLOAT64_IEEE" => Self::Float64,
            _ => return None,
        })
    }

    /// Size in bytes.
    #[must_use]
    pub fn size(self) -> usize {
        match self {
            Self::UByte | Self::SByte => 1,
            Self::UWord | Self::SWord => 2,
            Self::ULong | Self::SLong | Self::Float32 => 4,
            Self::Float64 => 8,
        }
    }

    /// The raw value of little-endian `bytes` (at least [`DataType::size`] long).
    #[must_use]
    pub fn decode(self, b: &[u8]) -> f64 {
        let u = |n: usize| {
            b[..n]
                .iter()
                .rev()
                .fold(0u64, |a, &x| (a << 8) | u64::from(x))
        };
        match self {
            Self::UByte => u(1) as f64,
            Self::SByte => f64::from(b[0] as i8),
            Self::UWord => u(2) as f64,
            Self::SWord => f64::from(u(2) as u16 as i16),
            Self::ULong => u(4) as f64,
            Self::SLong => f64::from(u(4) as u32 as i32),
            Self::Float32 => f64::from(f32::from_bits(u(4) as u32)),
            Self::Float64 => f64::from_bits(u(8)),
        }
    }
}

/// How a raw value becomes a physical one.
#[derive(Clone, Debug, PartialEq)]
pub enum Conversion {
    /// Physical = raw.
    Identical,
    /// `RAT_FUNC` coefficients a..f: raw = (a·x² + b·x + c) / (d·x² + e·x + f).
    RatFunc([f64; 6]),
    /// Physical = a·raw + b.
    Linear(f64, f64),
    /// Raw values with names.
    Verbal(HashMap<i64, String>, Option<String>),
}

/// A physical value.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// A number with its unit.
    Number(f64, String),
    /// A named state.
    Text(String),
}

impl std::fmt::Display for Value {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Number(v, u) if u.is_empty() => write!(f, "{v}"),
            Self::Number(v, u) => write!(f, "{v} {u}"),
            Self::Text(t) => f.write_str(t),
        }
    }
}

/// A conversion method and its unit.
#[derive(Clone, Debug, PartialEq)]
pub struct CompuMethod {
    /// The conversion.
    pub conv: Conversion,
    /// Physical unit.
    pub unit: String,
}

impl CompuMethod {
    /// Convert a raw value.
    #[must_use]
    pub fn apply(&self, raw: f64) -> Value {
        let n = |v: f64| Value::Number(v, self.unit.clone());
        match &self.conv {
            Conversion::Identical => n(raw),
            Conversion::Linear(a, b) => n(a * raw + b),
            Conversion::RatFunc([a, b, c, d, e, f]) => {
                // Invert raw = (b·x + c) / f for the linear form Bosch files use; other
                // shapes fall back to the raw value.
                if *a == 0.0 && *d == 0.0 && *e == 0.0 && *b != 0.0 {
                    n((raw * f - c) / b)
                } else {
                    n(raw)
                }
            }
            Conversion::Verbal(tab, default) => {
                let k = raw as i64;
                Value::Text(
                    tab.get(&k)
                        .cloned()
                        .or_else(|| default.clone())
                        .unwrap_or_else(|| k.to_string()),
                )
            }
        }
    }
}

/// A measurement variable.
#[derive(Clone, Debug, PartialEq)]
pub struct Measurement {
    /// Name.
    pub name: String,
    /// Description.
    pub desc: String,
    /// Datatype.
    pub dtype: DataType,
    /// Conversion method name.
    pub conversion: String,
    /// Address in the ECU.
    pub address: u32,
    /// Bit mask, if the variable is a bit field.
    pub bit_mask: Option<u64>,
    /// Number of elements (1 for a scalar).
    pub count: usize,
}

/// The parts of an A2L file this crate reads.
#[derive(Clone, Debug, Default)]
pub struct A2l {
    /// Measurements by name.
    pub measurements: HashMap<String, Measurement>,
    /// Conversion methods by name.
    pub methods: HashMap<String, CompuMethod>,
}

fn tokens(text: &str) -> Vec<&str> {
    let b = text.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        match b[i] {
            c if c.is_ascii_whitespace() => i += 1,
            b'/' if b.get(i + 1) == Some(&b'*') => {
                i = text[i + 2..].find("*/").map_or(b.len(), |p| i + 2 + p + 2);
            }
            b'/' if b.get(i + 1) == Some(&b'/') => {
                i = text[i..].find('\n').map_or(b.len(), |p| i + p);
            }
            b'"' => {
                let start = i;
                i += 1;
                while i < b.len() {
                    match b[i] {
                        b'\\' => i += 2,
                        b'"' if b.get(i + 1) == Some(&b'"') => i += 2,
                        b'"' => break,
                        _ => i += 1,
                    }
                }
                i = (i + 1).min(b.len());
                out.push(&text[start..i]);
            }
            _ => {
                let start = i;
                while i < b.len() && !b[i].is_ascii_whitespace() {
                    i += 1;
                }
                out.push(&text[start..i]);
            }
        }
    }
    out
}

fn unquote(s: &str) -> String {
    let s = s.strip_prefix('"').unwrap_or(s);
    let s = s.strip_suffix('"').unwrap_or(s);
    s.replace("\"\"", "\"").replace("\\\"", "\"")
}

fn num(s: &str) -> Option<f64> {
    if let Some(h) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u64::from_str_radix(h, 16).ok().map(|v| v as f64)
    } else {
        s.parse().ok()
    }
}

fn int(s: &str) -> Option<u64> {
    if let Some(h) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u64::from_str_radix(h, 16).ok()
    } else {
        s.parse().ok()
    }
}

/// The body of each top-level `/begin KIND … /end KIND` block (nested blocks included).
fn blocks<'a>(t: &[&'a str], kinds: &[&str]) -> Vec<(&'a str, Vec<&'a str>)> {
    let mut out = Vec::new();
    let mut i = 0;
    while i + 1 < t.len() {
        if t[i] == "/begin" && kinds.contains(&t[i + 1]) {
            let kind = t[i + 1];
            let mut depth = 1;
            let mut j = i + 2;
            while j < t.len() && depth > 0 {
                match t[j] {
                    "/begin" => depth += 1,
                    "/end" => depth -= 1,
                    _ => {}
                }
                j += 1;
            }
            out.push((kind, t[i + 2..j.saturating_sub(1)].to_vec()));
            i = j + 1;
        } else {
            i += 1;
        }
    }
    out
}

impl A2l {
    /// Parse A2L text.
    #[must_use]
    pub fn parse(text: &str) -> Self {
        let t = tokens(text);
        let mut a = Self::default();
        let mut vtabs: HashMap<String, (HashMap<i64, String>, Option<String>)> = HashMap::new();
        let mut methods: Vec<(String, String, String, Vec<&str>)> = Vec::new();
        for (kind, b) in blocks(&t, &["MEASUREMENT", "COMPU_METHOD", "COMPU_VTAB"]) {
            match kind {
                "MEASUREMENT" if b.len() >= 8 => {
                    let Some(dtype) = DataType::parse(b[2]) else {
                        continue;
                    };
                    let kw = |k: &str| b.iter().position(|&x| x == k).and_then(|p| b.get(p + 1));
                    let Some(address) = kw("ECU_ADDRESS").and_then(|s| int(s)) else {
                        continue;
                    };
                    let count = kw("ARRAY_SIZE")
                        .or_else(|| kw("MATRIX_DIM"))
                        .and_then(|s| int(s))
                        .unwrap_or(1) as usize;
                    let m = Measurement {
                        name: b[0].to_string(),
                        desc: unquote(b[1]),
                        dtype,
                        conversion: b[3].to_string(),
                        address: address as u32,
                        bit_mask: kw("BIT_MASK").and_then(|s| int(s)),
                        count: count.max(1),
                    };
                    a.measurements.insert(m.name.clone(), m);
                }
                "COMPU_METHOD" if b.len() >= 5 => {
                    methods.push((b[0].to_string(), b[2].to_string(), unquote(b[4]), b));
                }
                "COMPU_VTAB" if b.len() >= 4 => {
                    let n = int(b[3]).unwrap_or(0) as usize;
                    let mut tab = HashMap::new();
                    for k in 0..n {
                        if let (Some(v), Some(s)) = (b.get(4 + 2 * k), b.get(5 + 2 * k)) {
                            if let Some(v) = num(v) {
                                tab.insert(v as i64, unquote(s));
                            }
                        }
                    }
                    let default = b
                        .iter()
                        .position(|&x| x == "DEFAULT_VALUE")
                        .and_then(|p| b.get(p + 1))
                        .map(|s| unquote(s));
                    vtabs.insert(b[0].to_string(), (tab, default));
                }
                _ => {}
            }
        }
        for (name, kind, unit, b) in methods {
            let after = |k: &str, n: usize| -> Option<Vec<f64>> {
                let p = b.iter().position(|&x| x == k)?;
                b.get(p + 1..p + 1 + n)?.iter().map(|s| num(s)).collect()
            };
            let conv = match kind.as_str() {
                "IDENTICAL" => Conversion::Identical,
                "LINEAR" => match after("COEFFS_LINEAR", 2) {
                    Some(c) => Conversion::Linear(c[0], c[1]),
                    None => continue,
                },
                "RAT_FUNC" => match after("COEFFS", 6) {
                    Some(c) => Conversion::RatFunc([c[0], c[1], c[2], c[3], c[4], c[5]]),
                    None => continue,
                },
                "TAB_VERB" => {
                    let Some(r) = b
                        .iter()
                        .position(|&x| x == "COMPU_TAB_REF")
                        .and_then(|p| b.get(p + 1))
                    else {
                        continue;
                    };
                    let (tab, d) = vtabs.get(*r).cloned().unwrap_or_default();
                    Conversion::Verbal(tab, d)
                }
                _ => continue,
            };
            a.methods.insert(name, CompuMethod { conv, unit });
        }
        a
    }

    /// Measurements whose name contains `pattern` (case-insensitive), sorted by name.
    #[must_use]
    pub fn find(&self, pattern: &str) -> Vec<&Measurement> {
        let p = pattern.to_ascii_lowercase();
        let mut v: Vec<_> = self
            .measurements
            .values()
            .filter(|m| m.name.to_ascii_lowercase().contains(&p))
            .collect();
        v.sort_by(|a, b| a.name.cmp(&b.name));
        v
    }

    /// The physical value of `m` given the bytes at its address.
    #[must_use]
    pub fn value(&self, m: &Measurement, bytes: &[u8]) -> Value {
        let mut raw = m.dtype.decode(bytes);
        if let Some(mask) = m.bit_mask {
            let r = raw as u64 & mask;
            raw = (r >> mask.trailing_zeros()) as f64;
        }
        match self.methods.get(&m.conversion) {
            Some(c) => c.apply(raw),
            None => Value::Number(raw, String::new()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r#"
/begin COMPU_METHOD EngN "" RAT_FUNC "%6.1" "rpm" COEFFS 0 2 0 0 0 1 /end COMPU_METHOD
/begin COMPU_METHOD St "" TAB_VERB "%1" "" COMPU_TAB_REF St_vt /end COMPU_METHOD
/begin COMPU_VTAB St_vt "" TAB_VERB 2 0 "OFF" 1 "RUN" DEFAULT_VALUE "?" /end COMPU_VTAB
/begin MEASUREMENT Eng_n "engine speed ""n""" SWORD EngN 1 0 -16384 16383
  ECU_ADDRESS 0xD0001000 /end MEASUREMENT
/begin MEASUREMENT Eng_st "state \"x\"" UBYTE St 1 0 0 255
  BIT_MASK 0x6 ECU_ADDRESS 0xD0001002 /end MEASUREMENT
"#;

    #[test]
    fn parses_and_converts() {
        let a = A2l::parse(SAMPLE);
        let n = &a.measurements["Eng_n"];
        assert_eq!(n.address, 0xD000_1000);
        assert_eq!(n.desc, "engine speed \"n\"");
        assert_eq!(
            a.value(n, &1600i16.to_le_bytes()),
            Value::Number(800.0, "rpm".into())
        );
        let s = &a.measurements["Eng_st"];
        assert_eq!(a.value(s, &[0b010]), Value::Text("RUN".into()));
        assert_eq!(a.value(s, &[0b110]), Value::Text("?".into()));
        assert_eq!(a.find("eng_").len(), 2);
    }
}
