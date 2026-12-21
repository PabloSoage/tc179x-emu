//! A small reader for ASAM MCD-2 MC (A2L / "DAMOS") description files: enough to find
//! the measurement variables of an ECU image by name and turn their raw RAM values into
//! physical ones.
//!
//! The emulator ships no A2L; the user supplies the one that belongs to their image.
//! Read: `MEASUREMENT` (name, description, datatype, conversion, `ECU_ADDRESS`,
//! `BIT_MASK`, `ARRAY_SIZE`/`MATRIX_DIM`), `COMPU_METHOD` (`IDENTICAL`, `LINEAR`,
//! `RAT_FUNC`, `TAB_VERB`) and `COMPU_VTAB`. Strings may escape quotes as `\"` or `""`.
//! The calibration (`CHARACTERISTIC`, `AXIS_PTS`, `RECORD_LAYOUT`): see [`cal`].

use std::collections::HashMap;

pub mod cal;
pub use cal::{AxisPoints, CalIndex, CalKind, Characteristic, Placed, Run};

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

    /// Little-endian bytes of the raw value `raw`, rounded to the nearest for the integer
    /// types; `Err` with the type's limits when it does not fit.
    pub fn encode(self, raw: f64) -> Result<Vec<u8>, String> {
        let int = |lo: f64, hi: f64, n: usize| {
            let r = raw.round();
            if raw.is_finite() && (lo..=hi).contains(&r) {
                Ok((r as i64).to_le_bytes()[..n].to_vec())
            } else {
                Err(format!("out of range: {lo} to {hi} as stored"))
            }
        };
        match self {
            Self::UByte => int(0.0, 255.0, 1),
            Self::SByte => int(-128.0, 127.0, 1),
            Self::UWord => int(0.0, 65535.0, 2),
            Self::SWord => int(-32768.0, 32767.0, 2),
            Self::ULong => int(0.0, 4_294_967_295.0, 4),
            Self::SLong => int(-2_147_483_648.0, 2_147_483_647.0, 4),
            Self::Float32 => Ok((raw as f32).to_le_bytes().to_vec()),
            Self::Float64 => Ok(raw.to_le_bytes().to_vec()),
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
    /// The raw value that converts to `phys`, for the conversions that can be inverted
    /// (identical, linear, the linear form of a rational function).
    #[must_use]
    pub fn invert(&self, phys: f64) -> Option<f64> {
        match &self.conv {
            Conversion::Identical => Some(phys),
            Conversion::Linear(a, b) if *a != 0.0 => Some((phys - b) / a),
            Conversion::RatFunc([a, b, c, d, e, f])
                if *a == 0.0 && *d == 0.0 && *e == 0.0 && *b != 0.0 && *f != 0.0 =>
            {
                Some((b * phys + c) / f)
            }
            _ => None,
        }
    }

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
    /// Calibration objects by name.
    pub characteristics: HashMap<String, cal::Characteristic>,
    /// Shared axes by name.
    pub axis_pts: HashMap<String, cal::AxisPts>,
    /// Record layouts by name.
    pub layouts: HashMap<String, Vec<cal::LayoutItem>>,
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
    /// Parse an A2L file's bytes: UTF-8 when they are valid UTF-8, Latin-1 otherwise
    /// (DAMOS files are Latin-1 in practice: a "für" must not come out as "f�r").
    #[must_use]
    pub fn parse_bytes(bytes: &[u8]) -> Self {
        match std::str::from_utf8(bytes) {
            Ok(t) => Self::parse(t),
            Err(_) => Self::parse(&bytes.iter().map(|&b| char::from(b)).collect::<String>()),
        }
    }

    /// Parse A2L text.
    #[must_use]
    pub fn parse(text: &str) -> Self {
        let t = tokens(text);
        let mut a = Self::default();
        let mut vtabs: HashMap<String, (HashMap<i64, String>, Option<String>)> = HashMap::new();
        let mut methods: Vec<(String, String, String, Vec<&str>)> = Vec::new();
        for (kind, b) in blocks(
            &t,
            &[
                "MEASUREMENT",
                "COMPU_METHOD",
                "COMPU_VTAB",
                "CHARACTERISTIC",
                "AXIS_PTS",
                "RECORD_LAYOUT",
            ],
        ) {
            match kind {
                "CHARACTERISTIC" => {
                    if let Some(c) = cal::parse_characteristic(&b) {
                        a.characteristics.insert(c.name.clone(), c);
                    }
                }
                "AXIS_PTS" => {
                    if let Some(x) = cal::parse_axis_pts(&b) {
                        a.axis_pts.insert(x.name.clone(), x);
                    }
                }
                "RECORD_LAYOUT" if !b.is_empty() => {
                    a.layouts.insert(b[0].to_string(), cal::parse_layout(&b));
                }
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

    #[test]
    fn reads_latin1_and_utf8_files() {
        let latin1 = b"/begin MEASUREMENT M \"f\xfcr\" UBYTE NO_COMPU_METHOD 1 0 0 255 ECU_ADDRESS 0xD0000000 /end MEASUREMENT";
        assert_eq!(A2l::parse_bytes(latin1).measurements["M"].desc, "für");
        let utf8 = "/begin MEASUREMENT M \"für\" UBYTE NO_COMPU_METHOD 1 0 0 255 ECU_ADDRESS 0xD0000000 /end MEASUREMENT";
        assert_eq!(
            A2l::parse_bytes(utf8.as_bytes()).measurements["M"].desc,
            "für"
        );
    }
}

#[cfg(test)]
mod cal_tests {
    use super::*;

    const CAL: &str = r#"
/begin COMPU_METHOD Nm "" LINEAR "%6.1" "Nm" COEFFS_LINEAR 0.1 0 /end COMPU_METHOD
/begin COMPU_METHOD EngN "" RAT_FUNC "%6.1" "rpm" COEFFS 0 1 0 0 0 1 /end COMPU_METHOD
/begin RECORD_LAYOUT Map_Xs16Ys16Ws16
  NO_AXIS_PTS_X 1 SWORD NO_AXIS_PTS_Y 2 SWORD AXIS_PTS_X 3 SWORD INDEX_INCR DIRECT
  AXIS_PTS_Y 4 SWORD INDEX_INCR DIRECT FNC_VALUES 5 SWORD COLUMN_DIR DIRECT
/end RECORD_LAYOUT
/begin RECORD_LAYOUT Val_Wu8 FNC_VALUES 1 UBYTE ROW_DIR DIRECT /end RECORD_LAYOUT
/begin RECORD_LAYOUT Ax_s16 NO_AXIS_PTS_X 1 UWORD AXIS_PTS_X 2 SWORD INDEX_INCR DIRECT /end RECORD_LAYOUT
/begin RECORD_LAYOUT Cur_Ws16 FNC_VALUES 1 SWORD ROW_DIR DIRECT /end RECORD_LAYOUT
/begin CHARACTERISTIC Trq_MAP "torque" MAP 0x80000010 Map_Xs16Ys16Ws16 0 Nm -3276.8 3276.7
  /begin AXIS_DESCR STD_AXIS Eng_n EngN 4 0 8000 /end AXIS_DESCR
  /begin AXIS_DESCR STD_AXIS Pedal NO_COMPU_METHOD 3 0 100 /end AXIS_DESCR
/end CHARACTERISTIC
/begin CHARACTERISTIC Sw_C "switch" VALUE 0x80000001 Val_Wu8 0 NO_COMPU_METHOD 0 255 /end CHARACTERISTIC
/begin CHARACTERISTIC Com_CUR "shared axis" CURVE 0x80000040 Cur_Ws16 0 Nm 0 1000
  /begin AXIS_DESCR COM_AXIS Eng_n EngN 4 0 8000 AXIS_PTS_REF N_AX /end AXIS_DESCR
/end CHARACTERISTIC
/begin AXIS_PTS N_AX "" 0x80000060 Eng_n Ax_s16 0 EngN 4 0 8000 /end AXIS_PTS
"#;

    fn image() -> Vec<u8> {
        let mut img = vec![0u8; 0x100];
        img[1] = 7;
        // map at 0x10: 2 x points, 2 y points, x 1000 2000, y 0 50, values 10..13 (×0.1 Nm)
        let w: [i16; 10] = [2, 2, 1000, 2000, 0, 50, 100, 110, 120, 130];
        for (i, v) in w.iter().enumerate() {
            img[0x10 + 2 * i..0x12 + 2 * i].copy_from_slice(&v.to_le_bytes());
        }
        // shared axis at 0x60: 3 points; curve at 0x40: 3 values
        for (i, v) in [3i16, 800, 1600, 2400].iter().enumerate() {
            img[0x60 + 2 * i..0x62 + 2 * i].copy_from_slice(&v.to_le_bytes());
        }
        for (i, v) in [500i16, 600, 700].iter().enumerate() {
            img[0x40 + 2 * i..0x42 + 2 * i].copy_from_slice(&v.to_le_bytes());
        }
        img
    }

    #[test]
    fn places_maps_values_and_shared_axes() {
        let a = A2l::parse(CAL);
        let img = image();
        let read = |addr: u32, n: usize| -> Option<Vec<u8>> {
            let o = (addr - 0x8000_0000) as usize;
            img.get(o..o + n).map(<[u8]>::to_vec)
        };
        let m = &a.characteristics["Trq_MAP"];
        let p = a.place(m, &read).unwrap();
        assert_eq!(p.axes.len(), 2);
        let AxisPoints::Stored(x) = &p.axes[0] else {
            panic!()
        };
        assert_eq!(cal::read_run(x, &read).unwrap(), vec![1000.0, 2000.0]);
        assert_eq!(p.values.address, 0x8000_001C);
        assert_eq!(p.values.count, 4);
        assert_eq!(p.size, 20);
        let v = cal::read_run(&p.values, &read).unwrap();
        assert!(p.column_dir);
        // column by column: cell (x=1, y=0) is the third value
        assert_eq!(p.cell(1, 0), 2);
        assert_eq!(p.xy(1), (0, 1));
        assert_eq!(a.phys("Nm", v[p.cell(1, 1)]), 13.0);
        let s = a.place(&a.characteristics["Sw_C"], &read).unwrap();
        assert_eq!((s.values.count, s.size), (1, 1));
        let c = a.place(&a.characteristics["Com_CUR"], &read).unwrap();
        assert_eq!(c.values.count, 3, "count from the shared axis");
        assert_eq!(c.size, 6);
        let idx = CalIndex::build(&a, &read);
        assert_eq!(idx.at(0x8000_0020), Some("Trq_MAP"));
        assert_eq!(idx.at(0x8000_0041), Some("Com_CUR"));
        assert_eq!(idx.at(0x8000_0030), None);
    }

    #[test]
    fn encodes_a_cell_in_physical_units() {
        let a = A2l::parse(CAL);
        let img = image();
        let read = |addr: u32, n: usize| -> Option<Vec<u8>> {
            let o = (addr - 0x8000_0000) as usize;
            img.get(o..o + n).map(<[u8]>::to_vec)
        };
        let m = &a.characteristics["Trq_MAP"];
        let p = a.place(m, &read).unwrap();
        // 14.2 Nm at ×0.1 is 142, little-endian, in the fourth value
        let (at, b) = a.encode_cell(m, &p, 3, 14.2).unwrap();
        assert_eq!((at, b), (0x8000_0022, vec![142, 0]));
        let e = a.encode_cell(m, &p, 0, 5000.0).unwrap_err();
        assert!(e.contains("out of range"), "{e}");
        assert!(a.encode_cell(m, &p, 4, 1.0).is_err(), "no fifth value");
        let s = &a.characteristics["Sw_C"];
        let sp = a.place(s, &read).unwrap();
        assert_eq!(
            a.encode_cell(s, &sp, 0, 9.0).unwrap(),
            (0x8000_0001, vec![9])
        );
        // the rational function's linear form inverts too
        assert_eq!(a.methods["EngN"].invert(1500.0), Some(1500.0));
    }
}
