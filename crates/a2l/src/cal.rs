//! Calibration objects: `CHARACTERISTIC`, `AXIS_PTS` and the `RECORD_LAYOUT`s that say how
//! they sit in flash, decoded from an image.
//!
//! Read: the object kinds `VALUE`, `CURVE`, `MAP`, `CUBOID`, `VAL_BLK` and `ASCII`; axis
//! descriptions `STD_AXIS` (points in the object, their count in it as `NO_AXIS_PTS_x` or
//! fixed at `MAX_AXIS_POINTS`), `COM_AXIS` (points in an `AXIS_PTS` object) and `FIX_AXIS`
//! (`FIX_AXIS_PAR offset shift count`, `FIX_AXIS_PAR_DIST offset distance count`); layout
//! entries `NO_AXIS_PTS_x`, `AXIS_PTS_x`, `FNC_VALUES`, and the fixed-size ones that only
//! take room (`SRC_ADDR_x`, `OFFSET_x`, `SHIFT_OP_x`, `RIP_ADDR_x`, `IDENTIFICATION`).
//! `FNC_VALUES … ROW_DIR` stores a map row by row (x fastest), `COLUMN_DIR` column by
//! column (y fastest, as the Bosch files of this project do); [`Placed::cell`] hides the
//! difference. `[SUP]`: the alignments: an entry of n bytes starts at a multiple of n
//! from the object's start when the object starts at an even address, as the EDC17 images
//! of this project do.

use crate::{DataType, int, unquote};

/// What a calibration object is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalKind {
    /// One value.
    Value,
    /// Values over one axis.
    Curve,
    /// Values over two axes.
    Map,
    /// Values over three axes.
    Cuboid,
    /// An array of values (`NUMBER` or `MATRIX_DIM`).
    ValBlk,
    /// A string (`NUMBER` bytes).
    Ascii,
}

impl CalKind {
    fn parse(s: &str) -> Option<Self> {
        Some(match s {
            "VALUE" => Self::Value,
            "CURVE" => Self::Curve,
            "MAP" => Self::Map,
            "CUBOID" => Self::Cuboid,
            "VAL_BLK" => Self::ValBlk,
            "ASCII" => Self::Ascii,
            _ => return None,
        })
    }

    /// Number of axes.
    #[must_use]
    pub fn dims(self) -> usize {
        match self {
            Self::Curve => 1,
            Self::Map => 2,
            Self::Cuboid => 3,
            _ => 0,
        }
    }
}

/// How an axis of an object is given.
#[derive(Clone, Debug, PartialEq)]
pub enum AxisKind {
    /// Points inside the object.
    Std,
    /// Points in an `AXIS_PTS` object of that name.
    Com(String),
    /// Computed points: offset, step, count.
    Fix(f64, f64, usize),
}

/// One axis of an object (`AXIS_DESCR`).
#[derive(Clone, Debug, PartialEq)]
pub struct AxisDescr {
    /// Where its points are.
    pub kind: AxisKind,
    /// The measurement that feeds it.
    pub input: String,
    /// Conversion of its points.
    pub conversion: String,
    /// Most points it can have.
    pub max_points: usize,
}

/// A `CHARACTERISTIC`.
#[derive(Clone, Debug, PartialEq)]
pub struct Characteristic {
    /// Name.
    pub name: String,
    /// Description.
    pub desc: String,
    /// Kind.
    pub kind: CalKind,
    /// Address in flash.
    pub address: u32,
    /// Record layout name.
    pub layout: String,
    /// Conversion of the values.
    pub conversion: String,
    /// Axes, in order x, y, z.
    pub axes: Vec<AxisDescr>,
    /// `NUMBER` / `MATRIX_DIM` element count of a `VAL_BLK` or `ASCII`.
    pub number: usize,
}

/// An `AXIS_PTS` object: points shared by several objects.
#[derive(Clone, Debug, PartialEq)]
pub struct AxisPts {
    /// Name.
    pub name: String,
    /// Address in flash.
    pub address: u32,
    /// The measurement that feeds it.
    pub input: String,
    /// Record layout name.
    pub layout: String,
    /// Conversion of the points.
    pub conversion: String,
    /// Most points.
    pub max_points: usize,
}

/// One entry of a record layout.
#[derive(Clone, Debug, PartialEq)]
pub struct LayoutItem {
    /// Position (order) in the record.
    pub pos: u32,
    /// Keyword (`FNC_VALUES`, `AXIS_PTS_X`, `NO_AXIS_PTS_Y`…).
    pub key: String,
    /// Datatype.
    pub dtype: DataType,
    /// `FNC_VALUES … COLUMN_DIR`: values column by column.
    pub column_dir: bool,
}

/// A run of elements of one datatype at an address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Run {
    /// First element.
    pub address: u32,
    /// Elements.
    pub count: usize,
    /// Their datatype.
    pub dtype: DataType,
}

impl Run {
    /// Bytes it spans.
    #[must_use]
    pub fn bytes(&self) -> usize {
        self.count * self.dtype.size()
    }

    /// Whether `a` is inside it.
    #[must_use]
    pub fn contains(&self, a: u32) -> bool {
        a >= self.address && ((a - self.address) as usize) < self.bytes()
    }
}

/// Where an object's pieces are, read from an image.
#[derive(Clone, Debug, PartialEq)]
pub struct Placed {
    /// Axis points (x, y, z as the object has them): stored ones as a [`Run`], computed
    /// ones (`FIX_AXIS`) as their values.
    pub axes: Vec<AxisPoints>,
    /// The values.
    pub values: Run,
    /// Bytes from the object's address to its end (the object itself, not a shared axis).
    pub size: usize,
    /// Values stored column by column (y fastest).
    pub column_dir: bool,
}

impl Placed {
    /// Index into the values of the cell at x index `ix`, y index `iy`.
    #[must_use]
    pub fn cell(&self, ix: usize, iy: usize) -> usize {
        let nx = self.axes.first().map_or(1, AxisPoints::len).max(1);
        let ny = self.axes.get(1).map_or(1, AxisPoints::len).max(1);
        if self.column_dir {
            ix * ny + iy
        } else {
            iy * nx + ix
        }
    }

    /// The (x index, y index) of value index `k`.
    #[must_use]
    pub fn xy(&self, k: usize) -> (usize, usize) {
        let nx = self.axes.first().map_or(1, AxisPoints::len).max(1);
        let ny = self.axes.get(1).map_or(1, AxisPoints::len).max(1);
        if self.column_dir {
            (k / ny, k % ny)
        } else {
            (k % nx, k / nx)
        }
    }
}

/// The points of one axis.
#[derive(Clone, Debug, PartialEq)]
pub enum AxisPoints {
    /// Stored in flash.
    Stored(Run),
    /// Computed (raw values).
    Computed(Vec<f64>),
}

impl AxisPoints {
    /// Number of points.
    #[must_use]
    pub fn len(&self) -> usize {
        match self {
            Self::Stored(r) => r.count,
            Self::Computed(v) => v.len(),
        }
    }

    /// No points.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

pub(crate) fn parse_layout(b: &[&str]) -> Vec<LayoutItem> {
    let mut items = Vec::new();
    let mut i = 1;
    while i < b.len() {
        let key = b[i];
        let takes = matches!(
            key,
            "FNC_VALUES"
                | "AXIS_PTS_X"
                | "AXIS_PTS_Y"
                | "AXIS_PTS_Z"
                | "NO_AXIS_PTS_X"
                | "NO_AXIS_PTS_Y"
                | "NO_AXIS_PTS_Z"
                | "SRC_ADDR_X"
                | "SRC_ADDR_Y"
                | "SRC_ADDR_Z"
                | "OFFSET_X"
                | "OFFSET_Y"
                | "OFFSET_Z"
                | "SHIFT_OP_X"
                | "SHIFT_OP_Y"
                | "SHIFT_OP_Z"
                | "RIP_ADDR_X"
                | "RIP_ADDR_Y"
                | "RIP_ADDR_Z"
                | "RIP_ADDR_W"
                | "IDENTIFICATION"
        );
        if takes {
            if let (Some(pos), Some(dt)) = (
                b.get(i + 1).and_then(|s| int(s)),
                b.get(i + 2).and_then(|s| DataType::parse(s)),
            ) {
                items.push(LayoutItem {
                    pos: pos as u32,
                    key: key.to_string(),
                    dtype: dt,
                    column_dir: key == "FNC_VALUES" && b.get(i + 3) == Some(&"COLUMN_DIR"),
                });
                i += 3;
                continue;
            }
        }
        i += 1;
    }
    items.sort_by_key(|x| x.pos);
    items
}

/// The `/begin AXIS_DESCR … /end AXIS_DESCR` sub-blocks of a body, in order.
fn axis_descrs(b: &[&str]) -> Vec<AxisDescr> {
    let mut out = Vec::new();
    let mut i = 0;
    while i + 1 < b.len() {
        if b[i] == "/begin" && b[i + 1] == "AXIS_DESCR" {
            let mut j = i + 2;
            while j < b.len() && !(b[j] == "/end" && b.get(j + 1) == Some(&"AXIS_DESCR")) {
                j += 1;
            }
            let a = &b[i + 2..j];
            if a.len() >= 4 {
                let kw = |k: &str| a.iter().position(|&x| x == k);
                let max_points = int(a[3]).unwrap_or(0) as usize;
                let kind = match a[0] {
                    "COM_AXIS" | "RES_AXIS" | "CURVE_AXIS" => kw("AXIS_PTS_REF")
                        .and_then(|p| a.get(p + 1))
                        .or_else(|| kw("CURVE_AXIS_REF").and_then(|p| a.get(p + 1)))
                        .map_or(AxisKind::Std, |r| AxisKind::Com((*r).to_string())),
                    "FIX_AXIS" => {
                        let par = |k: &str| -> Option<Vec<f64>> {
                            let p = kw(k)?;
                            a.get(p + 1..p + 4)?.iter().map(|s| crate::num(s)).collect()
                        };
                        if let Some(v) = par("FIX_AXIS_PAR_DIST") {
                            AxisKind::Fix(v[0], v[1], v[2] as usize)
                        } else if let Some(v) = par("FIX_AXIS_PAR") {
                            AxisKind::Fix(v[0], 2f64.powi(v[1] as i32), v[2] as usize)
                        } else {
                            AxisKind::Fix(0.0, 1.0, max_points)
                        }
                    }
                    _ => AxisKind::Std,
                };
                out.push(AxisDescr {
                    kind,
                    input: a[1].to_string(),
                    conversion: a[2].to_string(),
                    max_points,
                });
            }
            i = j + 2;
        } else {
            i += 1;
        }
    }
    out
}

pub(crate) fn parse_characteristic(b: &[&str]) -> Option<Characteristic> {
    if b.len() < 7 {
        return None;
    }
    let kind = CalKind::parse(b[2])?;
    let address = int(b[3])? as u32;
    let kw = |k: &str| b.iter().position(|&x| x == k).and_then(|p| b.get(p + 1));
    let number = kw("NUMBER")
        .and_then(|s| int(s))
        .map(|n| n as usize)
        .or_else(|| {
            let p = b.iter().position(|&x| x == "MATRIX_DIM")?;
            let dims: Vec<u64> = b[p + 1..]
                .iter()
                .take(3)
                .map_while(|s| int(s))
                .filter(|&d| d > 0)
                .collect();
            (!dims.is_empty()).then(|| dims.iter().product::<u64>() as usize)
        })
        .unwrap_or(1);
    Some(Characteristic {
        name: b[0].to_string(),
        desc: unquote(b[1]),
        kind,
        address,
        layout: b[4].to_string(),
        conversion: b[6].to_string(),
        axes: axis_descrs(b),
        number,
    })
}

pub(crate) fn parse_axis_pts(b: &[&str]) -> Option<AxisPts> {
    if b.len() < 9 {
        return None;
    }
    Some(AxisPts {
        name: b[0].to_string(),
        address: int(b[2])? as u32,
        input: b[3].to_string(),
        layout: b[4].to_string(),
        conversion: b[6].to_string(),
        max_points: int(b[7])? as usize,
    })
}

/// What [`place`] lays out: axis runs (x, y, z), the values, the size and the point counts.
type Laid = (Vec<Option<Run>>, Option<Run>, usize, Vec<usize>);

/// Lays out `items` from `address`: the runs of the axes and the values, and the size.
/// `read(addr, n)` gives image bytes (for the point counts stored in the object).
fn place(
    items: &[LayoutItem],
    address: u32,
    counts_fixed: &[Option<usize>],
    max: &[usize],
    nvalues_fixed: Option<usize>,
    read: &dyn Fn(u32, usize) -> Option<Vec<u8>>,
) -> Option<Laid> {
    let mut off = 0usize;
    let mut counts: Vec<usize> = (0..3)
        .map(|i| counts_fixed.get(i).copied().flatten().unwrap_or(0))
        .collect();
    let mut axes: Vec<Option<Run>> = vec![None; 3];
    let mut values = None;
    for it in items {
        let s = it.dtype.size();
        if s > 1 && address % 2 == 0 {
            off = off.div_ceil(s) * s;
        }
        let a = address + off as u32;
        let axis = |k: &str| "XYZ".find(k.chars().last()?);
        if it.key.starts_with("NO_AXIS_PTS_") {
            let i = axis(&it.key)?;
            let raw = it.dtype.decode(&read(a, s)?) as usize;
            counts[i] = raw.min(max.get(i).copied().unwrap_or(raw));
            off += s;
        } else if it.key.starts_with("AXIS_PTS_") {
            let i = axis(&it.key)?;
            if counts[i] == 0 {
                counts[i] = max.get(i).copied().unwrap_or(0);
            }
            axes[i] = Some(Run {
                address: a,
                count: counts[i],
                dtype: it.dtype,
            });
            off += s * counts[i];
        } else if it.key == "FNC_VALUES" {
            let n = nvalues_fixed.unwrap_or_else(|| {
                counts
                    .iter()
                    .take(max.len())
                    .map(|&c| c.max(1))
                    .product::<usize>()
            });
            values = Some(Run {
                address: a,
                count: n,
                dtype: it.dtype,
            });
            off += s * n;
        } else {
            off += s;
        }
    }
    Some((axes, values, off, counts))
}

impl crate::A2l {
    /// Where the pieces of `c` are in the image `read` gives.
    #[must_use]
    pub fn place(
        &self,
        c: &Characteristic,
        read: &dyn Fn(u32, usize) -> Option<Vec<u8>>,
    ) -> Option<Placed> {
        let items = self.layouts.get(&c.layout)?;
        let dims = c.kind.dims();
        let mut fixed: Vec<Option<usize>> = vec![None; 3];
        let mut max = Vec::new();
        let mut shared: Vec<Option<AxisPoints>> = vec![None; 3];
        for (i, ax) in c.axes.iter().take(dims).enumerate() {
            max.push(ax.max_points);
            match &ax.kind {
                AxisKind::Std => {}
                AxisKind::Com(r) => {
                    let p = self.axis_pts.get(r)?;
                    let pi = self.layouts.get(&p.layout)?;
                    let (ax_runs, _, _, _) =
                        place(pi, p.address, &[], &[p.max_points], Some(0), read)?;
                    let run = ax_runs[0]?;
                    fixed[i] = Some(run.count);
                    shared[i] = Some(AxisPoints::Stored(run));
                }
                AxisKind::Fix(o, d, n) => {
                    fixed[i] = Some(*n);
                    shared[i] = Some(AxisPoints::Computed(
                        (0..*n).map(|k| o + d * k as f64).collect(),
                    ));
                }
            }
        }
        while max.len() < dims {
            max.push(1);
        }
        let nvalues = match c.kind {
            CalKind::Value => Some(1),
            CalKind::ValBlk | CalKind::Ascii => Some(c.number.max(1)),
            _ => None,
        };
        let (runs, values, size, counts) = place(items, c.address, &fixed, &max, nvalues, read)?;
        let values = values?;
        let axes = (0..dims)
            .map(|i| {
                shared[i].clone().unwrap_or_else(|| match runs[i] {
                    Some(r) => AxisPoints::Stored(r),
                    None => AxisPoints::Computed((0..counts[i]).map(|k| k as f64).collect()),
                })
            })
            .collect();
        let column_dir = items.iter().any(|x| x.column_dir);
        Some(Placed {
            axes,
            values,
            size,
            column_dir,
        })
    }

    /// The physical value of `raw` through conversion `conv` (raw if it has none or is
    /// verbal).
    #[must_use]
    pub fn phys(&self, conv: &str, raw: f64) -> f64 {
        match self.methods.get(conv).map(|m| m.apply(raw)) {
            Some(crate::Value::Number(v, _)) => v,
            _ => raw,
        }
    }

    /// Unit of conversion `conv`.
    #[must_use]
    pub fn unit(&self, conv: &str) -> &str {
        self.methods.get(conv).map_or("", |m| m.unit.as_str())
    }

    /// The bytes and address that store `phys` in value `k` of object `c` placed at `p`:
    /// the conversion inverted and the value in the run's own type. Refused, with the
    /// reason, when the conversion cannot be inverted or the value does not fit.
    pub fn encode_cell(
        &self,
        c: &Characteristic,
        p: &Placed,
        k: usize,
        phys: f64,
    ) -> Result<(u32, Vec<u8>), String> {
        if k >= p.values.count {
            return Err(format!("{} has no value {k}", c.name));
        }
        let raw = match self.methods.get(&c.conversion) {
            None => phys,
            Some(m) => m
                .invert(phys)
                .ok_or_else(|| format!("{}: its conversion cannot be inverted", c.name))?,
        };
        let bytes = p.values.dtype.encode(raw).map_err(|e| {
            let lo = self.phys(&c.conversion, 0.0);
            format!(
                "{}: {e} (0 as stored is {lo} {})",
                c.name,
                self.unit(&c.conversion)
            )
        })?;
        let at = p.values.address + (k * p.values.dtype.size()) as u32;
        Ok((at, bytes))
    }
}

/// Reads a run of raw values.
#[must_use]
pub fn read_run(r: &Run, read: &dyn Fn(u32, usize) -> Option<Vec<u8>>) -> Option<Vec<f64>> {
    let s = r.dtype.size();
    let b = read(r.address, r.bytes())?;
    Some(b.chunks(s).map(|c| r.dtype.decode(c)).collect())
}

/// Characteristics by address, for finding which object a flash address belongs to.
#[derive(Clone, Debug, Default)]
pub struct CalIndex {
    /// (start, end exclusive, name), sorted by start.
    spans: Vec<(u32, u32, String)>,
}

impl CalIndex {
    /// Places every characteristic of `a2l` in the image.
    #[must_use]
    pub fn build(a2l: &crate::A2l, read: &dyn Fn(u32, usize) -> Option<Vec<u8>>) -> Self {
        let mut spans: Vec<(u32, u32, String)> = a2l
            .characteristics
            .values()
            .filter_map(|c| {
                let p = a2l.place(c, read)?;
                Some((c.address, c.address + p.size.max(1) as u32, c.name.clone()))
            })
            .collect();
        spans.sort();
        Self { spans }
    }

    /// The characteristic that holds byte `a`.
    #[must_use]
    pub fn at(&self, a: u32) -> Option<&str> {
        let i = self.spans.partition_point(|s| s.0 <= a);
        // Objects may nest (a VAL_BLK over a struct): look back a few for one that holds it.
        self.spans[..i]
            .iter()
            .rev()
            .take(8)
            .find(|s| a < s.1)
            .map(|s| s.2.as_str())
    }

    /// Number of placed objects.
    #[must_use]
    pub fn len(&self) -> usize {
        self.spans.len()
    }

    /// No objects.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.spans.is_empty()
    }
}
