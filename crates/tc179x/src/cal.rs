//! Calibration tools over an A2L file:
//!
//! - `tc179x caldiff --a2l FILE A B [--a2l-b FILE] [--show NAME ...]`: object by object,
//!   what differs between two images (values and axis points), named. With a second A2L
//!   the objects are matched by name, so two software versions with their own files can
//!   be compared.
//! - `tc179x touched --a2l FILE --flash IMAGE --trace FILE.ra [--compare IMAGE2] [--top N]`:
//!   which calibration objects the firmware read in a run (`boot --access-trace FROM:FILE`
//!   writes `FILE.ra`, the flash reads with the call site that consumed them), how often,
//!   from how many call sites, and which cell it read most with that cell's axis values
//!   and value. With a second image, the objects that differ there are marked: of what a
//!   calibration changes, what the scenario actually used. `--maps` keeps curves and maps.

use a2l::cal::{AxisPoints, read_run};
use a2l::{A2l, CalIndex, Characteristic, Placed};
use std::collections::{BTreeMap, HashMap};

/// An image and a reader over it.
#[derive(Clone)]
pub(crate) struct Image {
    bytes: Vec<u8>,
}

impl Image {
    pub(crate) fn load(path: &str) -> Result<Self, String> {
        Ok(Self {
            bytes: crate::load_image(path)?,
        })
    }

    pub(crate) fn read(&self, a: u32, n: usize) -> Option<Vec<u8>> {
        let a = if a >> 28 == 0xA {
            a & 0x0FFF_FFFF | 0x8000_0000
        } else {
            a
        };
        let o = a.checked_sub(0x8000_0000)? as usize;
        self.bytes.get(o..o + n).map(<[u8]>::to_vec)
    }

    /// Writes `b` at flash address `a` (either alias); false outside the image.
    pub(crate) fn write(&mut self, a: u32, b: &[u8]) -> bool {
        let a = if a >> 28 == 0xA {
            a & 0x0FFF_FFFF | 0x8000_0000
        } else {
            a
        };
        let Some(o) = a.checked_sub(0x8000_0000).map(|o| o as usize) else {
            return false;
        };
        match self.bytes.get_mut(o..o + b.len()) {
            Some(d) => {
                d.copy_from_slice(b);
                true
            }
            None => false,
        }
    }

    /// The whole image.
    pub(crate) fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    pub(crate) fn reader(&self) -> impl Fn(u32, usize) -> Option<Vec<u8>> + '_ {
        move |a, n| self.read(a, n)
    }
}

fn load_a2l(path: &str) -> Result<A2l, String> {
    let text = std::fs::read(path).map_err(|e| format!("cannot read {path:?}: {e}"))?;
    Ok(A2l::parse_bytes(&text))
}

/// Physical values of an object: axes, then values.
pub(crate) struct Decoded {
    pub(crate) axes: Vec<Vec<f64>>,
    pub(crate) values: Vec<f64>,
}

pub(crate) fn decode(a: &A2l, c: &Characteristic, p: &Placed, img: &Image) -> Option<Decoded> {
    decode_with(a, c, p, &img.reader())
}

/// Reads bytes at an address: an image's, or a machine's flash.
type Reader<'a> = dyn Fn(u32, usize) -> Option<Vec<u8>> + 'a;

fn decode_with(a: &A2l, c: &Characteristic, p: &Placed, r: &Reader) -> Option<Decoded> {
    let axes = p
        .axes
        .iter()
        .zip(&c.axes)
        .map(|(ap, ad)| {
            let raw = match ap {
                AxisPoints::Stored(run) => read_run(run, r)?,
                AxisPoints::Computed(v) => v.clone(),
            };
            Some(raw.into_iter().map(|x| a.phys(&ad.conversion, x)).collect())
        })
        .collect::<Option<Vec<Vec<f64>>>>()?;
    let values = read_run(&p.values, r)?
        .into_iter()
        .map(|x| a.phys(&c.conversion, x))
        .collect();
    Some(Decoded { axes, values })
}

pub(crate) fn fmt_num(v: f64) -> String {
    if v == v.trunc() && v.abs() < 1e9 {
        format!("{v:.0}")
    } else if v.abs() >= 100.0 {
        format!("{v:.1}")
    } else {
        format!("{v:.3}")
    }
}

/// A table of an object's values, x across, y down.
fn table(c: &Characteristic, p: &Placed, d: &Decoded, unit: &str) -> String {
    let mut s = String::new();
    match d.axes.len() {
        0 => {
            let v: Vec<String> = d.values.iter().map(|&v| fmt_num(v)).collect();
            s += &format!("    {} {unit}\n", v.join(" "));
        }
        1 => {
            s += &format!(
                "    x: {}\n    {}: {}\n",
                d.axes[0]
                    .iter()
                    .map(|&v| fmt_num(v))
                    .collect::<Vec<_>>()
                    .join(" "),
                unit,
                d.values
                    .iter()
                    .map(|&v| fmt_num(v))
                    .collect::<Vec<_>>()
                    .join(" ")
            );
        }
        _ => {
            let (nx, ny) = (d.axes[0].len(), d.axes[1].len());
            let at = |i: usize, j: usize| p.cell(i, j);
            s += &format!(
                "    {:>8} | {}\n",
                "y \\ x",
                d.axes[0]
                    .iter()
                    .map(|&v| format!("{:>8}", fmt_num(v)))
                    .collect::<String>()
            );
            for j in 0..ny {
                let row: String = (0..nx)
                    .map(|i| {
                        format!(
                            "{:>8}",
                            d.values
                                .get(at(i, j))
                                .map_or(String::new(), |&v| fmt_num(v))
                        )
                    })
                    .collect();
                s += &format!("    {:>8} | {row}\n", fmt_num(d.axes[1][j]));
            }
            s += &format!(
                "    ({} in {unit}; {} along x, {} along y)\n",
                c.name, nx, ny
            );
        }
    }
    s
}

/// The calibration objects named `name`, or else those whose name contains it.
pub(crate) fn matching<'a>(a: &'a A2l, name: &str) -> Vec<&'a Characteristic> {
    if let Some(c) = a.characteristics.get(name) {
        return vec![c];
    }
    let n = name.to_ascii_lowercase();
    let mut v: Vec<_> = a
        .characteristics
        .iter()
        .filter(|(k, _)| k.to_ascii_lowercase().contains(&n))
        .map(|(_, c)| c)
        .collect();
    v.sort_by(|x, y| x.name.cmp(&y.name));
    v
}

/// An object with its axes and values as text.
pub(crate) fn object(a: &A2l, c: &Characteristic, read: &Reader) -> String {
    let head = format!("{:08X}  {}  {}\n", c.address, c.name, c.desc);
    match a
        .place(c, read)
        .and_then(|p| decode_with(a, c, &p, read).map(|d| (p, d)))
    {
        Some((p, d)) => head + &table(c, &p, &d, a.unit(&c.conversion)),
        None => head + "    (not placed in this image)\n",
    }
}

/// `tc179x caldiff`.
pub fn caldiff(args: &[String]) -> Result<(), String> {
    let (mut a2l_a, mut a2l_b, mut imgs, mut show) = (None, None, Vec::new(), Vec::new());
    let mut it = args.iter();
    while let Some(x) = it.next() {
        match x.as_str() {
            "--a2l" => a2l_a = Some(it.next().ok_or("--a2l needs FILE")?.clone()),
            "--a2l-b" => a2l_b = Some(it.next().ok_or("--a2l-b needs FILE")?.clone()),
            "--show" => show.push(it.next().ok_or("--show needs NAME")?.clone()),
            s if !s.starts_with("--") => imgs.push(s.to_string()),
            other => return Err(format!("caldiff: unknown option {other}")),
        }
    }
    let usage = "usage: tc179x caldiff --a2l FILE A B [--a2l-b FILE] [--show NAME ...]";
    let a2l_a = a2l_a.ok_or(usage)?;
    let [ia, ib] = <[String; 2]>::try_from(imgs).map_err(|_| usage.to_string())?;
    let a = load_a2l(&a2l_a)?;
    let b_owned = a2l_b.as_deref().map(load_a2l).transpose()?;
    let b = b_owned.as_ref().unwrap_or(&a);
    let (img_a, img_b) = (Image::load(&ia)?, Image::load(&ib)?);
    let mut names: Vec<&String> = a
        .characteristics
        .keys()
        .filter(|n| b.characteristics.contains_key(*n))
        .collect();
    names.sort();
    let (mut placed, mut differ, mut moved) = (0, Vec::new(), 0);
    for n in &names {
        let (ca, cb) = (&a.characteristics[*n], &b.characteristics[*n]);
        let (Some(pa), Some(pb)) = (a.place(ca, &img_a.reader()), b.place(cb, &img_b.reader()))
        else {
            continue;
        };
        let (Some(da), Some(db)) = (decode(&a, ca, &pa, &img_a), decode(b, cb, &pb, &img_b)) else {
            continue;
        };
        placed += 1;
        let axes_differ = da.axes != db.axes;
        let shape = da.values.len() != db.values.len();
        let mut cells = 0;
        let mut worst = (0.0f64, 0usize, 0.0, 0.0);
        for (k, (x, y)) in da.values.iter().zip(&db.values).enumerate() {
            if x != y {
                cells += 1;
                let rel = if *x != 0.0 {
                    (y - x).abs() / x.abs()
                } else {
                    f64::INFINITY
                };
                if rel > worst.0 || cells == 1 {
                    worst = (rel, k, *x, *y);
                }
            }
        }
        if ca.address != cb.address {
            moved += 1;
        }
        if cells > 0 || axes_differ || shape {
            differ.push((
                n.to_string(),
                cells,
                da.values.len(),
                axes_differ,
                worst,
                ca.desc.clone(),
            ));
        }
    }
    println!(
        "caldiff: {} objects named in both, {placed} placed in both images, {} differ{}",
        names.len(),
        differ.len(),
        if moved > 0 {
            format!(", {moved} at another address in B")
        } else {
            String::new()
        }
    );
    println!(
        "  {:<48} {:>11} {:>5} {:>28}  description",
        "object", "cells", "axes", "largest change (cell: A -> B)"
    );
    for (n, cells, total, axes, w, desc) in &differ {
        let ch = if *cells > 0 {
            let pct = if w.0.is_finite() {
                format!(" ({:+.1} %)", (w.3 - w.2) / w.2.abs() * 100.0)
            } else {
                String::new()
            };
            format!("[{}] {} -> {}{pct}", w.1, fmt_num(w.2), fmt_num(w.3))
        } else {
            String::new()
        };
        let d: String = desc.chars().take(50).collect();
        println!(
            "  {n:<48} {:>11} {:>5} {ch:>28}  {d}",
            format!("{cells}/{total}"),
            if *axes { "yes" } else { "" }
        );
    }
    for n in &show {
        let (Some(ca), Some(cb)) = (a.characteristics.get(n), b.characteristics.get(n)) else {
            println!("\n{n}: not in both A2L files");
            continue;
        };
        for (lab, aa, c, img) in [("A", &a, ca, &img_a), ("B", b, cb, &img_b)] {
            let Some(p) = aa.place(c, &img.reader()) else {
                continue;
            };
            let Some(d) = decode(aa, c, &p, img) else {
                continue;
            };
            println!("\n{n} in {lab} ({:#010x}): {}", c.address, c.desc);
            print!("{}", table(c, &p, &d, aa.unit(&c.conversion)));
        }
    }
    Ok(())
}

/// What the trace says about one object.
#[derive(Default)]
struct Use {
    reads: u64,
    sites: std::collections::HashSet<u32>,
    /// Reads per value cell.
    cells: BTreeMap<usize, u64>,
    axis_reads: u64,
}

/// `tc179x touched`.
pub fn touched(args: &[String]) -> Result<(), String> {
    let (mut a2l_p, mut flash, mut trace, mut compare, mut top) = (None, None, None, None, 60usize);
    let mut maps_only = false;
    let mut it = args.iter();
    while let Some(x) = it.next() {
        let mut val = || it.next().cloned().ok_or(format!("{x} needs a value"));
        match x.as_str() {
            "--a2l" => a2l_p = Some(val()?),
            "--flash" => flash = Some(val()?),
            "--trace" => trace = Some(val()?),
            "--compare" => compare = Some(val()?),
            "--top" => top = val()?.parse().map_err(|e| format!("--top: {e}"))?,
            "--maps" => maps_only = true,
            other => return Err(format!("touched: unknown option {other}")),
        }
    }
    let usage = "usage: tc179x touched --a2l FILE --flash IMAGE --trace FILE.ra [--compare IMAGE2] [--top N] [--maps]";
    let (a2l_p, flash, trace) = (
        a2l_p.ok_or(usage)?,
        flash.ok_or(usage)?,
        trace.ok_or(usage)?,
    );
    let a = load_a2l(&a2l_p)?;
    let img = Image::load(&flash)?;
    let idx = CalIndex::build(&a, &img.reader());
    let mut placed: HashMap<&str, Placed> = HashMap::new();
    let mut uses: HashMap<String, Use> = HashMap::new();
    let text =
        std::fs::read_to_string(&trace).map_err(|e| format!("cannot read {trace:?}: {e}"))?;
    let (mut total, mut named) = (0u64, 0u64);
    for l in text.lines().filter(|l| !l.starts_with('#')) {
        let p: Vec<&str> = l.split('\t').collect();
        if p.len() < 4 {
            continue;
        }
        let hex = |s: &str| u32::from_str_radix(s, 16).ok();
        let (Some(addr), Some(ra), Ok(n)) = (hex(p[1]), hex(p[2]), p[3].trim().parse::<u64>())
        else {
            continue;
        };
        let addr = if addr >> 28 == 0xA {
            addr & 0x0FFF_FFFF | 0x8000_0000
        } else {
            addr
        };
        total += n;
        let Some(name) = idx.at(addr) else { continue };
        named += n;
        let c = &a.characteristics[name];
        let pl = placed
            .entry(&c.name)
            .or_insert_with(|| a.place(c, &img.reader()).expect("placed in the index"));
        let u = uses.entry(name.to_string()).or_default();
        u.reads += n;
        u.sites.insert(ra);
        if pl.values.contains(addr) {
            let cell = (addr - pl.values.address) as usize / pl.values.dtype.size();
            *u.cells.entry(cell).or_default() += n;
        } else {
            u.axis_reads += n;
        }
    }
    let other = compare.as_deref().map(Image::load).transpose()?;
    let differs = |c: &Characteristic, p: &Placed| -> Option<bool> {
        let o = other.as_ref()?;
        let size = p
            .size
            .max(p.values.address as usize - c.address as usize + p.values.bytes());
        Some(img.read(c.address, size) != o.read(c.address, size))
    };
    let mut list: Vec<(&String, &Use)> = uses
        .iter()
        .filter(|(n, _)| !maps_only || a.characteristics[n.as_str()].kind.dims() > 0)
        .collect();
    list.sort_by(|x, y| y.1.reads.cmp(&x.1.reads).then(x.0.cmp(y.0)));
    println!(
        "touched: {} calibration objects read; {named} of {total} flash reads ({:.1} %) fall in a named object",
        list.len(),
        100.0 * named as f64 / total.max(1) as f64
    );
    if other.is_some() {
        let n = list
            .iter()
            .filter(|(n, _)| {
                let c = &a.characteristics[n.as_str()];
                differs(c, &placed[c.name.as_str()]).unwrap_or(false)
            })
            .count();
        println!("  {n} of them differ in the second image (marked *)");
    }
    println!(
        "  {:<46} {:>9} {:>5} {:>6}  most-read cell (axes) = value",
        "object", "reads", "sites", "cells"
    );
    for (n, u) in list.iter().take(top) {
        let c = &a.characteristics[n.as_str()];
        let p = &placed[c.name.as_str()];
        let mark = if differs(c, p).unwrap_or(false) {
            "*"
        } else {
            " "
        };
        let hot = u.cells.iter().max_by_key(|e| *e.1).map(|(&k, _)| k);
        let cell = match (hot, decode(&a, c, p, &img)) {
            (Some(k), Some(d)) => {
                let mut ax = Vec::new();
                let (ix, iy) = p.xy(k);
                if let Some(x) = d.axes.first() {
                    ax.push(format!(
                        "x={}",
                        x.get(ix).map_or("?".into(), |&v| fmt_num(v))
                    ));
                }
                if let Some(y) = d.axes.get(1) {
                    ax.push(format!(
                        "y={}",
                        y.get(iy).map_or("?".into(), |&v| fmt_num(v))
                    ));
                }
                let v = d.values.get(k).map_or("?".into(), |&v| fmt_num(v));
                format!("[{k}] ({}) = {v} {}", ax.join(" "), a.unit(&c.conversion))
            }
            _ => String::new(),
        };
        println!(
            "{mark} {n:<46} {:>9} {:>5} {:>6}  {cell}",
            u.reads,
            u.sites.len(),
            u.cells.len()
        );
    }
    Ok(())
}
