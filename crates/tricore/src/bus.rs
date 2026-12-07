//! The memory/bus interface the core uses, plus a flat memory for tests.
//!
//! TriCore is little-endian: multi-byte accesses are assembled least-significant byte
//! first. The byte-wise default methods below encode that once, so a `Bus` implementation
//! only has to provide [`Bus::read8`]/[`Bus::write8`].

/// Everything the CPU core can reach: program and data memory, and (later) the chip's
/// peripherals mapped into the address space.
pub trait Bus {
    /// Read one byte at `addr`.
    fn read8(&mut self, addr: u32) -> u8;
    /// Write one byte at `addr`.
    fn write8(&mut self, addr: u32, value: u8);

    /// Fetch an instruction halfword (a read without side effects on any memory code
    /// can run from; buses may shortcut it).
    #[inline]
    fn fetch16(&mut self, addr: u32) -> u16 {
        self.read16(addr)
    }

    /// Write a 16-word context save area at `ea` (word `i` at `ea + 4i`), as sixteen
    /// [`Bus::write32`]. Buses may store it in one go when that is the same thing.
    #[inline]
    fn write_ctx(&mut self, ea: u32, w: &[u32; 16]) {
        for (i, v) in w.iter().enumerate() {
            self.write32(ea.wrapping_add(4 * i as u32), *v);
        }
    }

    /// Read a 16-word context save area at `ea`, as sixteen [`Bus::read32`].
    #[inline]
    fn read_ctx(&mut self, ea: u32) -> [u32; 16] {
        std::array::from_fn(|i| self.read32(ea.wrapping_add(4 * i as u32)))
    }

    /// Read a little-endian halfword.
    fn read16(&mut self, addr: u32) -> u16 {
        u16::from(self.read8(addr)) | (u16::from(self.read8(addr.wrapping_add(1))) << 8)
    }

    /// Read a little-endian word.
    fn read32(&mut self, addr: u32) -> u32 {
        u32::from(self.read16(addr)) | (u32::from(self.read16(addr.wrapping_add(2))) << 16)
    }

    /// Write a little-endian halfword.
    fn write16(&mut self, addr: u32, value: u16) {
        self.write8(addr, value as u8);
        self.write8(addr.wrapping_add(1), (value >> 8) as u8);
    }

    /// Write a little-endian word.
    fn write32(&mut self, addr: u32, value: u32) {
        self.write16(addr, value as u16);
        self.write16(addr.wrapping_add(2), (value >> 16) as u16);
    }
}

/// A flat little-endian memory, for exercising the core without the full chip.
///
/// Reads outside the backing store return `0`; writes outside it are dropped. This is a
/// test fixture, not a model of the TC1797 address space.
pub struct FlatMem {
    base: u32,
    bytes: Vec<u8>,
}

impl FlatMem {
    /// A memory of `len` bytes starting at `base`.
    pub fn new(base: u32, len: usize) -> Self {
        Self {
            base,
            bytes: vec![0; len],
        }
    }

    /// Place `program` at `addr` (little-endian bytes as given).
    pub fn load(&mut self, addr: u32, program: &[u8]) {
        if let Some(off) = addr.checked_sub(self.base).map(|o| o as usize) {
            let end = (off + program.len()).min(self.bytes.len());
            if off < self.bytes.len() {
                self.bytes[off..end].copy_from_slice(&program[..end - off]);
            }
        }
    }

    fn index(&self, addr: u32) -> Option<usize> {
        addr.checked_sub(self.base)
            .map(|o| o as usize)
            .filter(|&o| o < self.bytes.len())
    }
}

impl Bus for FlatMem {
    fn read8(&mut self, addr: u32) -> u8 {
        self.index(addr).map_or(0, |i| self.bytes[i])
    }

    fn write8(&mut self, addr: u32, value: u8) {
        if let Some(i) = self.index(addr) {
            self.bytes[i] = value;
        }
    }
}
