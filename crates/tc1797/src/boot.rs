//! Where an EDC17 image starts.
//!
//! The boot ROM of the TC1797 is not available, so the model cannot follow its start-up
//! software into the image. EDC17 program flash is organised as Bosch *blocks*, each
//! opening with a header; the header of the block at `0x8000_4000` holds, at `+0x10`, a
//! pointer to a table whose first word is the address of the routine the start-up code
//! enters. `[SUP]`: this rule is inferred from EDC17CP44 images (three projects agree),
//! not from Bosch or Infineon documentation.

use crate::map::FLASH_LINK_BASE;

/// Offset of the start-up block inside program flash.
const BOOT_BLOCK: usize = 0x4000;

/// The block header's magic words, at `+0x40` of every block seen so far.
const MAGIC: [u32; 2] = [0xfade_cafe, 0xcafe_affe];

fn word(img: &[u8], off: usize) -> Option<u32> {
    img.get(off..off + 4)
        .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

fn flash_offset(addr: u32) -> Option<usize> {
    let a = addr & 0x0fff_ffff | 0x8000_0000;
    a.checked_sub(FLASH_LINK_BASE).map(|o| o as usize)
}

/// The start-up entry of an EDC17 image laid out from `0x8000_0000`, if its boot block
/// header is recognised.
#[must_use]
pub fn bosch_entry(img: &[u8]) -> Option<u32> {
    if word(img, BOOT_BLOCK + 0x40)? != MAGIC[0] || word(img, BOOT_BLOCK + 0x44)? != MAGIC[1] {
        return None;
    }
    let table = word(img, BOOT_BLOCK + 0x10)?;
    let entry = word(img, flash_offset(table)?)?;
    // Must land on code inside program flash.
    flash_offset(entry).filter(|&o| o < img.len() && entry & 1 == 0)?;
    Some(entry)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn follows_the_header_table() {
        let mut img = vec![0u8; 0x5000];
        let put = |img: &mut Vec<u8>, off: usize, v: u32| {
            img[off..off + 4].copy_from_slice(&v.to_le_bytes());
        };
        put(&mut img, 0x4040, MAGIC[0]);
        put(&mut img, 0x4044, MAGIC[1]);
        put(&mut img, 0x4010, 0x8000_4100);
        put(&mut img, 0x4100, 0x8000_4200);
        assert_eq!(bosch_entry(&img), Some(0x8000_4200));
        put(&mut img, 0x4040, 0);
        assert_eq!(bosch_entry(&img), None, "no magic, no guess");
    }
}
