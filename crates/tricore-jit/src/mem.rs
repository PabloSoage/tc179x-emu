#![allow(dead_code)]

//! Executable memory allocator for JIT-compiled x86-64 code (Windows & Unix).

use std::ffi::c_void;
use std::ptr::NonNull;

/// A contiguous executable code buffer with a bump-allocation cursor.
pub struct CodeBuf {
    ptr: NonNull<u8>,
    cap: usize,
    len: usize,
}

impl CodeBuf {
    /// Allocate an executable buffer of `cap` bytes.
    ///
    /// # Panics
    /// Panics if the OS refuses the RWX allocation.
    pub fn new(cap: usize) -> Self {
        let ptr = alloc_rwx(cap);
        let ptr = NonNull::new(ptr).expect("failed to allocate executable JIT memory");
        Self { ptr, cap, len: 0 }
    }

    /// Remaining free bytes in the buffer.
    #[inline]
    pub fn remaining(&self) -> usize {
        self.cap - self.len
    }

    /// Reset the bump cursor to 0 (invalidates all previously emitted code).
    pub fn reset(&mut self) {
        self.len = 0;
    }

    /// Base pointer of the buffer.
    #[inline]
    pub fn base_ptr(&self) -> *const u8 {
        self.ptr.as_ptr()
    }

    /// Current write pointer.
    #[inline]
    pub fn cur_ptr(&self) -> *const u8 {
        // SAFETY: `self.len <= self.cap` is maintained by `append`.
        unsafe { self.ptr.as_ptr().add(self.len) }
    }

    /// Append machine code bytes and return a pointer to the start of the emitted slice.
    ///
    /// Returns `None` if `bytes.len() > self.remaining()`.
    pub fn append(&mut self, bytes: &[u8]) -> Option<*const u8> {
        if bytes.len() > self.remaining() {
            return None;
        }
        // Align each block to 16 bytes for better I-cache / branch target alignment.
        let aligned = (self.len + 15) & !15;
        if aligned + bytes.len() > self.cap {
            return None;
        }
        // Fill any alignment padding with INT3 (0xCC).
        if aligned > self.len {
            // SAFETY: `aligned <= self.cap`.
            unsafe {
                std::ptr::write_bytes(self.ptr.as_ptr().add(self.len), 0xCC, aligned - self.len);
            }
        }
        // SAFETY: `aligned + bytes.len() <= self.cap`.
        let dst = unsafe { self.ptr.as_ptr().add(aligned) };
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), dst, bytes.len());
        }
        self.len = aligned + bytes.len();
        Some(dst)
    }

    /// Patch a 4-byte little-endian value at an absolute address inside this buffer.
    ///
    /// # Safety
    /// `target` must point to 4 writable bytes within `[self.base_ptr(), self.base_ptr() + self.len)`.
    pub unsafe fn patch_i32(&mut self, target: *mut u8, val: i32) {
        let bytes = val.to_le_bytes();
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), target, 4);
        }
    }
}

impl Drop for CodeBuf {
    fn drop(&mut self) {
        unsafe { free_rwx(self.ptr.as_ptr(), self.cap) };
    }
}

#[cfg(windows)]
fn alloc_rwx(size: usize) -> *mut u8 {
    const MEM_COMMIT_RESERVE: u32 = 0x1000 | 0x2000;
    const PAGE_EXECUTE_READWRITE: u32 = 0x40;
    unsafe extern "system" {
        fn VirtualAlloc(
            lp_address: *mut c_void,
            dw_size: usize,
            fl_allocation_type: u32,
            fl_protect: u32,
        ) -> *mut c_void;
    }
    unsafe {
        VirtualAlloc(
            std::ptr::null_mut(),
            size,
            MEM_COMMIT_RESERVE,
            PAGE_EXECUTE_READWRITE,
        ) as *mut u8
    }
}

#[cfg(windows)]
unsafe fn free_rwx(ptr: *mut u8, _size: usize) {
    const MEM_RELEASE: u32 = 0x8000;
    unsafe extern "system" {
        fn VirtualFree(lp_address: *mut c_void, dw_size: usize, dw_free_type: u32) -> i32;
    }
    unsafe {
        VirtualFree(ptr as *mut c_void, 0, MEM_RELEASE);
    }
}

#[cfg(unix)]
fn alloc_rwx(size: usize) -> *mut u8 {
    const PROT_RWX: i32 = 1 | 2 | 4;
    const MAP_PRIVATE_ANON: i32 = 0x02 | 0x20;
    unsafe extern "C" {
        fn mmap(
            addr: *mut c_void,
            len: usize,
            prot: i32,
            flags: i32,
            fd: i32,
            offset: i64,
        ) -> *mut c_void;
    }
    let p = unsafe {
        mmap(
            std::ptr::null_mut(),
            size,
            PROT_RWX,
            MAP_PRIVATE_ANON,
            -1,
            0,
        )
    };
    if p as isize == -1 {
        std::ptr::null_mut()
    } else {
        p as *mut u8
    }
}

#[cfg(unix)]
unsafe fn free_rwx(ptr: *mut u8, size: usize) {
    unsafe extern "C" {
        fn munmap(addr: *mut c_void, len: usize) -> i32;
    }
    unsafe {
        munmap(ptr as *mut c_void, size);
    }
}
