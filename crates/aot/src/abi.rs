//! C ABI shared with the generated code, and the loader of the native library.

use std::ffi::c_void;
use std::path::Path;
use tricore::Cpu;

/// Version of the C ABI; a library built for another version is refused.
pub const ABI_VERSION: u32 = 3;

/// Exit reasons written by generated C code into `AotHost::exit_reason`.
pub const EXIT_BUDGET: u32 = 0;
pub const EXIT_INTERP: u32 = 1;
pub const EXIT_DISPATCH: u32 = 2;
pub const EXIT_PSPR_VALIDATE: u32 = 3;
/// The last instruction went to the slow bus (done in place): hand back to the machine.
pub const EXIT_SLOW: u32 = 4;

/// Return codes from `aot_pcp_step`.
pub const PCP_RES_IDLE: u32 = 0;
pub const PCP_RES_RAN: u32 = 1;
pub const PCP_RES_EXIT: u32 = 2;
pub const PCP_RES_ERROR: u32 = 3;
pub const PCP_RES_FALLBACK: u32 = 4;
pub const PCP_RES_STALL: u32 = 5;

/// Direct-mapped PC -> AOT region function entry.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct AotSlot {
    pub tag_pc: u64,
    pub func: *const c_void,
}

impl Default for AotSlot {
    fn default() -> Self {
        Self {
            tag_pc: u64::MAX,
            func: std::ptr::null(),
        }
    }
}

/// Host state & slow-bus callbacks passed to generated AOT C functions.
#[repr(C)]
pub struct AotHost {
    pub machine: *mut c_void,
    pub read_ptrs: *const usize,
    pub write_ptrs: *const usize,
    pub flash: *const u8,
    pub dspr: *mut u8,
    pub pspr: *mut u8,
    pub pram: *mut u8,
    pub cmem: *mut u8,
    pub pspr_code_lines: *const u8,
    pub pspr_line_valid: *const u8,
    pub exit_reason: u32,
    /// Set by generated code when an access took the slow bus.
    pub slow_hit: u32,
    pub initial_budget: u64,
    pub base_now: u64,
    pub ie_reset_now: u64,
    pub fn_table: *const AotSlot,
    pub fn_table_mask: u32,
    pub _pad1: u32,
    pub sync_now: extern "C" fn(*mut c_void, u64, u32),
    pub read8_slow: extern "C" fn(*mut c_void, u32) -> u8,
    pub read16_slow: extern "C" fn(*mut c_void, u32) -> u16,
    pub read32_slow: extern "C" fn(*mut c_void, u32) -> u32,
    pub write8_slow: extern "C" fn(*mut c_void, u32, u8),
    pub write16_slow: extern "C" fn(*mut c_void, u32, u16),
    pub write32_slow: extern "C" fn(*mut c_void, u32, u32),
    /// Run one instruction in the interpreter at the given instant; nonzero ends the lane.
    pub interp_one: extern "C" fn(*mut c_void, *mut Cpu, u64) -> u32,
}

/// C-compatible PCP state passed to `aot_pcp_step`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct AotPcpState {
    pub r: [u32; 8],
    pub pc: u16,
    pub channel: u8,
    pub active: u8,
    pub cppn: u8,
    pub cfg_context: u8,
    pub cfg_restart: u8,
    pub _pad: u8,
    pub executed: u64,
    pub stall_added: u64,
    pub post_valid: u8,
    pub post_srpn: u8,
    pub post_tos: u8,
    pub fault_kind: u8,
    pub fault_pc: u16,
    pub fault_opcode: u16,
}

pub type AotTricoreRunFn = unsafe extern "C" fn(*mut Cpu, *mut AotHost, u64) -> u64;
pub type AotPcpStepFn = unsafe extern "C" fn(*mut AotPcpState, *mut AotHost) -> u32;
pub type AotPtrFn = unsafe extern "C" fn() -> *const u8;
pub type AotLenFn = unsafe extern "C" fn() -> u32;
pub type AotHashFn = unsafe extern "C" fn() -> u64;
pub type AotInitTableFn = unsafe extern "C" fn(*mut AotSlot, u32);

/// Loaded native AOT library (`.so` on Unix, `.dll` on Windows).
pub struct AotLibrary {
    handle: *mut c_void,
    pub tricore_run: AotTricoreRunFn,
    pub pcp_step: AotPcpStepFn,
    pub init_fn_table: AotInitTableFn,
    pub pspr_snapshot: *const u8,
    pub pspr_code_lines: *const u8,
    pub cmem_snapshot: *const u8,
    pub cmem_used_len: u32,
}

#[cfg(unix)]
mod dl {
    use std::ffi::{CStr, CString, c_char, c_int, c_void};
    use std::path::Path;
    const RTLD_NOW: c_int = 2;
    unsafe extern "C" {
        fn dlopen(filename: *const c_char, flags: c_int) -> *mut c_void;
        fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
        fn dlclose(handle: *mut c_void) -> c_int;
        fn dlerror() -> *const c_char;
    }
    pub fn open(path: &Path) -> Result<*mut c_void, String> {
        let cpath = CString::new(path.to_string_lossy().as_bytes())
            .map_err(|_| "invalid path containing NUL".to_string())?;
        let handle = unsafe { dlopen(cpath.as_ptr(), RTLD_NOW) };
        if handle.is_null() {
            let p = unsafe { dlerror() };
            let err = if p.is_null() {
                "unknown dlopen error".to_string()
            } else {
                unsafe { CStr::from_ptr(p) }.to_string_lossy().into_owned()
            };
            return Err(format!("dlopen({}) failed: {err}", path.display()));
        }
        Ok(handle)
    }
    pub fn sym(handle: *mut c_void, name: &str) -> *mut c_void {
        let cname = CString::new(name).unwrap();
        unsafe { dlsym(handle, cname.as_ptr()) }
    }
    pub fn close(handle: *mut c_void) {
        unsafe { dlclose(handle) };
    }
}

#[cfg(windows)]
mod dl {
    use std::ffi::{CString, c_char, c_void};
    use std::os::windows::ffi::OsStrExt;
    use std::path::Path;
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn LoadLibraryW(name: *const u16) -> *mut c_void;
        fn GetProcAddress(module: *mut c_void, name: *const c_char) -> *mut c_void;
        fn FreeLibrary(module: *mut c_void) -> i32;
        fn GetLastError() -> u32;
    }
    pub fn open(path: &Path) -> Result<*mut c_void, String> {
        let wide: Vec<u16> = path.as_os_str().encode_wide().chain([0]).collect();
        let handle = unsafe { LoadLibraryW(wide.as_ptr()) };
        if handle.is_null() {
            let code = unsafe { GetLastError() };
            return Err(format!(
                "LoadLibraryW({}) failed: error {code}",
                path.display()
            ));
        }
        Ok(handle)
    }
    pub fn sym(handle: *mut c_void, name: &str) -> *mut c_void {
        let cname = CString::new(name).unwrap();
        unsafe { GetProcAddress(handle, cname.as_ptr()) }
    }
    pub fn close(handle: *mut c_void) {
        unsafe { FreeLibrary(handle) };
    }
}

impl AotLibrary {
    /// Load the library at `path` and check that it was built by this version of the
    /// generator (`ABI_VERSION`) for the flash image whose [`crate::rom_hash`] is `rom`.
    pub fn load(path: &Path, rom: u64) -> Result<Self, String> {
        let abs = if path.is_absolute() {
            path.to_path_buf()
        } else {
            std::env::current_dir()
                .map_err(|e| e.to_string())?
                .join(path)
        };
        let handle = dl::open(&abs)?;
        let sym = |name: &str| -> Result<*mut c_void, String> {
            let p = dl::sym(handle, name);
            if p.is_null() {
                Err(format!("missing symbol {name} in {}", abs.display()))
            } else {
                Ok(p)
            }
        };
        let checked = (|| unsafe {
            let abi: AotLenFn = std::mem::transmute(sym("aot_abi_version")?);
            let hash: AotHashFn = std::mem::transmute(sym("aot_rom_hash")?);
            if abi() != ABI_VERSION {
                return Err(format!(
                    "{} was built by AOT ABI {}, this emulator needs {ABI_VERSION}: rebuild it",
                    abs.display(),
                    abi()
                ));
            }
            if hash() != rom {
                return Err(format!(
                    "{} was built for another flash image (hash {:#018x}, this one {rom:#018x}): \
                     rebuild it with the same --flash, --erase and --poke",
                    abs.display(),
                    hash()
                ));
            }
            let get_pspr_snap: AotPtrFn = std::mem::transmute(sym("aot_pspr_snapshot")?);
            let get_pspr_lines: AotPtrFn = std::mem::transmute(sym("aot_pspr_code_lines")?);
            let get_cmem_snap: AotPtrFn = std::mem::transmute(sym("aot_cmem_snapshot")?);
            let get_cmem_len: AotLenFn = std::mem::transmute(sym("aot_cmem_used_len")?);
            Ok(Self {
                handle,
                tricore_run: std::mem::transmute::<*mut c_void, AotTricoreRunFn>(sym(
                    "aot_tricore_run",
                )?),
                pcp_step: std::mem::transmute::<*mut c_void, AotPcpStepFn>(sym("aot_pcp_step")?),
                init_fn_table: std::mem::transmute::<*mut c_void, AotInitTableFn>(sym(
                    "aot_init_fn_table",
                )?),
                pspr_snapshot: get_pspr_snap(),
                pspr_code_lines: get_pspr_lines(),
                cmem_snapshot: get_cmem_snap(),
                cmem_used_len: get_cmem_len(),
            })
        })();
        if checked.is_err() {
            dl::close(handle);
        }
        checked
    }
}

impl Drop for AotLibrary {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            dl::close(self.handle);
        }
    }
}
